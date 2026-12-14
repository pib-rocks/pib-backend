"""Unit tests for GET /robot-model/* and tools/install_robot_model.py."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import zipfile
from pathlib import Path

import pytest

from app.app import db
from service import robot_model_service as rms

REPO_ROOT = Path(__file__).resolve().parents[2]
INSTALLER = REPO_ROOT / "tools" / "install_robot_model.py"

IMMUTABLE = "public, max-age=31536000, immutable"
NO_CACHE = "no-cache"

#: Every asset route that a viewer fetches with a cache token.
ASSET_PATHS = (
    "/robot-model/meshes/root.glb",
    "/robot-model/model.json",
    "/robot-model/manifest.json",
)


def _set_version_fields(root: Path, **fields) -> None:
    """Add fields to the installed version.json, as a newer release would ship them."""
    version_path = root / "version.json"
    document = json.loads(version_path.read_text(encoding="utf-8"))
    document.update(fields)
    version_path.write_text(json.dumps(document), encoding="utf-8")
    rms.clear_manifest_cache()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_fixture_tree(root: Path, version: str = "v0.1.1-test") -> None:
    (root / "meshes").mkdir(parents=True)
    (root / "meshes" / "root.glb").write_bytes(b"glb-fixture")
    (root / "meshes" / "link_a.glb").write_bytes(b"second")
    model_path = root / "model.json"
    model_path.write_text(
        json.dumps(
            {
                "name": "pib",
                "build": "abc123build",
                "links": [{"name": "root"}, {"name": "link_a"}],
                "joints": [{"name": "j1"}, {"name": "j2"}, {"name": "j3"}],
            }
        ),
        encoding="utf-8",
    )
    mapping_path = root / "mapping.json"
    mapping_path.write_text(
        json.dumps(
            {
                "joints": [
                    {"urdfJoint": "j2", "class": "driven", "motor": "motor_a"},
                    {"urdfJoint": "j1", "class": "coupled", "motor": None},
                ]
            }
        ),
        encoding="utf-8",
    )
    (root / "version.json").write_text(
        json.dumps(
            {
                "version": version,
                "sha256": {
                    "model.json": _sha256(model_path),
                    "mapping.json": _sha256(mapping_path),
                },
            }
        ),
        encoding="utf-8",
    )


@pytest.fixture()
def robot_model_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    model_dir = tmp_path / "robot_model"
    _write_fixture_tree(model_dir)
    monkeypatch.setenv("ROBOT_MODEL_DIR", str(model_dir))
    rms.clear_manifest_cache()
    yield model_dir
    rms.clear_manifest_cache()


@pytest.fixture()
def empty_robot_model_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    model_dir = tmp_path / "empty_model"
    model_dir.mkdir()
    monkeypatch.setenv("ROBOT_MODEL_DIR", str(model_dir))
    rms.clear_manifest_cache()
    yield model_dir
    rms.clear_manifest_cache()


def test_manifest_shape(app, robot_model_dir):
    with app.test_client() as client:
        response = client.get("/robot-model/manifest.json")

    assert response.status_code == 200
    assert response.content_type.startswith("application/json")
    body = response.get_json()
    assert body["version"] == "v0.1.1-test"
    assert body["modelBuild"] == "abc123build"
    assert body["links"] == 2
    assert body["joints"] == 2
    assert body["files"] == {
        "model": "/robot-model/model.json",
        "mapping": "/robot-model/mapping.json",
    }
    names = {entry["name"] for entry in body["meshes"]}
    assert names == {"link_a.glb", "root.glb"}
    for entry in body["meshes"]:
        assert entry["url"] == f"/robot-model/meshes/{entry['name']}"
        assert entry["size"] > 0


def test_catalogue_serves_release_joint_set(app):
    with app.test_client() as client:
        response = client.get("/robot-model/catalogue.json")

    assert response.status_code == 200
    body = response.get_json()
    assert len(body["joints"]) == 26
    assert len(body["followers"]) == 18
    assert response.headers["Cache-Control"] == "no-cache"


def test_manifest_not_installed(app, empty_robot_model_dir):
    with app.test_client() as client:
        response = client.get("/robot-model/manifest.json")

    assert response.status_code == 404
    body = response.get_json()
    assert body["error"] == "no robot model installed"
    assert "install_robot_model.py" in body["hint"]


def test_cache_control_immutable_with_version_query(app, robot_model_dir):
    version = "v0.1.1-test"
    with app.test_client() as client:
        with_v = client.get(f"/robot-model/meshes/root.glb?v={version}")
        without_v = client.get("/robot-model/meshes/root.glb")

    assert with_v.status_code == 200
    assert without_v.status_code == 200
    assert with_v.headers.get("Cache-Control") == "public, max-age=31536000, immutable"
    assert without_v.headers.get("Cache-Control") == "no-cache"


def test_etag_returns_304(app, robot_model_dir):
    with app.test_client() as client:
        first = client.get("/robot-model/model.json")
        etag = first.headers.get("ETag")
        assert etag
        second = client.get("/robot-model/model.json", headers={"If-None-Match": etag})

    assert first.status_code == 200
    assert second.status_code == 304
    assert second.headers.get("ETag") == etag


@pytest.mark.parametrize("path", ASSET_PATHS)
def test_model_build_query_is_immutable_from_version_json(
    app, robot_model_dir, path: str
):
    """@pib/robot-view appends ?v=<model build>, which version.json records."""
    _set_version_fields(robot_model_dir, modelBuild="1df3db61c0d3")

    with app.test_client() as client:
        response = client.get(f"{path}?v=1df3db61c0d3")

    assert response.status_code == 200
    assert response.headers.get("Cache-Control") == IMMUTABLE


@pytest.mark.parametrize("path", ASSET_PATHS)
def test_model_build_query_falls_back_to_the_model(app, robot_model_dir, path: str):
    """An older bundle names the build in model.json only (no modelBuild yet)."""
    version = json.loads((robot_model_dir / "version.json").read_text(encoding="utf-8"))
    assert "modelBuild" not in version

    with app.test_client() as client:
        response = client.get(f"{path}?v=abc123build")

    assert response.status_code == 200
    assert response.headers.get("Cache-Control") == IMMUTABLE


@pytest.mark.parametrize("path", ASSET_PATHS)
def test_version_query_is_still_immutable(app, robot_model_dir, path: str):
    with app.test_client() as client:
        response = client.get(f"{path}?v=v0.1.1-test")

    assert response.status_code == 200
    assert response.headers.get("Cache-Control") == IMMUTABLE


@pytest.mark.parametrize("path", ASSET_PATHS)
@pytest.mark.parametrize(
    "query",
    ["", "?v=", "?v=wrong", "?v=abc123build-x"],
)
def test_any_other_or_missing_token_is_not_immutable(
    app, robot_model_dir, path: str, query: str
):
    _set_version_fields(robot_model_dir, modelBuild="1df3db61c0d3")

    with app.test_client() as client:
        response = client.get(f"{path}{query}")

    assert response.status_code == 200
    assert response.headers.get("Cache-Control") == NO_CACHE


@pytest.mark.parametrize("path", ASSET_PATHS)
@pytest.mark.parametrize(
    ("token", "cache_control"),
    [
        ("1df3db61c0d3", IMMUTABLE),
        ("v0.1.1-test", IMMUTABLE),
        ("wrong", NO_CACHE),
        ("", NO_CACHE),
    ],
)
def test_a_304_carries_the_same_cache_control(
    app, robot_model_dir, path: str, token: str, cache_control: str
):
    """A revalidation hit must not lose (or gain) the caching the 200 would have."""
    _set_version_fields(robot_model_dir, modelBuild="1df3db61c0d3")

    with app.test_client() as client:
        first = client.get(f"{path}?v={token}")
        etag = first.headers.get("ETag")
        assert etag
        second = client.get(f"{path}?v={token}", headers={"If-None-Match": etag})

    assert first.status_code == 200
    assert first.headers.get("Cache-Control") == cache_control
    assert second.status_code == 304
    assert second.headers.get("Cache-Control") == cache_control


def test_installed_model_build_prefers_version_json(robot_model_dir):
    _set_version_fields(robot_model_dir, modelBuild="from-version")

    assert rms.installed_model_build() == "from-version"


@pytest.mark.parametrize("model_build", ["", "   ", None, 42, ["x"]])
def test_installed_model_build_falls_back_past_a_useless_value(
    robot_model_dir, model_build
):
    """An empty or non-string modelBuild is no token, so model.json answers."""
    _set_version_fields(robot_model_dir, modelBuild=model_build)

    assert rms.installed_model_build() == "abc123build"


def test_installed_model_build_is_none_without_a_bundle(empty_robot_model_dir):
    assert rms.installed_model_build() is None


@pytest.mark.parametrize(
    "mesh_name",
    [
        "../model.json",
        "/etc/passwd",
        "x.glb/../../etc/passwd",
        "..",
        "not-a-mesh.txt",
    ],
)
def test_mesh_traversal_rejected(app, robot_model_dir, mesh_name):
    with app.test_client() as client:
        response = client.get(f"/robot-model/meshes/{mesh_name}")

    assert response.status_code == 404


def test_installer_wrong_sha256_leaves_previous_install(tmp_path: Path):
    dest = tmp_path / "installed"
    _write_fixture_tree(dest, version="v-original")

    bundle = tmp_path / "bundle"
    _write_fixture_tree(bundle, version="v-new")
    zip_path = tmp_path / "bundle.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        for path in bundle.rglob("*"):
            if path.is_file():
                zf.write(path, path.relative_to(bundle).as_posix())

    good_digest = __import__("hashlib").sha256(zip_path.read_bytes()).hexdigest()
    wrong_digest = "0" * 64

    result = subprocess.run(
        [
            sys.executable,
            str(INSTALLER),
            "--from",
            str(zip_path),
            "--dest",
            str(dest),
            "--sha256",
            wrong_digest,
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert "sha256 mismatch" in result.stderr

    assert (
        json.loads((dest / "version.json").read_text(encoding="utf-8"))["version"]
        == "v-original"
    )

    ok = subprocess.run(
        [
            sys.executable,
            str(INSTALLER),
            "--from",
            str(zip_path),
            "--dest",
            str(dest),
            "--sha256",
            good_digest,
        ],
        capture_output=True,
        text=True,
    )
    assert ok.returncode == 0, ok.stderr
    assert (
        json.loads((dest / "version.json").read_text(encoding="utf-8"))["version"]
        == "v-new"
    )


def test_manifest_lists_joint_and_motor_sets(app, robot_model_dir):
    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    assert body["jointNames"] == ["j2", "j1"]
    assert body["motors"] == ["motor_a"]
    assert body["mappingSha256"] == _sha256(robot_model_dir / "mapping.json")
    assert body["integrity"] == "ok"


def test_manifest_reports_integrity_mismatch(app, robot_model_dir):
    # A half-updated directory: the mapping no longer matches the hash recorded at install time.
    (robot_model_dir / "mapping.json").write_text("{}", encoding="utf-8")
    rms.clear_manifest_cache()

    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    assert body["integrity"] == "mismatch"


def _write_native_tree(root: Path, version: str = "v-native-test") -> Path:
    """A bundle shaped like the native model: 44 joints, 26 of them driven, no mapping."""
    catalogue = json.loads(
        (REPO_ROOT / "pib_api" / "flask" / "joint_catalogue.json").read_text(
            encoding="utf-8"
        )
    )
    (root / "meshes").mkdir(parents=True, exist_ok=True)
    (root / "meshes" / "base.glb").write_bytes(b"glb-")
    joints = [
        {"name": entry["urdfJoint"], "type": entry["type"]}
        for entry in catalogue["joints"]
    ] + [
        {"name": entry["urdfJoint"], "type": "revolute"}
        for entry in catalogue["followers"]
    ]
    (root / "model.json").write_text(
        json.dumps(
            {
                "name": "pib",
                "build": "native-build",
                "links": [{"name": "base"}],
                "joints": joints,
            }
        ),
        encoding="utf-8",
    )
    (root / "version.json").write_text(
        json.dumps({"version": version}), encoding="utf-8"
    )
    return root


@pytest.fixture()
def variant_root(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, app):
    """A model root that holds one bundle per variant and an active variant."""
    from service.system_property_service import HARDWARE_VARIANT_KEY, set_property

    root = tmp_path / "model-root"
    root.mkdir()
    _write_native_tree(root / "pib5advanced", version="v-advanced")
    _write_native_tree(root / "pib5edu", version="v-edu")
    monkeypatch.setenv("ROBOT_MODEL_DIR", str(root))
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5advanced", "command")
        db.session.commit()
    rms.clear_manifest_cache()
    yield root
    rms.clear_manifest_cache()


def test_manifest_works_without_mapping(app, variant_root):
    with app.test_client() as client:
        response = client.get("/robot-model/manifest.json")

    assert response.status_code == 200
    body = response.get_json()
    assert body["variant"] == "pib5advanced"
    assert body["files"] == {
        "model": "/robot-model/model.json",
        "mapping": None,
    }
    # The count in the model, not the number of driven joints.
    assert body["joints"] == 44
    assert body["modelJoints"] == 44
    assert len(body["jointNames"]) == 26
    assert len(body["jointKeys"]) == 26
    assert all(name.startswith("dof_") for name in body["jointNames"])
    assert body["mappingSha256"] is None
    assert body["integrity"] == "ok"


def test_native_manifest_names_the_release_joint_keys(app, variant_root):
    catalogue = json.loads(
        (REPO_ROOT / "pib_api" / "flask" / "joint_catalogue.json").read_text(
            encoding="utf-8"
        )
    )
    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    assert set(body["jointKeys"]) == {entry["key"] for entry in catalogue["joints"]}
    assert set(body["jointNames"]) == {
        entry["urdfJoint"] for entry in catalogue["joints"]
    }
    assert set(body["motors"]) == set(body["jointKeys"])


def test_variants_endpoint_reports_installed_and_active(app, variant_root):
    with app.test_client() as client:
        response = client.get("/robot-model/variants")

    assert response.status_code == 200
    assert response.get_json() == {
        "variants": ["pib5advanced", "pib5edu"],
        "active": "pib5advanced",
        "served": "pib5advanced",
    }


def test_variants_endpoint_is_empty_without_an_install(app, empty_robot_model_dir):
    with app.test_client() as client:
        body = client.get("/robot-model/variants").get_json()

    assert body["variants"] == []
    assert body["active"] is None
    assert body["served"] is None


def test_mapping_route_explains_a_native_bundle(app, variant_root):
    with app.test_client() as client:
        response = client.get("/robot-model/mapping.json")

    assert response.status_code == 404
    body = response.get_json()
    assert body["error"] == "the installed robot model has no mapping"
    assert "manifest.json" in body["hint"]


def test_the_active_variant_directory_is_served(
    app, variant_root, monkeypatch: pytest.MonkeyPatch
):
    from service.system_property_service import HARDWARE_VARIANT_KEY, set_property

    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5edu", "command")
        db.session.commit()
    rms.clear_manifest_cache()

    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    assert body["variant"] == "pib5edu"
    assert body["version"] == "v-edu"


def test_a_variant_directory_without_a_bundle_is_not_offered(app, variant_root):
    _write_native_tree(variant_root / "pib5museum")
    (variant_root / "pib5museum" / "version.json").unlink()
    rms.clear_manifest_cache()

    with app.test_client() as client:
        body = client.get("/robot-model/variants").get_json()

    assert body["variants"] == ["pib5advanced", "pib5edu"]


def test_the_variant_switch_serves_the_matching_bundle_and_manifest(app, variant_root):
    """Switching the hardware variant switches the served model, with no mapping.

    The joint catalogue is release data, so the 26 joint keys and names are the same
    on both variants - only the bundle behind them changes. A robot that switched
    variant must therefore see the other model and the other version, and still find
    every joint it drives.
    """
    from service.system_property_service import HARDWARE_VARIANT_KEY, set_property

    catalogue = json.loads(
        (REPO_ROOT / "pib_api" / "flask" / "joint_catalogue.json").read_text(
            encoding="utf-8"
        )
    )
    expected_keys = {entry["key"] for entry in catalogue["joints"]}

    # Give the edu bundle a model of its own, so the served file is identifiable.
    edu_model_path = variant_root / "pib5edu" / "model.json"
    edu_model = json.loads(edu_model_path.read_text(encoding="utf-8"))
    edu_model["build"] = "native-build-edu"
    edu_model_path.write_text(json.dumps(edu_model), encoding="utf-8")

    with app.test_client() as client:
        first = client.get("/robot-model/manifest.json").get_json()
        first_model = client.get("/robot-model/model.json").get_json()

        with app.app_context():
            set_property(HARDWARE_VARIANT_KEY, "pib5edu", "command")
            db.session.commit()
        rms.clear_manifest_cache()

        second = client.get("/robot-model/manifest.json").get_json()
        second_model = client.get("/robot-model/model.json").get_json()
        variants = client.get("/robot-model/variants").get_json()

    assert first["variant"] == "pib5advanced"
    assert first["version"] == "v-advanced"
    assert first["modelBuild"] == "native-build"
    assert second["variant"] == "pib5edu"
    assert second["version"] == "v-edu"
    assert second["modelBuild"] == "native-build-edu"
    assert first["version"] != second["version"]

    # Each manifest describes the bundle that is served with it, not the other one.
    for manifest in (first, second):
        assert set(manifest["jointKeys"]) == expected_keys
        assert len(manifest["jointKeys"]) == 26
        assert manifest["files"] == {
            "model": "/robot-model/model.json",
            "mapping": None,
        }
        assert manifest["integrity"] == "ok"

    # The model behind the manifest is the active bundle's own file.
    assert first_model["build"] == "native-build"
    assert second_model["build"] == "native-build-edu"
    assert variants == {
        "variants": ["pib5advanced", "pib5edu"],
        "active": "pib5edu",
        "served": "pib5edu",
    }

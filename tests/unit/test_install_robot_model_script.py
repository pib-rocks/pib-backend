"""Unit tests for setup/installation_scripts/install_robot_model.sh."""

from __future__ import annotations

import hashlib
import http.server
import json
import os
import subprocess
import threading
import zipfile
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / "setup" / "installation_scripts" / "install_robot_model.sh"
CATALOGUE_PATH = REPO_ROOT / "pib_api" / "flask" / "joint_catalogue.json"


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _make_native_zip(path: Path, *, tag: str, variant: str) -> Path:
    catalogue = json.loads(CATALOGUE_PATH.read_text(encoding="utf-8"))
    joints = [
        {
            "name": entry["urdfJoint"],
            "type": entry["type"],
            "limit": {"lower": entry["limitsRad"][0], "upper": entry["limitsRad"][1]},
        }
        for entry in catalogue["joints"]
    ] + [
        {"name": entry["urdfJoint"], "type": "revolute"}
        for entry in catalogue["followers"]
    ]
    model = {
        "name": "pib",
        "build": f"build-{variant}",
        "links": [{"name": "base", "visuals": [{"mesh": "meshes/base.glb"}]}],
        "joints": joints,
    }
    version = {"version": tag, "variant": variant}
    with zipfile.ZipFile(path, "w") as zf:
        zf.writestr("version.json", json.dumps(version))
        zf.writestr("model.json", json.dumps(model))
        zf.writestr("meshes/base.glb", b"glTF\x02\x00\x00\x00test")
    return path


def _make_legacy_zip(path: Path, *, tag: str) -> Path:
    with zipfile.ZipFile(path, "w") as zf:
        zf.writestr("version.json", json.dumps({"version": tag}))
        zf.writestr(
            "model.json", json.dumps({"name": "pib", "links": [], "joints": []})
        )
        zf.writestr("mapping.json", json.dumps({"joints": [{"name": "j1"}]}))
        zf.writestr("meshes/root.glb", b"glTF\x02\x00\x00\x00legacy")
    return path


@pytest.fixture()
def release_server(tmp_path: Path):
    srv_dir = tmp_path / "releases" / "v0.99.0-test"
    srv_dir.mkdir(parents=True)

    adv_zip = _make_native_zip(
        srv_dir / "robot-model-v0.99.0-test-pib5advanced.zip",
        tag="v0.99.0-test",
        variant="pib5advanced",
    )
    edu_zip = _make_native_zip(
        srv_dir / "robot-model-v0.99.0-test-pib5edu.zip",
        tag="v0.99.0-test",
        variant="pib5edu",
    )
    legacy_zip = _make_legacy_zip(
        srv_dir / "robot-model-v0.99.0-test.zip",
        tag="v0.99.0-test",
    )

    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(tmp_path / "releases"), **kwargs)

        def log_message(self, format, *args):
            pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), QuietHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield {
            "base_url": f"http://127.0.0.1:{server.server_address[1]}/v0.99.0-test",
            "adv_sha": _sha256(adv_zip),
            "edu_sha": _sha256(edu_zip),
            "legacy_sha": _sha256(legacy_zip),
        }
    finally:
        server.shutdown()
        server.server_close()


def _write_pin_file(path: Path, *, tag: str, legacy: str, adv: str, edu: str) -> Path:
    path.write_text(
        f"{tag}\n{legacy}\npib5advanced={adv}\npib5edu={edu}\n",
        encoding="utf-8",
    )
    return path


def _run_installer(
    *,
    pin_file: Path,
    dest: Path,
    variant: str,
    url: str,
) -> subprocess.CompletedProcess[str]:
    env = {
        **os.environ,
        "PIB_ROBOT_MODEL_PIN_FILE": str(pin_file),
        "PIB_ROBOT_MODEL_DIR": str(dest),
        "PIB_ROBOT_MODEL_URL": url,
        "PIB_ROBOT_MODEL_SKIP_DB": "1",
        "PIB_HARDWARE_VARIANT": variant,
        "PIB_FLASK_CONTAINER": "nonexistent-container-unit-test",
    }
    return subprocess.run(
        ["bash", str(SCRIPT)], env=env, capture_output=True, text=True
    )


@pytest.mark.parametrize(
    "variant,sha_key", [("pib5advanced", "adv_sha"), ("pib5edu", "edu_sha")]
)
def test_native_variant_installs_into_variant_dir_and_is_idempotent(
    tmp_path: Path, release_server: dict[str, str], variant: str, sha_key: str
):
    pin_file = _write_pin_file(
        tmp_path / "robot_model_version.txt",
        tag="v0.99.0-test",
        legacy=release_server["legacy_sha"],
        adv=release_server["adv_sha"],
        edu=release_server["edu_sha"],
    )
    dest = tmp_path / "robot-model"
    url = f"{release_server['base_url']}/robot-model-v0.99.0-test-{variant}.zip"

    first = _run_installer(pin_file=pin_file, dest=dest, variant=variant, url=url)
    assert first.returncode == 0, first.stdout + first.stderr
    assert (dest / variant / "version.json").is_file()
    assert not (dest / "version.json").exists()
    assert (
        json.loads((dest / variant / "version.json").read_text())["variant"] == variant
    )

    second = _run_installer(pin_file=pin_file, dest=dest, variant=variant, url=url)
    assert second.returncode == 0, second.stdout + second.stderr
    assert "already installed: v0.99.0-test" in second.stdout


def test_legacy_variant_uses_root_layout(
    tmp_path: Path, release_server: dict[str, str]
):
    pin_file = _write_pin_file(
        tmp_path / "robot_model_version.txt",
        tag="v0.99.0-test",
        legacy=release_server["legacy_sha"],
        adv=release_server["adv_sha"],
        edu=release_server["edu_sha"],
    )
    dest = tmp_path / "robot-model"
    url = f"{release_server['base_url']}/robot-model-v0.99.0-test.zip"

    res = _run_installer(pin_file=pin_file, dest=dest, variant="pib5museum", url=url)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (dest / "version.json").is_file()
    assert (dest / "mapping.json").is_file()


def test_pib4edu_installs_the_pib5edu_bundle_into_its_own_directory(
    tmp_path: Path, release_server: dict[str, str]
):
    """pib4edu and pib5edu are the same robot apart from the number of Servo Bricklets.

    The release ships a native bundle for pib5edu only, so pib4edu resolves through
    BUNDLE_VARIANT_ALIASES: same asset, own directory and the hardware variant in the
    installed version.json.
    """
    pin_file = _write_pin_file(
        tmp_path / "robot_model_version.txt",
        tag="v0.99.0-test",
        legacy=release_server["legacy_sha"],
        adv=release_server["adv_sha"],
        edu=release_server["edu_sha"],
    )
    dest = tmp_path / "robot-model"
    url = f"{release_server['base_url']}/robot-model-v0.99.0-test-pib5edu.zip"

    res = _run_installer(pin_file=pin_file, dest=dest, variant="pib4edu", url=url)

    assert res.returncode == 0, res.stdout + res.stderr
    assert "shares the pib5edu bundle" in res.stdout
    installed = json.loads((dest / "pib4edu" / "version.json").read_text())
    assert installed["variant"] == "pib4edu"
    assert installed["assetVariant"] == "pib5edu"
    assert not (dest / "version.json").exists()
    assert not (dest / "pib4edu" / "mapping.json").exists()
    assert (dest / "pib4edu" / "model.json").is_file()


def test_the_alias_variants_are_native_and_named_in_the_script():
    text = SCRIPT.read_text(encoding="utf-8")

    assert "pib4edu" in text.split("NATIVE_VARIANTS=")[1].splitlines()[0]
    assert 'BUNDLE_VARIANT_ALIASES="pib4edu=pib5edu"' in text
    assert "bundle_variant_for" in text


def test_the_shipped_pin_file_pins_the_bundle_every_native_variant_uses():
    """pib4edu has no pin line of its own; it must resolve to pib5edu's asset."""
    pins = (REPO_ROOT / "robot_model_version.txt").read_text(encoding="utf-8")
    assert "pib5edu=" in pins and "pib5advanced=" in pins
    assert "pib4edu=" not in pins
    aliases = SCRIPT.read_text(encoding="utf-8").split("BUNDLE_VARIANT_ALIASES=")[1]
    assert "pib4edu=pib5edu" in aliases.splitlines()[0]


def test_missing_native_pin_refuses_before_download(tmp_path: Path):
    pin_file = _write_pin_file(
        tmp_path / "robot_model_version.txt",
        tag="v0.99.0-test",
        legacy="0" * 64,
        adv="",
        edu="",
    )
    dest = tmp_path / "robot-model"
    res = _run_installer(
        pin_file=pin_file,
        dest=dest,
        variant="pib5edu",
        url="http://127.0.0.1:1/unreachable.zip",
    )
    assert res.returncode == 1
    assert "no sha256 pinned for variant pib5edu" in res.stdout + res.stderr
    assert not dest.exists()

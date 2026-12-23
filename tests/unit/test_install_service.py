"""One install of a robot model bundle: files, joint data and pose reset.

Every test builds its own bundle from the shipped joint catalogue and installs it into a
throwaway model root, so nothing here depends on a model release being present.
"""

from __future__ import annotations

import json
import logging
import zipfile
from pathlib import Path

import pytest

from app.app import db
from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from model.motor_position_model import MotorPosition
from model.pose_model import Pose
from model.program_model import Program
from service import robot_model_service
from service.install_service import (
    CATALOGUE_PATH,
    BundleValidationError,
    InstallFailedError,
    install_bundle,
    validate_bundle,
)
from service.system_property_service import HARDWARE_VARIANT_KEY, set_property

SHIPPED_CATALOGUE = json.loads(Path(CATALOGUE_PATH).read_text(encoding="utf-8"))


def _catalogue() -> dict:
    return json.loads(json.dumps(SHIPPED_CATALOGUE))


def _model_document(
    catalogue: dict,
    *,
    build: str = "build-a",
    drop: str | None = None,
    extra: bool = False,
    limit_offset: tuple[str, float] | None = None,
) -> dict:
    joints = []
    for entry in catalogue["joints"]:
        name = entry["urdfJoint"]
        if name == drop:
            continue
        lower, upper = entry["limitsRad"]
        if limit_offset and name == limit_offset[0]:
            lower = lower + limit_offset[1]
        joints.append(
            {
                "name": name,
                "type": entry["type"],
                "limit": {"lower": lower, "upper": upper},
            }
        )
    for entry in catalogue["followers"]:
        joints.append({"name": entry["urdfJoint"], "type": "revolute"})
    if extra:
        joints.append(
            {"name": "dof_elbow_extra", "type": "revolute", "limit": [0.0, 1.0]}
        )
    return {
        "name": "pib",
        "build": build,
        "links": [
            {"name": "base", "visuals": [{"mesh": "meshes/base.glb"}]},
            {"name": "elbow_left", "visuals": [{"mesh": "elbow_left.glb"}]},
        ],
        "joints": joints,
    }


def _write_bundle(
    root: Path,
    *,
    catalogue: dict | None = None,
    version: str = "v1.0.0-test",
    mapping: bool = False,
    model: dict | None = None,
) -> Path:
    catalogue = catalogue or _catalogue()
    root.mkdir(parents=True, exist_ok=True)
    (root / "meshes").mkdir(exist_ok=True)
    (root / "meshes" / "base.glb").write_bytes(b"glb-base")
    (root / "meshes" / "elbow_left.glb").write_bytes(b"glb-elbow")
    document = model if model is not None else _model_document(catalogue)
    (root / "model.json").write_text(json.dumps(document), encoding="utf-8")
    if mapping:
        (root / "mapping.json").write_text(json.dumps({"joints": []}), encoding="utf-8")
    (root / "version.json").write_text(
        json.dumps({"version": version}), encoding="utf-8"
    )
    return root


def _zip_bundle(bundle_dir: Path, zip_path: Path) -> Path:
    with zipfile.ZipFile(zip_path, "w") as archive:
        for path in sorted(bundle_dir.rglob("*")):
            if path.is_file():
                archive.write(path, path.relative_to(bundle_dir).as_posix())
    return zip_path


def _bundle_zip(tmp_path: Path, name: str = "bundle", **kwargs) -> Path:
    bundle = _write_bundle(tmp_path / f"{name}-dir", **kwargs)
    return _zip_bundle(bundle, tmp_path / f"{name}.zip")


@pytest.fixture()
def model_root(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    root = tmp_path / "robot-model"
    root.mkdir()
    monkeypatch.setenv("ROBOT_MODEL_DIR", str(root))
    robot_model_service.clear_manifest_cache()
    yield root
    robot_model_service.clear_manifest_cache()


def _activate(variant: str) -> None:
    set_property(HARDWARE_VARIANT_KEY, variant, "command")
    db.session.commit()


# --- bundle validation ----------------------------------------------------


def test_a_valid_bundle_reports_what_it_carries(tmp_path: Path):
    bundle = _write_bundle(tmp_path / "bundle")

    summary = validate_bundle(str(bundle))

    assert summary["version"] == "v1.0.0-test"
    assert summary["joints"] == 44
    assert summary["drivenJoints"] == 26
    assert summary["followers"] == 18
    assert summary["meshes"] == 2
    assert summary["mapping"] is False


def test_a_missing_driven_joint_is_refused_by_name(tmp_path: Path):
    catalogue = _catalogue()
    bundle = _write_bundle(
        tmp_path / "bundle",
        catalogue=catalogue,
        model=_model_document(catalogue, drop="dof_elbow_left"),
    )

    with pytest.raises(BundleValidationError) as error:
        validate_bundle(str(bundle))

    assert error.value.kind == "missing"
    assert error.value.joint == "dof_elbow_left"
    assert "dof_elbow_left" in str(error.value)


def test_an_extra_joint_is_refused_by_name(tmp_path: Path):
    catalogue = _catalogue()
    bundle = _write_bundle(
        tmp_path / "bundle",
        catalogue=catalogue,
        model=_model_document(catalogue, extra=True),
    )

    with pytest.raises(BundleValidationError) as error:
        validate_bundle(str(bundle))

    assert error.value.kind == "unexpected"
    assert error.value.joint == "dof_elbow_extra"


def test_a_limit_mismatch_is_refused_by_name(tmp_path: Path):
    catalogue = _catalogue()
    bundle = _write_bundle(
        tmp_path / "bundle",
        catalogue=catalogue,
        model=_model_document(catalogue, limit_offset=("dof_wrist_left", 0.5)),
    )

    with pytest.raises(BundleValidationError) as error:
        validate_bundle(str(bundle))

    assert error.value.kind == "limit"
    assert error.value.joint == "dof_wrist_left"
    assert "release has" in str(error.value)


def test_a_missing_mesh_is_refused(tmp_path: Path):
    bundle = _write_bundle(tmp_path / "bundle")
    (bundle / "meshes" / "elbow_left.glb").unlink()

    with pytest.raises(BundleValidationError) as error:
        validate_bundle(str(bundle))

    assert error.value.kind == "mesh"
    assert "elbow_left.glb" in str(error.value)


def test_a_mesh_reference_outside_the_bundle_is_refused(tmp_path: Path):
    catalogue = _catalogue()
    model = _model_document(catalogue)
    model["links"][0]["visuals"] = [{"mesh": "../../etc/secret.glb"}]
    bundle = _write_bundle(tmp_path / "bundle", catalogue=catalogue, model=model)

    with pytest.raises(BundleValidationError) as error:
        validate_bundle(str(bundle))

    assert error.value.kind == "mesh"
    assert "outside the bundle" in str(error.value)


def test_mapping_stays_optional(tmp_path: Path):
    with_mapping = _write_bundle(tmp_path / "with", mapping=True)
    without_mapping = _write_bundle(tmp_path / "without", mapping=False)

    assert validate_bundle(str(with_mapping))["mapping"] is True
    assert validate_bundle(str(without_mapping))["mapping"] is False


# --- the install transaction ----------------------------------------------


def test_install_lands_in_the_variant_directory(app_ctx, model_root, tmp_path: Path):
    zip_path = _bundle_zip(tmp_path)

    result = install_bundle(str(zip_path), str(model_root), "pib5advanced")

    assert result["variant"] == "pib5advanced"
    assert (model_root / "pib5advanced" / "version.json").is_file()
    assert not (model_root / ".pib5advanced.previous").exists()
    assert result["database"]["joints"]["definitions"]["updated"] == 26
    assert JointDefinition.query.count() == 26
    assert VariantBinding.query.filter_by(variant="pib5advanced").count() == 26
    assert VariantBinding.query.filter_by(variant="pib5edu").count() == 26


def test_seed_db_false_installs_only_files(app_ctx, model_root, tmp_path: Path):
    JointDefinition.query.delete()
    db.session.commit()
    zip_path = _bundle_zip(tmp_path)

    result = install_bundle(str(zip_path), str(model_root), "pib5edu", seed_db=False)

    assert (model_root / "pib5edu" / "model.json").is_file()
    assert "database" not in result
    assert JointDefinition.query.count() == 0


@pytest.mark.parametrize(
    "broken_model",
    [
        pytest.param({"drop": "dof_elbow_left"}, id="missing-joint"),
        pytest.param({"extra": True}, id="extra-joint"),
        pytest.param({"limit_offset": ("dof_elbow_left", 1.0)}, id="limit-mismatch"),
    ],
)
def test_a_rejected_bundle_leaves_the_previous_one_active(
    app_ctx, model_root, tmp_path: Path, broken_model: dict
):
    good = _bundle_zip(tmp_path, name="good", version="v-good")
    install_bundle(str(good), str(model_root), "pib5advanced", seed_db=False)

    catalogue = _catalogue()
    broken = _bundle_zip(
        tmp_path,
        name="broken",
        version="v-broken",
        catalogue=catalogue,
        model=_model_document(catalogue, **broken_model),
    )
    with pytest.raises(BundleValidationError) as error:
        install_bundle(str(broken), str(model_root), "pib5advanced", seed_db=False)

    assert error.value.joint
    installed = json.loads(
        (model_root / "pib5advanced" / "version.json").read_text(encoding="utf-8")
    )
    assert installed["version"] == "v-good"
    assert not (model_root / ".pib5advanced.previous").exists()
    # No staging directory is left behind either.
    assert sorted(p.name for p in model_root.iterdir()) == ["pib5advanced"]


def test_a_database_failure_restores_the_previous_bundle(
    app_ctx, model_root, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    good = _bundle_zip(tmp_path, name="good", version="v-good")
    install_bundle(str(good), str(model_root), "pib5advanced", seed_db=False)
    JointDefinition.query.delete()
    db.session.commit()

    def _fail():
        raise RuntimeError("database went away")

    monkeypatch.setattr(
        "service.pose_service.delete_all_poses_for_install", lambda: _fail()
    )
    broken = _bundle_zip(tmp_path, name="broken", version="v-new")

    with pytest.raises(InstallFailedError) as error:
        install_bundle(str(broken), str(model_root), "pib5advanced")

    assert "previous bundle is active again" in str(error.value)
    installed = json.loads(
        (model_root / "pib5advanced" / "version.json").read_text(encoding="utf-8")
    )
    assert installed["version"] == "v-good"
    # The seed ran before the failure and was rolled back with it.
    assert JointDefinition.query.count() == 0


def test_a_first_install_failure_leaves_no_bundle_active(
    app_ctx, model_root, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    monkeypatch.setattr(
        "service.pose_service.delete_all_poses_for_install",
        lambda: (_ for _ in ()).throw(RuntimeError("database went away")),
    )

    with pytest.raises(InstallFailedError) as error:
        install_bundle(str(_bundle_zip(tmp_path)), str(model_root), "pib5advanced")

    assert "no bundle is installed" in str(error.value)
    assert not (model_root / "pib5advanced").exists()
    assert sorted(p.name for p in model_root.iterdir()) == []
    # The seed ran before the failure and was rolled back with it.
    assert JointDefinition.query.count() == 26  # the fixture's own seed only


def test_a_reinstall_keeps_the_calibration_and_its_verified_flag(
    app_ctx, model_root, tmp_path: Path
):
    first = _bundle_zip(tmp_path, name="first", version="v1")
    install_bundle(str(first), str(model_root), "pib5edu")

    calibration = db.session.get(JointCalibration, "elbow_left")
    calibration.offset_rad = 0.042
    calibration.direction = -1
    calibration.verified = True
    db.session.commit()

    second = _bundle_zip(tmp_path, name="second", version="v2")
    result = install_bundle(str(second), str(model_root), "pib5edu")

    assert result["database"]["joints"]["calibrations"]["preserved"] == 26
    kept = db.session.get(JointCalibration, "elbow_left")
    db.session.refresh(kept)
    assert kept.offset_rad == pytest.approx(0.042)
    assert kept.direction == -1
    assert kept.verified is True


# --- the served manifest --------------------------------------------------


def test_a_native_bundle_without_mapping_is_served(
    app, app_ctx, model_root, tmp_path: Path
):
    _activate("pib5advanced")
    zip_path = _bundle_zip(tmp_path, version="v-native", mapping=False)

    install_bundle(str(zip_path), str(model_root), "pib5advanced")

    with app.test_client() as client:
        response = client.get("/robot-model/manifest.json")
        model_response = client.get("/robot-model/model.json")

    assert response.status_code == 200
    body = response.get_json()
    assert body["variant"] == "pib5advanced"
    assert body["joints"] == 44
    assert len(body["jointNames"]) == 26
    assert len(body["jointKeys"]) == 26
    assert len(body["motors"]) == 26
    assert body["files"]["mapping"] is None
    assert body["mappingSha256"] is None
    assert body["integrity"] == "ok"
    assert model_response.status_code == 200
    assert model_response.get_json()["build"] == "build-a"


def test_the_manifest_names_the_release_joint_keys(
    app, app_ctx, model_root, tmp_path: Path
):
    _activate("pib5edu")
    zip_path = _bundle_zip(tmp_path)
    install_bundle(str(zip_path), str(model_root), "pib5edu")

    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    expected_keys = {entry["key"] for entry in SHIPPED_CATALOGUE["joints"]}
    expected_names = {entry["urdfJoint"] for entry in SHIPPED_CATALOGUE["joints"]}
    assert set(body["jointKeys"]) == expected_keys
    assert set(body["jointNames"]) == expected_names


def test_each_variant_is_served_from_its_own_directory(
    app, app_ctx, model_root, tmp_path: Path
):
    catalogue = _catalogue()
    advanced = _bundle_zip(
        tmp_path,
        name="advanced",
        version="v-advanced",
        catalogue=catalogue,
        model=_model_document(catalogue, build="build-advanced"),
    )
    edu = _bundle_zip(
        tmp_path,
        name="edu",
        version="v-edu",
        catalogue=catalogue,
        model=_model_document(catalogue, build="build-edu"),
    )
    install_bundle(str(advanced), str(model_root), "pib5advanced", seed_db=False)
    install_bundle(str(edu), str(model_root), "pib5edu", seed_db=False)

    _activate("pib5advanced")
    with app.test_client() as client:
        advanced_manifest = client.get("/robot-model/manifest.json").get_json()
        advanced_model = client.get("/robot-model/model.json").get_json()

    _activate("pib5edu")
    robot_model_service.clear_manifest_cache()
    with app.test_client() as client:
        edu_manifest = client.get("/robot-model/manifest.json").get_json()
        edu_model = client.get("/robot-model/model.json").get_json()

    assert advanced_manifest["variant"] == "pib5advanced"
    assert advanced_model["build"] == "build-advanced"
    assert edu_manifest["variant"] == "pib5edu"
    assert edu_model["build"] == "build-edu"


def test_variants_endpoint_lists_installed_and_active(
    app, app_ctx, model_root, tmp_path: Path
):
    install_bundle(
        str(_bundle_zip(tmp_path, name="advanced")),
        str(model_root),
        "pib5advanced",
        seed_db=False,
    )
    install_bundle(
        str(_bundle_zip(tmp_path, name="edu")),
        str(model_root),
        "pib5edu",
        seed_db=False,
    )
    _activate("pib5edu")

    with app.test_client() as client:
        body = client.get("/robot-model/variants").get_json()

    assert body["variants"] == ["pib5advanced", "pib5edu"]
    assert body["active"] == "pib5edu"
    assert body["served"] == "pib5edu"


def test_an_active_variant_without_a_bundle_falls_back_to_the_legacy_root(
    app, app_ctx, model_root, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    legacy = tmp_path / "legacy"
    _write_bundle(legacy, version="v-legacy")
    monkeypatch.setenv("ROBOT_MODEL_DIR", str(legacy))
    robot_model_service.clear_manifest_cache()
    _activate("pib5advanced")

    with app.test_client() as client:
        body = client.get("/robot-model/manifest.json").get_json()

    assert body["version"] == "v-legacy"
    assert body["variant"] is None


# --- the pose reset -------------------------------------------------------


def _make_pose(name: str, motor_name: str = "elbow_left") -> Pose:
    pose = Pose(name=name, deletable=True)
    pose.motor_positions = [MotorPosition(position=100, motor_name=motor_name)]
    db.session.add(pose)
    db.session.flush()
    return pose


def test_install_preserves_calibration_and_startup_poses(
    app_ctx, model_root, tmp_path: Path
):
    _make_pose("wave")
    db.session.commit()

    zip_path = _bundle_zip(tmp_path)
    result = install_bundle(str(zip_path), str(model_root), "pib5edu")

    poses = result["database"]["poses"]
    assert poses["deleted"] == 1
    assert poses["preserved"] == ["Calibration", "Startup/Resting"]
    names = {pose.name for pose in Pose.query.all()}
    assert names == {"Calibration", "Startup/Resting"}
    assert MotorPosition.query.filter_by(motor_name="elbow_left").count() == 2


def test_install_deletes_every_user_pose_and_logs_the_referencing_program(
    app_ctx, model_root, tmp_path: Path, caplog: pytest.LogCaptureFixture
):
    pose_used = _make_pose("wave")
    _make_pose("bow")
    db.session.add(
        Program(
            name="wave_program",
            code_visual=json.dumps({"pose_id": pose_used.pose_id}),
        )
    )
    db.session.commit()

    caplog.set_level(logging.INFO, logger="service.pose_service")
    zip_path = _bundle_zip(tmp_path)
    result = install_bundle(str(zip_path), str(model_root), "pib5advanced")

    deleted = result["database"]["poses"]["deleted"]
    assert deleted >= 2
    assert {pose.name for pose in Pose.query.all()} == {
        "Calibration",
        "Startup/Resting",
    }
    assert MotorPosition.query.filter_by(motor_name="elbow_left").count() == 2
    # The program itself is untouched; only its pose is gone.
    assert Program.query.filter_by(name="wave_program").one() is not None

    text = caplog.text
    assert "wave" in text
    assert "wave_program" in text
    assert f"deleted {deleted} pose(s)" in text


def test_a_pose_referenced_by_a_program_does_not_fail_the_install(
    app_ctx, model_root, tmp_path: Path
):
    pose = _make_pose("reach")
    db.session.add(
        Program(name="reach_program", code_visual=json.dumps({"pose": pose.pose_id}))
    )
    db.session.commit()

    zip_path = _bundle_zip(tmp_path)
    result = install_bundle(str(zip_path), str(model_root), "pib5edu")

    assert result["variant"] == "pib5edu"
    assert Pose.query.filter_by(name="reach").first() is None


def test_an_install_keeps_the_system_poses_available(
    app, app_ctx, model_root, tmp_path: Path
):
    install_bundle(str(_bundle_zip(tmp_path)), str(model_root), "pib5advanced")

    with app.test_client() as client:
        startup = client.get("/pose/by-name/Startup/Resting")
        calibration = client.get("/pose/by-name/Calibration")

    assert startup.status_code == 200
    assert calibration.status_code == 200
    assert {pose.name for pose in Pose.query.all()} == {
        "Calibration",
        "Startup/Resting",
    }


def test_calibrating_a_motor_without_a_startup_pose_still_works(app_ctx):
    """The pose reset removes the startup pose; a later zero calibration has to survive it."""
    from service import motor_service

    Pose.query.delete()
    db.session.commit()

    result = motor_service.calibrate_motor_zero("elbow_left")

    assert result == {"name": "elbow_left", "calibrated": True}


def test_an_aliased_bundle_is_stamped_with_the_variant_it_serves(
    tmp_path: Path, model_root: Path
):
    """pib4edu installs the pib5edu bundle; the installed copy names its hardware variant.

    Without the stamp version.json would keep naming pib5edu while the bundle sits in
    <root>/pib4edu and serves a pib4edu robot.
    """
    bundle = _write_bundle(tmp_path / "edu-dir")
    version_path = bundle / "version.json"
    document = json.loads(version_path.read_text(encoding="utf-8"))
    document["variant"] = "pib5edu"
    version_path.write_text(json.dumps(document), encoding="utf-8")
    zip_path = _zip_bundle(bundle, tmp_path / "edu.zip")

    install_bundle(str(zip_path), str(model_root), "pib4edu")

    installed = json.loads(
        (model_root / "pib4edu" / "version.json").read_text(encoding="utf-8")
    )
    assert installed["variant"] == "pib4edu"
    assert installed["assetVariant"] == "pib5edu"
    assert installed["version"] == "v1.0.0-test"

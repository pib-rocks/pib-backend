"""The joint data a release ships: catalogue, definition, binding and calibration."""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import pytest

from app.app import db
from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from service.joint_service import (
    CATALOGUE_PATH,
    EXPECTED_JOINT_COUNT,
    JOINT_DATA_VARIANTS,
    JointCatalogueError,
    load_catalogue,
    seed_joint_data,
)
from seed_profiles import get_profile

REPO_FLASK_DIR = Path(__file__).resolve().parents[2] / "pib_api" / "flask"

#: The release catalogue is the artifact, not a test fixture: a test that rewrites
#: it must start from exactly what ships.
SHIPPED_CATALOGUE = json.loads(CATALOGUE_PATH.read_text(encoding="utf-8"))


def _variant_count(variant: str) -> int:
    return VariantBinding.query.filter_by(variant=variant).count()


def _binding(variant: str, joint_key: str) -> VariantBinding:
    return VariantBinding.query.filter_by(variant=variant, joint_key=joint_key).one()


def _write_catalogue(tmp_path: Path, document: dict) -> Path:
    path = tmp_path / "catalogue.json"
    path.write_text(json.dumps(document), encoding="utf-8")
    return path


@pytest.fixture()
def catalogue_copy(tmp_path: Path) -> dict:
    """A deep copy of the shipped catalogue, safe to break per test."""
    return json.loads(json.dumps(SHIPPED_CATALOGUE))


# --- the release artifact -------------------------------------------------


def test_the_catalogue_ships_beside_the_flask_package():
    assert CATALOGUE_PATH.is_file()
    assert CATALOGUE_PATH.parent == REPO_FLASK_DIR
    assert CATALOGUE_PATH.name == "joint_catalogue.json"


def test_the_catalogue_holds_the_26_release_joints():
    entries = load_catalogue()

    assert len(entries) == EXPECTED_JOINT_COUNT == 26
    keys = [entry["key"] for entry in entries]
    assert len(set(keys)) == 26
    urdf_names = [entry["urdf_joint"] for entry in entries]
    assert len(set(urdf_names)) == 26
    # The public key names the joint inside the model with a dof_ prefix.
    assert all(urdf_name == f"dof_{key}" for key, urdf_name in zip(keys, urdf_names))
    assert {"elbow_left", "elbow_right", "wrist_left", "wrist_right"} <= set(keys)


def test_the_catalogue_matches_the_motor_mapping_of_every_joint_variant():
    keys = {entry["key"] for entry in load_catalogue()}

    for variant in JOINT_DATA_VARIANTS:
        assert set(get_profile(variant).motor_mapping) == keys, variant


def test_a_missing_joint_is_refused_by_name(catalogue_copy, tmp_path):
    dropped = catalogue_copy["joints"].pop(0)["key"]
    path = _write_catalogue(tmp_path, catalogue_copy)

    # The release path knows which names to expect, so the error names the gap.
    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(path, expected_keys={"elbow_left", "elbow_right"})

    assert dropped in str(error.value)
    assert "missing" in str(error.value)


def test_a_short_catalogue_is_refused_on_its_own(app_ctx, catalogue_copy, tmp_path):
    catalogue_copy["joints"].pop(0)
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(path)

    assert "25" in str(error.value)
    assert "26" in str(error.value)


def test_the_seed_names_a_joint_missing_from_the_catalogue(
    app_ctx, catalogue_copy, tmp_path
):
    dropped = catalogue_copy["joints"].pop(0)["key"]
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        seed_joint_data(db.session, path=path)

    assert dropped in str(error.value)
    assert "missing" in str(error.value)


def test_an_extra_joint_is_refused_by_name(catalogue_copy, tmp_path):
    extra = json.loads(json.dumps(catalogue_copy["joints"][0]))
    extra["key"] = "elbow_extra"
    extra["urdfJoint"] = "dof_elbow_extra"
    catalogue_copy["joints"].append(extra)
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(path)

    assert "elbow_extra" in str(error.value)


def test_the_seed_names_a_joint_the_profiles_do_not_drive(
    app_ctx, catalogue_copy, tmp_path
):
    extra = json.loads(json.dumps(catalogue_copy["joints"][0]))
    extra["key"] = "elbow_extra"
    extra["urdfJoint"] = "dof_elbow_extra"
    catalogue_copy["joints"].append(extra)
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        seed_joint_data(db.session, path=path)

    assert "elbow_extra" in str(error.value)
    assert "unexpected" in str(error.value)


def test_a_duplicate_joint_is_refused_by_name(catalogue_copy, tmp_path):
    catalogue_copy["joints"][1] = json.loads(json.dumps(catalogue_copy["joints"][0]))
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(path)

    assert "elbow_left" in str(error.value)
    assert "twice" in str(error.value)


def test_a_duplicate_model_joint_is_refused_by_name(catalogue_copy, tmp_path):
    catalogue_copy["joints"][1]["urdfJoint"] = catalogue_copy["joints"][0]["urdfJoint"]
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(path)

    assert "dof_elbow_left" in str(error.value)


def test_a_missing_catalogue_file_is_refused(tmp_path):
    with pytest.raises(JointCatalogueError) as error:
        load_catalogue(tmp_path / "absent.json")

    assert "cannot be read" in str(error.value)


def test_a_broken_seed_writes_nothing(app_ctx, catalogue_copy, tmp_path):
    """The named error has to arrive before the joint tables are touched."""
    JointCalibration.query.delete()
    VariantBinding.query.delete()
    JointDefinition.query.delete()
    db.session.commit()

    catalogue_copy["joints"].pop()
    path = _write_catalogue(tmp_path, catalogue_copy)

    with pytest.raises(JointCatalogueError):
        seed_joint_data(db.session, path=path)

    assert JointDefinition.query.count() == 0
    assert VariantBinding.query.count() == 0
    assert JointCalibration.query.count() == 0


# --- the definition -------------------------------------------------------


def test_the_seed_writes_26_definitions(app_ctx):
    JointDefinition.query.delete()
    db.session.commit()

    stats = seed_joint_data(db.session)
    db.session.commit()

    assert stats["definitions"] == {"created": 26, "updated": 0}
    assert JointDefinition.query.count() == 26


def test_a_definition_carries_the_release_geometry(app_ctx):
    definition = db.session.get(JointDefinition, "elbow_left")

    assert definition is not None
    assert definition.urdf_joint == "dof_elbow_left"
    assert definition.mechanical_min_rad == pytest.approx(0.0)
    assert definition.mechanical_max_rad == pytest.approx(2.35619)
    # Operational limits start at the mechanical ones and are narrowed later.
    assert definition.operational_min_rad == pytest.approx(
        definition.mechanical_min_rad
    )
    assert definition.operational_max_rad == pytest.approx(
        definition.mechanical_max_rad
    )
    assert definition.zero_rad == pytest.approx(math.pi / 4)
    assert definition.ratio == 1.0
    assert definition.curve is None


def test_the_wrist_definition_keeps_its_symmetric_limits(app_ctx):
    definition = db.session.get(JointDefinition, "wrist_left")

    assert definition.mechanical_min_rad == pytest.approx(-0.523599)
    assert definition.mechanical_max_rad == pytest.approx(0.523599)


def test_the_nominal_zero_offsets_are_per_joint_family(app_ctx):
    """The servo centre of a shoulder and an elbow is not the joint's own zero."""
    for key in ("shoulder_vertical_left", "shoulder_horizontal_right"):
        assert db.session.get(JointDefinition, key).zero_rad == pytest.approx(
            math.pi / 2
        ), key
    for key in ("elbow_left", "elbow_right"):
        assert db.session.get(JointDefinition, key).zero_rad == pytest.approx(
            math.pi / 4
        ), key
    for key in (
        "index_left_stretch",
        "middle_right_stretch",
        "thumb_left_stretch",
        "thumb_right_stretch",
    ):
        definition = db.session.get(JointDefinition, key)
        assert definition.zero_rad == pytest.approx(math.pi / 4), key
        assert definition.ratio == 2.0, key
    for key in ("thumb_left_opposition", "thumb_right_opposition"):
        definition = db.session.get(JointDefinition, key)
        assert definition.zero_rad == pytest.approx(math.pi / 3), key
        assert definition.ratio == 1.5, key
    others = (
        "tilt_forward_motor",
        "turn_head_motor",
        "wrist_left",
        "wrist_right",
        "upper_arm_left_rotation",
        "lower_arm_right_rotation",
    )
    for key in others:
        definition = db.session.get(JointDefinition, key)
        assert definition.zero_rad == 0.0, key
        assert definition.ratio == 1.0, key


# --- the variant binding --------------------------------------------------


def test_every_joint_variant_gets_26_bindings(app_ctx):
    for variant in JOINT_DATA_VARIANTS:
        assert _variant_count(variant) == 26, variant
    assert VariantBinding.query.count() == 26 * len(JOINT_DATA_VARIANTS)


def test_an_advanced_binding_names_its_serial_motor(app_ctx):
    binding = _binding("pib5advanced", "elbow_left")

    assert (binding.controller_number, binding.motor_id) == (4, 38)
    assert binding.motor_name == "elbow_left"
    # upper_endpoint is 'max' on this motor, so it drives with the joint.
    assert binding.polarity == 1
    assert binding.ticks_per_rad is None
    assert binding.enabled is True


def test_an_advanced_binding_that_drives_the_other_way_is_negative(app_ctx):
    # elbow_right measures upper_endpoint 'min' on pib5advanced.
    assert _binding("pib5advanced", "elbow_right").polarity == -1
    assert _binding("pib5advanced", "elbow_left").polarity == 1


def test_an_edu_shoulder_horizontal_binding_drives_the_other_way(app_ctx):
    # pib5edu mounts shoulder_horizontal_left with upper_endpoint 'min';
    # the left and right shoulders must not share a polarity on this variant.
    assert _binding("pib5edu", "shoulder_horizontal_left").polarity == -1
    assert _binding("pib5edu", "shoulder_horizontal_right").polarity == 1


def test_an_edu_binding_names_its_servo(app_ctx):
    binding = _binding("pib5edu", "elbow_left")

    assert (binding.controller_number, binding.motor_id) == (4, 2)
    assert binding.motor_name == "elbow_left"
    # pib5edu inverts elbow_left, so the same joint binds the other way round.
    assert binding.polarity == -1


def test_the_two_variants_bind_the_same_joint_differently(app_ctx):
    advanced = _binding("pib5advanced", "elbow_left")
    edu = _binding("pib5edu", "elbow_left")

    assert (advanced.controller_number, advanced.motor_id) == (4, 38)
    assert (edu.controller_number, edu.motor_id) == (4, 2)
    assert advanced.motor_id != edu.motor_id
    assert advanced.polarity != edu.polarity


def test_soft_limits_are_radians_from_centidegrees(app_ctx):
    # pib5advanced cables the fingers around +/-180 degrees.
    finger = _binding("pib5advanced", "index_left_stretch")
    assert finger.motor_soft_min_rad == pytest.approx(math.radians(-180))
    assert finger.motor_soft_max_rad == pytest.approx(math.radians(180))

    # The edu fingers travel +/-90 degrees.
    edu_finger = _binding("pib5edu", "index_left_stretch")
    assert edu_finger.motor_soft_min_rad == pytest.approx(math.radians(-90))
    assert edu_finger.motor_soft_max_rad == pytest.approx(math.radians(90))


def test_a_narrowed_motor_range_reaches_the_binding(app_ctx):
    # tilt_forward_motor is narrowed to -2000..4500 centidegrees on pib5advanced.
    binding = _binding("pib5advanced", "tilt_forward_motor")
    assert binding.motor_soft_min_rad == pytest.approx(math.radians(-20))
    assert binding.motor_soft_max_rad == pytest.approx(math.radians(45))


def test_polarity_only_ever_is_one_or_minus_one(app_ctx):
    polarities = {binding.polarity for binding in VariantBinding.query.all()}
    assert polarities == {-1, 1}


# --- the calibration ------------------------------------------------------


def test_the_seed_writes_a_nominal_calibration_per_joint(app_ctx):
    calibration = db.session.get(JointCalibration, "elbow_left")

    assert JointCalibration.query.count() == 26
    assert calibration.direction == 1
    assert calibration.offset_rad == 0.0
    assert calibration.curve is None
    assert calibration.active_cable_length_mm is None
    assert calibration.updated_at is not None


def test_a_reseed_restores_the_release_but_keeps_the_calibration(app_ctx):
    calibration = db.session.get(JointCalibration, "elbow_left")
    calibration.offset_rad = 0.1
    calibration.direction = -1
    calibration.curve = [[0.0, 0.0], [1.0, 1.05]]

    definition = db.session.get(JointDefinition, "elbow_left")
    definition.urdf_joint = "stale_joint_name"
    definition.zero_rad = 9.9
    definition.operational_max_rad = 0.0
    definition.ratio = 0.5

    binding = _binding("pib5advanced", "elbow_left")
    binding.motor_id = 999
    binding.polarity = -1
    binding.ticks_per_rad = 12.5
    db.session.commit()

    stats = seed_joint_data(db.session)
    db.session.commit()

    assert stats["calibrations"] == {"created": 0, "preserved": 26}

    kept = db.session.get(JointCalibration, "elbow_left")
    assert kept.offset_rad == 0.1
    assert kept.direction == -1
    assert kept.curve == [[0.0, 0.0], [1.0, 1.05]]

    restored = db.session.get(JointDefinition, "elbow_left")
    assert restored.urdf_joint == "dof_elbow_left"
    assert restored.zero_rad == pytest.approx(math.pi / 4)
    assert restored.operational_max_rad == pytest.approx(2.35619)
    assert restored.ratio == 1.0

    rebound = _binding("pib5advanced", "elbow_left")
    assert rebound.motor_id == 38
    assert rebound.polarity == 1
    # The nominal binding is release data, so it is restored too.
    assert rebound.ticks_per_rad is None


def test_a_measured_calibration_is_preserved_in_full(app_ctx):
    """Every field a robot measured survives; the seed only adds missing rows."""
    calibration = db.session.get(JointCalibration, "wrist_right")
    calibration.direction = -1
    calibration.offset_rad = 0.02
    calibration.active_cable_length_mm = 142.5
    db.session.commit()

    seed_joint_data(db.session)
    db.session.commit()

    kept = db.session.get(JointCalibration, "wrist_right")
    assert kept.direction == -1
    assert kept.offset_rad == 0.02
    assert kept.active_cable_length_mm == 142.5
    assert JointCalibration.query.count() == 26


def test_a_missing_calibration_row_is_restored(app_ctx):
    db.session.delete(db.session.get(JointCalibration, "wrist_left"))
    db.session.commit()

    stats = seed_joint_data(db.session)
    db.session.commit()

    assert stats["calibrations"] == {"created": 1, "preserved": 25}
    restored = db.session.get(JointCalibration, "wrist_left")
    assert restored.direction == 1
    assert restored.offset_rad == 0.0


# --- idempotency and the CLI ----------------------------------------------


def test_a_reseed_writes_no_duplicate_rows(app_ctx):
    first = seed_joint_data(db.session)
    db.session.commit()
    second = seed_joint_data(db.session)
    db.session.commit()

    assert first["definitions"] == {"created": 0, "updated": 26}
    assert first["bindings"] == {"created": 0, "updated": 78}
    assert second == first
    assert JointDefinition.query.count() == 26
    assert VariantBinding.query.count() == 78
    assert JointCalibration.query.count() == 26


def test_the_service_does_not_commit(app_ctx):
    """The caller owns the transaction, so a rollback leaves nothing behind."""
    JointDefinition.query.delete()
    VariantBinding.query.delete()
    JointCalibration.query.delete()
    db.session.commit()

    seed_joint_data(db.session)
    db.session.rollback()

    assert JointDefinition.query.count() == 0
    assert VariantBinding.query.count() == 0
    assert JointCalibration.query.count() == 0


def test_seed_db_creates_the_joint_data(app_ctx):
    """The shared fixture already seeded through the CLI."""
    assert JointDefinition.query.count() == 26
    assert VariantBinding.query.count() == 78
    assert JointCalibration.query.count() == 26


def test_seed_db_repairs_a_variant_added_after_the_database_was_seeded(app_ctx):
    """A pib4edu robot seeded by an older image gains its bindings on restart.

    Such a database holds the joint data of pib5advanced and pib5edu only, so the
    motor node has no table to convert a stored position and rejects every joint
    command. The repair branch of ``seed_db`` runs on every container start and
    has to restore the missing bindings without losing the measured calibration.
    """
    from click.testing import CliRunner

    from commands import seed_db

    VariantBinding.query.filter_by(variant="pib4edu").delete()
    calibration = db.session.get(JointCalibration, "elbow_left")
    calibration.offset_rad = 0.1
    calibration.direction = -1
    db.session.commit()
    assert _variant_count("pib4edu") == 0
    assert VariantBinding.query.count() == 52

    result = CliRunner().invoke(seed_db, [])

    assert result.exit_code == 0, result.output
    db.session.expire_all()
    assert _variant_count("pib4edu") == 26
    assert VariantBinding.query.count() == 26 * len(JOINT_DATA_VARIANTS)
    # The pib4edu binding names the servo the profile drives the joint with.
    binding = _binding("pib4edu", "elbow_left")
    assert (binding.controller_number, binding.motor_id) == (3, 8)
    kept = db.session.get(JointCalibration, "elbow_left")
    assert kept.offset_rad == 0.1
    assert kept.direction == -1


def test_the_seed_joints_command_restores_an_existing_database(app_ctx):
    from click.testing import CliRunner

    from commands import seed_joints

    definition = db.session.get(JointDefinition, "elbow_left")
    definition.zero_rad = 4.2
    calibration = db.session.get(JointCalibration, "elbow_left")
    calibration.offset_rad = 0.1
    db.session.commit()

    result = CliRunner().invoke(seed_joints)

    assert result.exit_code == 0, result.output
    assert "created" in result.output
    db.session.expire_all()
    assert db.session.get(JointDefinition, "elbow_left").zero_rad == pytest.approx(
        math.pi / 4
    )
    assert db.session.get(JointCalibration, "elbow_left").offset_rad == 0.1

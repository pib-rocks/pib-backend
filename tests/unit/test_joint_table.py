"""The driver-side joint table and the one joint-motor transform (PR-2386).

The database here is built from the S3 schema and the release catalogue, so a
test proves the driver reads what the backend seeds, not what the driver wishes
the backend seeded. The 18 mimic joints stay in the robot model; nothing in this
module or these tests knows about them beyond the published names being the 26
``dof_`` names the model computes them from.
"""

from __future__ import annotations

import json
import math
import sqlite3
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
PIB_MOTORS_ROOT = REPO_ROOT / "ros_packages" / "motors" / "pib_motors"
CATALOGUE_PATH = REPO_ROOT / "pib_api" / "flask" / "joint_catalogue.json"

if str(PIB_MOTORS_ROOT) not in sys.path:
    sys.path.insert(0, str(PIB_MOTORS_ROOT))

from pib_motors.joint_table import (  # noqa: E402
    DEFAULT_DATABASE_PATH,
    EXPECTED_JOINT_COUNT,
    EXPECTED_JOINT_KEYS,
    JointTableError,
    OperationalLimitError,
    UnverifiedJointError,
    load_joint_table,
)

#: The release catalogue is the artifact, not a test fixture.
CATALOGUE = json.loads(CATALOGUE_PATH.read_text(encoding="utf-8"))

#: The columns the S3 migration creates; kept in the same shape the backend
#: seeds so a reader that works here works on the robot's database.
SCHEMA = """
CREATE TABLE joint_definition (
    key VARCHAR(64) NOT NULL PRIMARY KEY,
    urdf_joint VARCHAR(64) NOT NULL UNIQUE,
    zero_rad FLOAT NOT NULL DEFAULT 0,
    mechanical_min_rad FLOAT NOT NULL,
    mechanical_max_rad FLOAT NOT NULL,
    operational_min_rad FLOAT NOT NULL,
    operational_max_rad FLOAT NOT NULL,
    ratio FLOAT NOT NULL DEFAULT 1,
    curve JSON
);
CREATE TABLE variant_binding (
    variant VARCHAR(32) NOT NULL,
    joint_key VARCHAR(64) NOT NULL,
    controller_number INTEGER NOT NULL,
    motor_id INTEGER NOT NULL,
    motor_name VARCHAR(64) NOT NULL,
    polarity INTEGER NOT NULL,
    ticks_per_rad FLOAT,
    motor_soft_min_rad FLOAT NOT NULL,
    motor_soft_max_rad FLOAT NOT NULL,
    enabled BOOLEAN NOT NULL DEFAULT 1,
    PRIMARY KEY (variant, joint_key),
    FOREIGN KEY (joint_key) REFERENCES joint_definition (key)
);
CREATE TABLE joint_calibration (
    joint_key VARCHAR(64) NOT NULL PRIMARY KEY,
    direction INTEGER NOT NULL DEFAULT 1,
    offset_rad FLOAT NOT NULL DEFAULT 0,
    curve JSON,
    active_cable_length_mm FLOAT,
    verified BOOLEAN NOT NULL DEFAULT 0,
    verified_at DATETIME,
    updated_at DATETIME NOT NULL,
    FOREIGN KEY (joint_key) REFERENCES joint_definition (key)
);
CREATE TABLE system_property (
    key VARCHAR(100) NOT NULL PRIMARY KEY,
    value TEXT NOT NULL,
    value_type VARCHAR(20) NOT NULL,
    source VARCHAR(20) NOT NULL,
    created_at DATETIME NOT NULL,
    updated_at DATETIME NOT NULL
);
"""

VARIANT = "pib5advanced"
UPDATED_AT = "2026-01-01 00:00:00.000000"


class Database:
    """A temporary backend database seeded with the release joint data.

    Every joint is verified and nominal (direction 1, ratio 1, offset 0) so a
    test that cares about the transform does not have to restate the geometry.
    """

    def __init__(self, path: Path) -> None:
        self.path = path
        self._connection = sqlite3.connect(path)
        self._connection.executescript(SCHEMA)
        self._seed()

    def close(self) -> None:
        self._connection.close()

    # --- seeding ---------------------------------------------------------

    def _seed(self) -> None:
        for index, entry in enumerate(CATALOGUE["joints"]):
            self.execute(
                "INSERT INTO joint_definition (key, urdf_joint, zero_rad,"
                " mechanical_min_rad, mechanical_max_rad, operational_min_rad,"
                " operational_max_rad, ratio, curve)"
                " VALUES (?, ?, 0.0, ?, ?, ?, ?, 1.0, NULL)",
                (
                    entry["key"],
                    entry["urdfJoint"],
                    entry["limitsRad"][0],
                    entry["limitsRad"][1],
                    entry["limitsRad"][0],
                    entry["limitsRad"][1],
                ),
            )
            self.execute(
                "INSERT INTO variant_binding (variant, joint_key, controller_number,"
                " motor_id, motor_name, polarity, ticks_per_rad, motor_soft_min_rad,"
                " motor_soft_max_rad, enabled)"
                " VALUES (?, ?, 0, ?, ?, 1, NULL, ?, ?, 1)",
                (
                    VARIANT,
                    entry["key"],
                    index + 1,
                    entry["key"],
                    math.radians(-180.0),
                    math.radians(180.0),
                ),
            )
            self.execute(
                "INSERT INTO joint_calibration (joint_key, direction, offset_rad,"
                " curve, active_cable_length_mm, verified, verified_at, updated_at)"
                " VALUES (?, 1, 0.0, NULL, NULL, 1, NULL, ?)",
                (entry["key"], UPDATED_AT),
            )
        self.set_property("hardware.variant", VARIANT)
        self._connection.commit()

    # --- access ----------------------------------------------------------

    def execute(self, sql: str, parameters: tuple = ()) -> None:
        self._connection.execute(sql, parameters)
        self._connection.commit()

    def set_property(self, key: str, value: str) -> None:
        self.execute(
            "INSERT OR REPLACE INTO system_property"
            " (key, value, value_type, source, created_at, updated_at)"
            " VALUES (?, ?, 'str', 'default', ?, ?)",
            (key, value, UPDATED_AT, UPDATED_AT),
        )

    def set_calibration(self, joint_key: str, **fields) -> None:
        assignments = ", ".join(f"{name} = ?" for name in fields)
        self.execute(
            f"UPDATE joint_calibration SET {assignments} WHERE joint_key = ?",
            (*fields.values(), joint_key),
        )

    def set_binding(self, joint_key: str, variant: str = VARIANT, **fields) -> None:
        assignments = ", ".join(f"{name} = ?" for name in fields)
        self.execute(
            f"UPDATE variant_binding SET {assignments}"
            " WHERE variant = ? AND joint_key = ?",
            (*fields.values(), variant, joint_key),
        )

    def set_definition(self, joint_key: str, **fields) -> None:
        assignments = ", ".join(f"{name} = ?" for name in fields)
        self.execute(
            f"UPDATE joint_definition SET {assignments} WHERE key = ?",
            (*fields.values(), joint_key),
        )

    def drop_table(self, table: str) -> None:
        self.execute(f"DROP TABLE {table}")

    def add_binding(self, variant: str, joint_key: str, **fields) -> None:
        values = {
            "controller_number": 0,
            "motor_id": 99,
            "motor_name": joint_key,
            "polarity": 1,
            "ticks_per_rad": None,
            "motor_soft_min_rad": math.radians(-180.0),
            "motor_soft_max_rad": math.radians(180.0),
            "enabled": 1,
            **fields,
        }
        self.execute(
            "INSERT INTO variant_binding (variant, joint_key, controller_number,"
            " motor_id, motor_name, polarity, ticks_per_rad, motor_soft_min_rad,"
            " motor_soft_max_rad, enabled)"
            " VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            (
                variant,
                joint_key,
                values["controller_number"],
                values["motor_id"],
                values["motor_name"],
                values["polarity"],
                values["ticks_per_rad"],
                values["motor_soft_min_rad"],
                values["motor_soft_max_rad"],
                values["enabled"],
            ),
        )

    def add_variant(self, variant: str) -> None:
        """Bind every joint on another variant, as a second seed profile does."""
        for key in EXPECTED_JOINT_KEYS:
            self.add_binding(variant, key)


class FailingStatement:
    """A stand-in for the module's ``_connect`` whose one statement fails.

    The backend keeps this database in WAL mode and writes a ``-shm`` beside it.
    The driver reads the same directory read-only, so while the backend restarts
    the database and its log are visible and the ``-shm`` is not, and a statement
    fails with ``sqlite3.OperationalError``. This pretends to be that connection:
    every other statement still reaches the real database, so a test names the read
    that failed instead of taking the whole file away.
    """

    def __init__(self, statement: str) -> None:
        self.statement = statement
        #: Flip to False to let the same connection serve the statement again.
        self.enabled = True
        self.attempts: list[str] = []
        self._connection: sqlite3.Connection | None = None

    def __call__(self, db_path: Path) -> FailingStatement:
        """Open a real read-only-equivalent connection and stand in for it."""
        self._connection = sqlite3.connect(str(db_path))
        self._connection.row_factory = sqlite3.Row
        return self

    @property
    def row_factory(self):
        return self._connection.row_factory

    @row_factory.setter
    def row_factory(self, value) -> None:
        self._connection.row_factory = value

    def execute(self, sql: str, parameters: tuple = ()):
        self.attempts.append(sql)
        if self.enabled and self.statement in sql:
            raise sqlite3.OperationalError("unable to open database file")
        return self._connection.execute(sql, parameters)

    def close(self) -> None:
        self._connection.close()


def failing_statement(
    monkeypatch: pytest.MonkeyPatch, statement: str
) -> FailingStatement:
    """Make the joint table's one statement fail the way a live WAL can."""
    import pib_motors.joint_table as joint_table_module

    failure = FailingStatement(statement)
    monkeypatch.setattr(joint_table_module, "_connect", failure)
    return failure


@pytest.fixture()
def database(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Database:
    """A seeded database; the environment never decides which one a test reads."""
    monkeypatch.delenv("PIB_JOINT_DB_PATH", raising=False)
    monkeypatch.delenv("PIB_HARDWARE_VARIANT", raising=False)
    database = Database(tmp_path / "pibdata.db")
    yield database
    database.close()


@pytest.fixture()
def table(database: Database):
    return load_joint_table(database.path)


# --- the tables the driver reads ------------------------------------------


def test_the_driver_expects_exactly_the_release_joints():
    """The driver's list may not drift from the release catalogue."""
    assert EXPECTED_JOINT_COUNT == 26
    assert len(EXPECTED_JOINT_KEYS) == 26
    assert EXPECTED_JOINT_KEYS == tuple(entry["key"] for entry in CATALOGUE["joints"])


def test_the_loader_reads_all_26_joints(table):
    assert table.variant == VARIANT
    assert len(table.joints) == 26
    assert table.stable_keys() == EXPECTED_JOINT_KEYS

    elbow = table.joint("elbow_left")
    assert elbow.urdf_joint == "dof_elbow_left"
    assert elbow.binding.motor_name == "elbow_left"
    assert elbow.binding.controller_number == 0
    assert elbow.calibration.verified is True


def test_a_missing_table_is_named(database):
    database.drop_table("joint_calibration")

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "joint_calibration" in str(error.value)
    assert "no table" in str(error.value)


def test_a_missing_row_names_the_joint_and_the_table(database):
    database.execute("DELETE FROM joint_calibration WHERE joint_key = 'wrist_left'")

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "wrist_left" in str(error.value)
    assert "joint_calibration" in str(error.value)


def test_a_missing_binding_names_the_joint_and_the_table(database):
    database.execute(
        "DELETE FROM variant_binding"
        " WHERE variant = ? AND joint_key = 'turn_head_motor'",
        (VARIANT,),
    )

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "turn_head_motor" in str(error.value)
    assert "variant_binding" in str(error.value)


def test_an_extra_definition_is_refused_rather_than_ignored(database):
    database.execute(
        "INSERT INTO joint_definition (key, urdf_joint, zero_rad,"
        " mechanical_min_rad, mechanical_max_rad, operational_min_rad,"
        " operational_max_rad, ratio, curve)"
        " VALUES ('elbow_extra', 'dof_elbow_extra', 0.0, 0.0, 1.0, 0.0, 1.0, 1.0, NULL)"
    )

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "elbow_extra" in str(error.value)


def test_a_database_that_is_not_there_is_named(tmp_path):
    missing = tmp_path / "absent.db"

    with pytest.raises(JointTableError) as error:
        load_joint_table(missing)

    assert str(missing) in str(error.value)


def test_the_driver_reads_the_database_read_only(database):
    """A command path must not be able to write the backend's database."""
    table = load_joint_table(database.path)
    assert table.joint("elbow_left").key == "elbow_left"

    import pib_motors.joint_table as joint_table_module

    connection = joint_table_module._connect(database.path)
    try:
        with pytest.raises(sqlite3.OperationalError):
            connection.execute("DELETE FROM joint_definition")
    finally:
        connection.close()


# --- the active variant ---------------------------------------------------


def test_the_variant_comes_from_the_stored_system_property(database):
    database.add_variant("pib5edu")
    database.set_binding("elbow_left", variant="pib5edu", motor_id=2, polarity=-1)
    database.set_property("hardware.variant", "pib5edu")

    table = load_joint_table(database.path)

    assert table.variant == "pib5edu"
    assert table.joint("elbow_left").binding.motor_id == 2
    assert table.joint("elbow_left").binding.polarity == -1


def test_the_variant_argument_wins_over_the_stored_property(database):
    database.add_variant("pib5edu")
    database.set_binding("elbow_left", variant="pib5edu", motor_id=2)

    table = load_joint_table(database.path, variant="pib5edu")

    assert table.joint("elbow_left").binding.motor_id == 2


def test_the_environment_names_the_database_and_the_variant(
    database, monkeypatch: pytest.MonkeyPatch
):
    database.add_variant("pib5edu")
    database.set_binding("elbow_left", variant="pib5edu", motor_id=2)
    monkeypatch.setenv("PIB_JOINT_DB_PATH", str(database.path))
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", "pib5edu")

    table = load_joint_table()

    assert table.variant == "pib5edu"
    assert table.joint("elbow_left").binding.motor_id == 2


def test_a_variant_missing_part_of_its_bindings_is_named(database):
    database.add_variant("pib5edu")
    database.execute(
        "DELETE FROM variant_binding"
        " WHERE variant = 'pib5edu' AND joint_key = 'wrist_right'"
    )

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path, variant="pib5edu")

    assert "wrist_right" in str(error.value)
    assert "variant_binding" in str(error.value)


def test_an_unknown_variant_is_refused(database):
    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path, variant="pib4edu")

    assert "pib4edu" in str(error.value)


def test_a_missing_hardware_variant_property_is_named(database):
    database.execute("DELETE FROM system_property WHERE key = 'hardware.variant'")

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "hardware.variant" in str(error.value)
    assert "PIB_HARDWARE_VARIANT" in str(error.value)


def test_the_default_database_path_is_the_robot_data_volume():
    assert str(DEFAULT_DATABASE_PATH) == "/data/pibdata.db"


# --- names on the wire ----------------------------------------------------


def test_a_key_and_its_dof_name_are_the_same_joint(table):
    by_key = table.joint("elbow_left")
    by_dof = table.joint("dof_elbow_left")

    assert by_key is by_dof
    assert by_key is table.joint("elbow_left")
    # The motor name is the stable key in the release bindings.
    assert by_key is table.joint(by_key.motor_name)


def test_the_published_names_are_exactly_the_26_dof_names(table):
    published = table.published_joint_names()

    assert len(published) == 26 == len(set(published))
    assert set(published) == {f"dof_{key}" for key in EXPECTED_JOINT_KEYS}
    assert all(name.startswith("dof_") for name in published)


def test_no_follower_is_published(table):
    """The 18 mimic joints are computed by the model, never sent on the wire."""
    published = table.published_joint_names()

    for follower in (
        "dof_index_left_follower",
        "dof_thumb_right_follower",
        "index_left_follower",
    ):
        assert follower not in published
        with pytest.raises(JointTableError):
            table.joint(follower)


def test_an_unknown_name_never_falls_back_to_a_one_to_one_mapping(table):
    with pytest.raises(JointTableError) as error:
        table.joint("elbow_left_typo")

    assert "elbow_left_typo" in str(error.value)


# --- the transform --------------------------------------------------------


def test_plus_five_degrees_is_five_hundred_centidegrees(table):
    """Direction 1, ratio 1, offset 0: the joint moves with the motor."""
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500


def test_a_negative_direction_turns_the_command_around(database):
    database.set_calibration("elbow_left", direction=-1)
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == -500


def test_the_ratio_scales_the_command(database):
    database.set_definition("elbow_left", ratio=2.0)
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 1000


def test_zero_and_offset_shift_the_transform(database):
    """motor = direction * ratio * (joint - zero) + offset, in that order."""
    database.set_definition("elbow_left", zero_rad=math.radians(5.0))
    database.set_calibration("elbow_left", offset_rad=math.radians(10.0))
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 1000
    assert table.joint_to_motor_centideg("elbow_left", math.radians(10.0)) == 1500


def test_the_actuator_polarity_is_not_applied_a_second_time(table):
    """The actuator already applied its sign; the transform must not."""
    joint = table.joint("elbow_left")
    # The binding's polarity is not part of the transform.
    assert joint.binding.polarity == 1
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500


def test_a_binding_polarity_that_disagrees_with_the_actuator_is_refused(
    database,
):
    database.set_binding("elbow_right", polarity=-1)
    table = load_joint_table(database.path)

    table.validate_actuator_sign("elbow_right", -1)

    with pytest.raises(JointTableError) as error:
        table.validate_actuator_sign("elbow_right", 1)

    assert "elbow_right" in str(error.value)
    assert "polarity" in str(error.value)


# --- refusals -------------------------------------------------------------


def test_an_unverified_joint_raises_a_named_error_and_returns_no_value(database):
    database.set_calibration("elbow_left", verified=0)
    table = load_joint_table(database.path)

    with pytest.raises(UnverifiedJointError) as error:
        table.joint_to_motor_centideg("elbow_left", math.radians(5.0))

    assert "elbow_left" in str(error.value)
    assert "not verified" in str(error.value)
    # It is a refusal, not a limit: the same value is fine once verified.
    assert isinstance(error.value, JointTableError)


def test_a_value_outside_the_operational_limits_raises_with_joint_and_limits(table):
    with pytest.raises(OperationalLimitError) as error:
        table.joint_to_motor_centideg("wrist_left", 0.6)

    assert "wrist_left" in str(error.value)
    assert "0.600000" in str(error.value)
    assert "-0.523599" in str(error.value)
    assert "0.523599" in str(error.value)
    assert error.value.min_rad == pytest.approx(-0.523599)
    assert error.value.max_rad == pytest.approx(0.523599)


def test_the_operational_limit_is_checked_before_any_clamping(database):
    """A narrowed operational limit refuses; it does not silently clamp."""
    database.set_definition(
        "wrist_left", operational_min_rad=-0.1, operational_max_rad=0.1
    )
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("wrist_left", 0.1) == 573
    with pytest.raises(OperationalLimitError):
        table.joint_to_motor_centideg("wrist_left", 0.2)


def test_a_command_beyond_the_motor_soft_limit_is_clamped(database):
    database.set_binding(
        "wrist_left",
        motor_soft_min_rad=math.radians(-10.0),
        motor_soft_max_rad=math.radians(10.0),
    )
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("wrist_left", 0.3) == 1000
    assert table.joint_to_motor_centideg("wrist_left", -0.3) == -1000


def test_a_non_finite_joint_position_is_refused(table):
    with pytest.raises(JointTableError) as error:
        table.joint_to_motor_centideg("elbow_left", math.inf)

    assert "elbow_left" in str(error.value)


# --- reading back ---------------------------------------------------------


def test_motor_to_joint_inverts_the_linear_transform(database):
    database.set_definition("wrist_left", zero_rad=0.01)
    database.set_calibration("wrist_left", direction=-1, offset_rad=0.02)
    database.set_definition("wrist_left", ratio=1.5)
    table = load_joint_table(database.path)

    commanded = table.joint_to_motor_centideg("wrist_left", 0.1)
    # -1 * 1.5 * (0.1 - 0.01) + 0.02 = -0.115 rad
    assert commanded == -659
    assert table.motor_to_joint_rad("wrist_left", commanded) == pytest.approx(
        0.1, abs=1e-4
    )


def test_motor_to_joint_shows_an_unverified_joint(database):
    """Display is not gated; only commanding a joint requires a calibration."""
    database.set_calibration("elbow_left", verified=0)
    table = load_joint_table(database.path)

    assert table.motor_to_joint_rad("elbow_left", 500) == pytest.approx(
        math.radians(5.0), abs=1e-6
    )
    with pytest.raises(UnverifiedJointError):
        table.joint_to_motor_centideg("elbow_left", math.radians(5.0))


def test_motor_to_joint_ignores_the_actuator_polarity(database):
    """The actuator already turned the hardware ticks into motor centidegrees."""
    database.set_binding("elbow_left", polarity=-1)
    table = load_joint_table(database.path)

    # Same measurement, same joint angle, whichever way the motor is bound.
    assert table.motor_to_joint_rad("elbow_left", 500) == pytest.approx(
        math.radians(5.0), abs=1e-6
    )


def test_a_curve_row_uses_the_curve_instead_of_the_linear_transform(database):
    curve = [[0.0, 0.0], [1.0, 2.0]]
    database.set_calibration("wrist_left", curve=json.dumps(curve))
    table = load_joint_table(database.path)

    # The linear transform would say 2865 centidegrees for 0.5 rad.
    assert table.joint_to_motor_centideg("wrist_left", 0.5) == 5730
    assert table.motor_to_joint_rad("wrist_left", 5730) == pytest.approx(0.5, abs=1e-4)


def test_an_empty_curve_falls_back_to_the_linear_transform(database):
    database.set_calibration("elbow_left", curve=json.dumps([]))
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500


def test_a_curve_is_clamped_to_the_motor_soft_limits_too(database):
    curve = [[0.0, 0.0], [1.0, 6.0]]
    database.set_calibration("wrist_left", curve=json.dumps(curve))
    database.set_binding("wrist_left", motor_soft_max_rad=math.radians(45.0))
    table = load_joint_table(database.path)

    assert table.joint_to_motor_centideg("wrist_left", 0.5) == 4500


def test_a_value_outside_the_curve_is_named(database):
    database.set_calibration("wrist_left", curve=json.dumps([[0.0, 0.0], [1.0, 2.0]]))
    database.set_definition(
        "wrist_left",
        operational_min_rad=-2.0,
        operational_max_rad=2.0,
        mechanical_min_rad=-2.0,
        mechanical_max_rad=2.0,
    )
    table = load_joint_table(database.path)

    with pytest.raises(JointTableError) as error:
        table.joint_to_motor_centideg("wrist_left", 1.5)

    assert "wrist_left" in str(error.value)
    assert "curve" in str(error.value)


def test_a_measurement_outside_the_curve_is_named(database):
    """No silent one-to-one fallback outside the calibrated span."""
    database.set_calibration("wrist_left", curve=json.dumps([[0.0, 0.0], [1.0, 2.0]]))
    table = load_joint_table(database.path)

    with pytest.raises(JointTableError) as error:
        table.motor_to_joint_rad("wrist_left", 20000)

    assert "wrist_left" in str(error.value)
    assert "motor" in str(error.value)


def test_a_broken_curve_is_refused(database):
    database.set_calibration("wrist_left", curve=json.dumps([[0.0, 0.0]]))
    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "wrist_left" in str(error.value)
    assert "curve" in str(error.value)


def test_a_model_name_without_the_dof_prefix_is_refused(database):
    database.set_definition("elbow_left", urdf_joint="elbow_left")
    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert "elbow_left" in str(error.value)
    assert "dof_" in str(error.value)


# --- reload ---------------------------------------------------------------


def test_reload_sees_a_recalibration_without_a_restart(database):
    table = load_joint_table(database.path)
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500

    database.set_calibration("elbow_left", offset_rad=math.radians(3.0))
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500

    table.reload()

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 800


def test_reload_picks_up_a_verification(database):
    database.set_calibration("elbow_left", verified=0)
    table = load_joint_table(database.path)
    with pytest.raises(UnverifiedJointError):
        table.joint_to_motor_centideg("elbow_left", math.radians(5.0))

    database.set_calibration("elbow_left", verified=1)
    table.reload()

    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500


def _assert_unchanged(table, joints, names, variant) -> None:
    """The failed reload left the last known-good table exactly in place."""
    assert table.variant == variant
    assert table.joints is joints
    assert table.names is names
    assert len(table.joints) == 26
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 500


def test_a_reload_that_cannot_list_the_tables_keeps_the_previous_table(
    database, monkeypatch: pytest.MonkeyPatch
):
    """A WAL whose ``-shm`` the read-only mount cannot see fails on the first read.

    The driver may not turn that moment into a raw ``sqlite3.OperationalError``: the
    node only catches ``JointTableError``, so this raises the named error and keeps
    every joint the table had a moment ago.
    """
    table = load_joint_table(database.path)
    variant, joints, names = table.variant, table.joints, table.names

    failing_statement(monkeypatch, "FROM sqlite_master")

    with pytest.raises(JointTableError) as error:
        table.reload()

    assert "cannot be read" in str(error.value)
    assert str(database.path) in str(error.value)
    assert isinstance(error.value.__cause__, sqlite3.Error)
    _assert_unchanged(table, joints, names, variant)


def test_a_reload_that_cannot_read_the_stored_variant_keeps_the_previous_table(
    database, monkeypatch: pytest.MonkeyPatch
):
    table = load_joint_table(database.path)
    variant, joints, names = table.variant, table.joints, table.names

    failing_statement(monkeypatch, "FROM system_property")

    with pytest.raises(JointTableError) as error:
        table.reload()

    assert "cannot be read" in str(error.value)
    assert "unable to open database file" in str(error.value)
    assert isinstance(error.value.__cause__, sqlite3.OperationalError)
    _assert_unchanged(table, joints, names, variant)


def test_a_reload_that_cannot_read_the_joints_keeps_the_previous_table(
    database, monkeypatch: pytest.MonkeyPatch
):
    table = load_joint_table(database.path)
    variant, joints, names = table.variant, table.joints, table.names

    failing_statement(monkeypatch, "FROM joint_definition")

    with pytest.raises(JointTableError) as error:
        table.reload()

    assert "cannot be read" in str(error.value)
    assert isinstance(error.value.__cause__, sqlite3.OperationalError)
    _assert_unchanged(table, joints, names, variant)


def test_a_reload_over_a_half_written_database_keeps_the_previous_table(database):
    """A restart can leave a file SQLite refuses to read; that is named, not raised."""
    table = load_joint_table(database.path)
    variant, joints, names = table.variant, table.joints, table.names

    database.close()
    database.path.write_bytes(b"not a database, a restart caught mid-write" * 64)

    with pytest.raises(JointTableError) as error:
        table.reload()

    assert "cannot be read" in str(error.value)
    assert isinstance(error.value.__cause__, sqlite3.DatabaseError)
    _assert_unchanged(table, joints, names, variant)


def test_a_loader_over_a_half_written_database_names_the_error(database):
    database.close()
    database.path.write_bytes(b"not a database, a restart caught mid-write" * 64)

    with pytest.raises(JointTableError) as error:
        load_joint_table(database.path)

    assert str(database.path) in str(error.value)
    assert "cannot be read" in str(error.value)


def test_the_next_reload_after_a_failed_one_sees_the_recalibration(
    database, monkeypatch: pytest.MonkeyPatch
):
    """The timer retries: one failed tick does not need a restart to recover."""
    table = load_joint_table(database.path)
    failure = failing_statement(monkeypatch, "FROM system_property")

    with pytest.raises(JointTableError):
        table.reload()

    database.set_calibration("elbow_left", offset_rad=math.radians(3.0))
    failure.enabled = False

    assert table.reload() is table
    assert table.joint_to_motor_centideg("elbow_left", math.radians(5.0)) == 800

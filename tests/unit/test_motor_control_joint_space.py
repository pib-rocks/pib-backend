"""The motor_control node in joint space: 26 ``dof_*`` states and gated commands.

The node no longer relates a joint angle to a motor one-to-one. Every command is
resolved through the joint table, converted by its one transform, and refused with a
name when the table is missing or the value is out of range.
``joint_states`` carries the 26 ``dof_*`` names the robot model computes its 18 mimic
followers from - never a follower and never a motor name.

No ROS runtime and no hardware: the node is loaded the way the other motor-control
tests load it, with the ROS modules stubbed and the joint table built from a real
backend database in a temporary directory.
"""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace
from typing import Iterable
from unittest.mock import MagicMock, patch

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
MOTORS_PKG = REPO_ROOT / "ros_packages" / "motors"
PIB_MOTORS_ROOT = MOTORS_PKG / "pib_motors"
MOTOR_CONTROL_PATH = MOTORS_PKG / "motors" / "motor_control.py"

if str(PIB_MOTORS_ROOT) not in sys.path:
    sys.path.insert(0, str(PIB_MOTORS_ROOT))
# ``motor_control`` also imports the ``motors`` package next to it.
if str(MOTORS_PKG) not in sys.path:
    sys.path.insert(0, str(MOTORS_PKG))

from test_joint_table import Database, failing_statement  # noqa: E402

from pib_motors.joint_table import (  # noqa: E402
    JointTableError,
    load_joint_table,
)
from pib_motors.units import centideg_to_rad, rad_to_centideg  # noqa: E402


class StubJointTable:
    """A joint table over the given motor names, one-to-one.

    The node's other plumbing tests care about stream priority, per-motor results,
    scheduling and the polling cadence, not about the calibrated transform. They name
    their own motors, so they get a table with those names and a one-to-one transform.
    The real table, its refusals and its `dof_` names are covered by
    ``test_joint_table.py`` and by this file.
    """

    def __init__(
        self,
        motor_names: Iterable[str],
        *,
        urdf_prefix: str = "dof_",
    ) -> None:
        self.variant = "stub-variant"
        self.db_path = "stub.db"
        self.joints: dict[str, SimpleNamespace] = {}
        self.names: dict[str, str] = {}
        for name in motor_names:
            urdf_joint = f"{urdf_prefix}{name}"
            self.joints[name] = SimpleNamespace(
                key=name,
                motor_name=name,
                urdf_joint=urdf_joint,
            )
            self.names[name] = name
            self.names[urdf_joint] = name

    def reload(self) -> StubJointTable:
        return self

    def joint(self, name: str) -> SimpleNamespace:
        key = self.names.get(str(name))
        if key is None:
            raise JointTableError(f"unknown joint {name!r}: the stub table has no row")
        return self.joints[key]

    def stable_keys(self) -> tuple[str, ...]:
        return tuple(self.joints)

    def published_joint_names(self) -> tuple[str, ...]:
        return tuple(joint.urdf_joint for joint in self.joints.values())

    def joint_to_motor_centideg(self, name: str, joint_rad: float) -> int:
        joint = self.joint(name)
        value = float(joint_rad)
        if not math.isfinite(value):
            raise JointTableError(
                f"joint {joint.key!r} got {joint_rad!r}; a joint position must be finite"
            )
        return rad_to_centideg(value)

    def motor_to_joint_rad(self, name: str, motor_centideg: int | float) -> float:
        self.joint(name)
        return centideg_to_rad(float(motor_centideg))


def _module(name: str, **attributes: object) -> types.ModuleType:
    module = types.ModuleType(name)
    for attribute, value in attributes.items():
        setattr(module, attribute, value)
    return module


class FakeMotorResult:
    def __init__(self) -> None:
        self.motor_name = ""
        self.successful = False
        self.error_code = ""
        self.detail = ""


class FakeHeader:
    def __init__(self) -> None:
        self.stamp = SimpleNamespace(sec=0, nanosec=0)


class FakeJointTrajectoryPoint:
    def __init__(self) -> None:
        self.positions: list[float] = []
        self.time_from_start = None
        self.velocities: list[float] = []
        self.accelerations: list[float] = []
        self.effort: list[float] = []


class FakeJointTrajectory:
    def __init__(self) -> None:
        self.joint_names: list[str] = []
        self.points: list[FakeJointTrajectoryPoint] = []


class FakeMotor:
    """A motor that records every write instead of touching an actuator."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.rotation_range_min = -9000
        self.rotation_range_max = 9000
        self.writes: list[int] = []
        self._position = 0

    def set_position(self, position: int, **_kwargs: object) -> bool:
        self.writes.append(int(position))
        self._position = int(position)
        return True

    def get_position(self) -> int:
        return self._position

    def get_current_position(self) -> int:
        return self._position

    def check_if_motor_is_connected(self) -> bool:
        return True

    def has_reached_position(self) -> bool:
        return True

    def get_settings(self) -> dict[str, object]:
        return {
            "name": self.name,
            "velocity": 4000,
            "acceleration": 3000,
            "deceleration": 3000,
            "turnedOn": True,
        }

    def apply_settings(self, _settings: dict[str, object]) -> bool:
        return True


def _ros_stubs() -> dict[str, types.ModuleType]:
    import pib_motors.joint_state_sweep as real_joint_sweep
    import pib_motors.joint_table as real_joint_table
    import pib_motors.perf_trace as real_perf_trace
    import pib_motors.units as real_units

    sensor_msgs = _module("sensor_msgs")
    sensor_msgs_msg = _module("sensor_msgs.msg", JointState=MagicMock())
    sensor_msgs.msg = sensor_msgs_msg

    return {
        "pib_motors.joint_state_sweep": real_joint_sweep,
        "pib_motors.joint_table": real_joint_table,
        "pib_motors.perf_trace": real_perf_trace,
        "pib_motors.units": real_units,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "std_msgs.msg": _module("std_msgs.msg", Header=FakeHeader),
    }


def _load_motor_control(lookup: dict, motors_list: list):
    """Load the node module against stubbed ROS with the given motor table."""
    import pib_motors.joint_trajectory_command as joint_trajectory_command
    import pib_motors.trajectory_executor as trajectory_executor

    trajectory_msgs = _module("trajectory_msgs")
    trajectory_msgs_msg = _module(
        "trajectory_msgs.msg",
        JointTrajectory=FakeJointTrajectory,
        JointTrajectoryPoint=FakeJointTrajectoryPoint,
    )
    trajectory_msgs.msg = trajectory_msgs_msg

    datatypes_srv = _module(
        "datatypes.srv",
        ApplyJointTrajectory=MagicMock(),
        ApplyMotorSettings=MagicMock(),
        GetJointPosition=MagicMock(),
        GetAllJointPositions=MagicMock(),
    )
    datatypes_msg = _module(
        "datatypes.msg",
        MotorSettings=MagicMock(),
        SolidStateRelayState=MagicMock(),
        MotorResult=FakeMotorResult,
    )

    pib_motors = _module("pib_motors")
    pib_motors_motor = _module(
        "pib_motors.motor", name_to_motors=lookup, motors=motors_list, Motor=FakeMotor
    )
    pib_motors.motor = pib_motors_motor

    pib_motors_trajectory = _module(
        "pib_motors.trajectory_executor",
        TrajectoryExecutor=trajectory_executor.TrajectoryExecutor,
        is_software_trajectory=trajectory_executor.is_software_trajectory,
        validate_software_trajectory_schedule=(
            trajectory_executor.validate_software_trajectory_schedule
        ),
    )
    pib_motors_joint_cmd = _module(
        "pib_motors.joint_trajectory_command",
        **{
            name: getattr(joint_trajectory_command, name)
            for name in (
                "MotorOutcome",
                "is_legacy_zip_shape",
                "iter_single_point_centideg_targets",
                "legacy_zip_outcomes",
                "outcomes_to_success",
                "validate_radians_trajectory",
            )
        },
    )

    rclpy = _module("rclpy", init=MagicMock(), spin=MagicMock(), shutdown=MagicMock())

    class FakeNode:
        def __init__(self, name: str = "") -> None:
            self.name = name

    rclpy_node = _module("rclpy.node", Node=FakeNode)
    rclpy.node = rclpy_node

    dependencies = {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "datatypes.msg": datatypes_msg,
        "datatypes.srv": datatypes_srv,
        "pib_api_client": _module("pib_api_client", motor_client=MagicMock()),
        "pib_motors": pib_motors,
        "pib_motors.bricklet": _module(
            "pib_motors.bricklet",
            ipcon=MagicMock(),
            connected_enumerate=MagicMock(),
            solid_state_relay_bricklet=None,
        ),
        "pib_motors.motor": pib_motors_motor,
        "pib_motors.startup_pose_executor": _module(
            "pib_motors.startup_pose_executor", StartupPoseExecutor=MagicMock()
        ),
        "pib_motors.trajectory_executor": pib_motors_trajectory,
        "pib_motors.joint_trajectory_command": pib_motors_joint_cmd,
        "trajectory_msgs": trajectory_msgs,
        "trajectory_msgs.msg": trajectory_msgs_msg,
        **_ros_stubs(),
    }

    spec = importlib.util.spec_from_file_location(
        "motor_control_joint_space_under_test", MOTOR_CONTROL_PATH
    )
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, dependencies):
        spec.loader.exec_module(module)
    return module


@pytest.fixture()
def database(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Database:
    """A seeded backend database; the joint table is read from it, nothing else."""
    monkeypatch.delenv("PIB_JOINT_DB_PATH", raising=False)
    monkeypatch.delenv("PIB_HARDWARE_VARIANT", raising=False)
    seeded = Database(tmp_path / "pibdata.db")
    yield seeded
    seeded.close()


@pytest.fixture()
def table(database: Database):
    return load_joint_table(database.path)


def _node(module, lookup: dict, *, joint_table=None):
    """A node with the collaborators a command or a publish path touches."""
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.joint_state_publisher = MagicMock()
    node.trajectory_executor = module.TrajectoryExecutor(None, lookup)
    node.joint_table = joint_table
    node._bricklet_positions_cache = {}
    node._bricklet_last_poll_monotonic = 0.0
    node._bricklet_motion_until_monotonic = 0.0
    node.get_clock = MagicMock(
        return_value=SimpleNamespace(
            now=lambda: SimpleNamespace(
                to_msg=lambda: SimpleNamespace(sec=1, nanosec=0)
            )
        )
    )
    node._motor_power_is_off = lambda: False
    return node


def _trajectory(names: list[str], radians: list[float]) -> FakeJointTrajectory:
    jt = FakeJointTrajectory()
    jt.joint_names = list(names)
    point = FakeJointTrajectoryPoint()
    point.positions = [float(value) for value in radians]
    jt.points.append(point)
    return jt


def _apply(module, node, jt):
    request = SimpleNamespace(joint_trajectory=jt)
    response = SimpleNamespace(successful=False, results=[])
    module.MotorControl.apply_joint_trajectory(node, request, response)
    return response


def _motor_lookup(*names: str) -> tuple[dict, list[FakeMotor]]:
    motors = [FakeMotor(name) for name in names]
    return {motor.name: [motor] for motor in motors}, motors


# --- commands through the one transform -----------------------------------


def test_plus_five_degrees_reaches_the_motor_as_five_hundred_centidegrees(
    table,
) -> None:
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    response = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))

    assert response.successful is True
    assert motors[0].writes == [500]
    assert response.results[0].motor_name == "elbow_left"
    assert response.results[0].error_code == ""


def test_a_negative_direction_turns_the_command_around(database: Database) -> None:
    database.set_calibration("elbow_left", direction=-1)
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    response = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))

    assert response.successful is True
    assert motors[0].writes == [-500]


def test_a_ratio_scales_the_command(database: Database) -> None:
    database.set_definition("elbow_left", ratio=2.0)
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    response = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))

    assert response.successful is True
    assert motors[0].writes == [1000]


def test_indexed_wrist_reference_through_both_drivers(database: Database):
    import json

    from tools.wrist_preview import cad_points

    names = ["wrist_left", "wrist_right"]
    for side, key in zip(("left", "right"), names):
        database.set_calibration(key, curve=json.dumps(cad_points(side)))
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup(*names)
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)
    wire = ["dof_" + key for key in names]
    target = math.radians(-20.75935)
    assert _apply(module, node, _trajectory(wire, [target, target])).successful
    assert [m.writes for m in motors] == [[4500], [-4500]]
    state = SimpleNamespace(name=[], position=[])
    measurements = {m.name: m.writes[-1] for m in motors}
    assert module.joint_state_from_measurements(state, measurements, table) == 2
    assert state.name == wire
    assert state.position == pytest.approx([target, target], abs=math.radians(0.001))

    # The unscaled linkage cannot reach +30° within the 90° motor envelope.
    invalid = _trajectory(wire, [0.0, math.radians(30)])
    assert not _apply(module, node, invalid).successful
    assert [m.writes for m in motors] == [[4500], [-4500]]


def test_wrist_commands_and_measured_joint_states_round_trip(database: Database):
    import json

    from tools.wrist_preview import TRAVEL, wrist_points

    names = ["wrist_left", "wrist_right"]
    for key in names:
        database.set_calibration(
            key, curve=json.dumps(wrist_points((-TRAVEL, 0.0, TRAVEL)))
        )
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup(*names)
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)
    wire = ["dof_" + key for key in names]
    for angle in (0, 15, 29.99, 30, -30, -15.5, 0):
        target = math.radians(angle)
        command = _trajectory(wire, [target, -target])
        assert _apply(module, node, command).successful
        measurements = {m.name: m.writes[-1] for m in motors}
        state = SimpleNamespace(name=[], position=[])
        assert module.joint_state_from_measurements(state, measurements, table) == 2
        assert state.name == wire
        assert state.position == pytest.approx(
            [target, -target], abs=math.radians(0.003)
        )

    assert motors[0].writes[1] == 3095
    assert motors[1].writes[1] == -3149
    assert motors[0].writes[3:5] == [9000, -9000]
    invalid = _trajectory(wire, [0.0, math.radians(30.01)])
    assert not _apply(module, node, invalid).successful
    assert all(len(motor.writes) == 7 for motor in motors)


def test_a_dof_name_and_the_stable_key_reach_the_same_motor(table) -> None:
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    by_key = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))
    by_dof = _apply(module, node, _trajectory(["dof_elbow_left"], [math.radians(5.0)]))

    assert by_key.successful is True
    assert by_dof.successful is True
    assert motors[0].writes == [500, 500]


def test_an_unknown_joint_is_named_and_writes_nothing(table) -> None:
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    response = _apply(
        module, node, _trajectory(["elbow_left_typo"], [math.radians(5.0)])
    )

    assert response.successful is False
    assert motors[0].writes == []
    assert response.results[0].error_code == "unknown_joint"
    assert "elbow_left_typo" in response.results[0].detail


def test_a_value_outside_the_operational_limits_writes_nothing(table) -> None:
    lookup, motors = _motor_lookup("wrist_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    response = _apply(module, node, _trajectory(["wrist_left"], [0.9]))

    assert response.successful is False
    assert motors[0].writes == []
    assert response.results[0].error_code == "out_of_range"
    assert "wrist_left" in response.results[0].detail


def test_a_missing_table_rejects_the_command_and_writes_nothing(tmp_path: Path) -> None:
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=None)

    missing = tmp_path / "not-installed.db"
    with patch.object(module, "load_joint_table", side_effect=_refuse(missing)):
        response = _apply(
            module, node, _trajectory(["elbow_left"], [math.radians(5.0)])
        )

    assert response.successful is False
    assert motors[0].writes == []
    assert response.results[0].error_code == "no_joint_table"
    assert "no joint table" in response.results[0].detail


def _refuse(path: Path):
    from pib_motors.joint_table import JointTableError

    def refuse(*_args, **_kwargs):
        raise JointTableError(f"joint table database {path} cannot be read")

    return refuse


def test_a_reload_makes_a_recalibration_visible_without_a_restart(
    database: Database,
) -> None:
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))
    database.set_calibration("elbow_left", offset_rad=math.radians(3.0))
    _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))

    assert motors[0].writes == [500, 800]


def test_a_reload_that_cannot_read_the_database_keeps_the_previous_table(
    database: Database, monkeypatch
) -> None:
    """A backend restart makes the WAL briefly unreadable; the robot keeps working.

    ``_reload_joint_table`` only catches ``JointTableError``, so this is also the
    test that the driver's reads never leak a raw ``sqlite3`` exception.
    """
    table = load_joint_table(database.path)
    variant, joints, names = table.variant, table.joints, table.names
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    failing_statement(monkeypatch, "FROM system_property")

    assert node._reload_joint_table() is table
    assert node.joint_table is table
    assert table.variant == variant
    assert table.joints is joints
    assert table.names is names

    # The commands still go through the table that was good a moment ago.
    response = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))
    assert response.successful is True
    assert motors[0].writes == [500]


def test_a_reload_after_the_database_returns_picks_up_the_recalibration(
    database: Database, monkeypatch
) -> None:
    """The next timer tick reads the tables again, with no restart."""
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=table)

    failure = failing_statement(monkeypatch, "FROM system_property")
    assert node._reload_joint_table() is table

    database.set_calibration("elbow_left", offset_rad=math.radians(3.0))
    failure.enabled = False

    assert node._reload_joint_table() is table
    _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))
    assert motors[0].writes == [800]


def test_an_unreadable_database_with_no_table_yet_is_none_not_an_exception(
    database: Database, monkeypatch
) -> None:
    """An install that lands later is picked up; until then there is no table."""
    monkeypatch.setenv("PIB_JOINT_DB_PATH", str(database.path))
    lookup, motors = _motor_lookup("elbow_left")
    module = _load_motor_control(lookup, motors)
    node = _node(module, lookup, joint_table=None)

    failing_statement(monkeypatch, "FROM sqlite_master")

    assert node._reload_joint_table() is None
    assert node.joint_table is None

    response = _apply(module, node, _trajectory(["elbow_left"], [math.radians(5.0)]))
    assert response.successful is False
    assert motors[0].writes == []
    assert response.results[0].error_code == "no_joint_table"


# --- joint states ---------------------------------------------------------


def test_joint_states_carry_the_26_dof_names_in_radians(table, monkeypatch) -> None:
    from pib_motors import joint_state_sweep

    lookup, motors = _motor_lookup(*table.stable_keys())
    measured = {key: 500 for key in table.stable_keys()}
    sweep = joint_state_sweep.JointStateSweepResult(measured, 1.0, 1, 1)
    module = _load_motor_control(lookup, motors)
    monkeypatch.setattr(module, "sweep_feetech_joint_positions", lambda _m: sweep)
    monkeypatch.setattr(
        module,
        "JointState",
        lambda: SimpleNamespace(
            header=FakeHeader(), name=[], position=[], velocity=[], effort=[]
        ),
    )
    node = _node(module, lookup, joint_table=table)

    module.MotorControl._publish_joint_states.__get__(node, module.MotorControl)()

    published = node.joint_state_publisher.publish.call_args[0][0]
    assert len(published.name) == 26
    assert list(published.name) == list(table.published_joint_names())
    assert all(name.startswith("dof_") for name in published.name)
    for name, radians in zip(published.name, published.position):
        assert isinstance(radians, float)
        assert math.isclose(radians, math.radians(5.0), abs_tol=1e-9)
        assert not name.endswith("_follower")


def test_joint_states_never_carry_a_follower_or_a_motor_name(
    table, monkeypatch
) -> None:
    from pib_motors import joint_state_sweep

    lookup, motors = _motor_lookup(*table.stable_keys())
    measured = {key: 0 for key in table.stable_keys()}
    measured["index_left_stretch"] = 300
    sweep = joint_state_sweep.JointStateSweepResult(measured, 1.0, 1, 1)
    module = _load_motor_control(lookup, motors)
    monkeypatch.setattr(module, "sweep_feetech_joint_positions", lambda _m: sweep)
    monkeypatch.setattr(
        module,
        "JointState",
        lambda: SimpleNamespace(
            header=FakeHeader(), name=[], position=[], velocity=[], effort=[]
        ),
    )
    node = _node(module, lookup, joint_table=table)

    module.MotorControl._publish_joint_states.__get__(node, module.MotorControl)()

    published = node.joint_state_publisher.publish.call_args[0][0]
    assert "elbow_left" not in published.name
    assert "index_left_stretch" not in published.name
    assert "dof_index_left_follower" not in published.name
    assert "dof_index_left_stretch" in published.name


def test_a_measured_motor_outside_a_curve_is_skipped_not_invented(
    database: Database, monkeypatch
) -> None:
    import json

    from pib_motors import joint_state_sweep

    database.set_calibration("wrist_left", curve=json.dumps([[0.0, 0.0], [0.1, 0.1]]))
    table = load_joint_table(database.path)
    lookup, motors = _motor_lookup("wrist_left")
    sweep = joint_state_sweep.JointStateSweepResult({"wrist_left": 5000}, 1.0, 1, 1)
    module = _load_motor_control(lookup, motors)
    monkeypatch.setattr(module, "sweep_feetech_joint_positions", lambda _m: sweep)
    monkeypatch.setattr(
        module,
        "JointState",
        lambda: SimpleNamespace(
            header=FakeHeader(), name=[], position=[], velocity=[], effort=[]
        ),
    )
    node = _node(module, lookup, joint_table=table)

    module.MotorControl._publish_joint_states.__get__(node, module.MotorControl)()

    node.joint_state_publisher.publish.assert_not_called()


def test_without_a_table_no_joint_state_is_published(
    tmp_path: Path, monkeypatch
) -> None:
    from pib_motors import joint_state_sweep

    lookup, motors = _motor_lookup("elbow_left")
    sweep = joint_state_sweep.JointStateSweepResult({"elbow_left": 500}, 1.0, 1, 1)
    module = _load_motor_control(lookup, motors)
    monkeypatch.setattr(module, "sweep_feetech_joint_positions", lambda _m: sweep)
    monkeypatch.setattr(
        module,
        "JointState",
        lambda: SimpleNamespace(
            header=FakeHeader(), name=[], position=[], velocity=[], effort=[]
        ),
    )
    node = _node(module, lookup, joint_table=None)

    module.MotorControl._publish_joint_states.__get__(node, module.MotorControl)()

    node.joint_state_publisher.publish.assert_not_called()


# --- the startup pose -----------------------------------------------------

STARTUP_POSE_PATH = (
    MOTORS_PKG / "pib_motors" / "pib_motors" / "startup_pose_executor.py"
)


class FakeStartupMotor:
    """A motor that records position commands as the joint angles it received."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.connected = True
        self.joint_commands: list[float] = []
        self.settings: dict[str, object] = {"turnedOn": False}

    def check_if_motor_is_connected(self) -> bool:
        return self.connected

    def get_settings(self) -> dict[str, object]:
        return dict(self.settings)

    def apply_settings(self, settings: dict[str, object]) -> bool:
        self.settings = dict(settings)
        return True

    def has_reached_position(self) -> bool:
        return True


def _load_startup_pose_executor():
    """Load the pose executor with the node, the API client and ROS stubbed out."""

    class FakeNode:
        def __init__(self) -> None:
            self.requests: list[object] = []
            self.logged: list[str] = []

        def get_logger(self):
            logged = self.logged
            return SimpleNamespace(
                info=lambda message, *_a, **_k: logged.append(message),
                warn=lambda message, *_a, **_k: logged.append(message),
                error=lambda message, *_a, **_k: logged.append(message),
                debug=lambda message, *_a, **_k: logged.append(message),
            )

        def apply_joint_trajectory(self, request, _response):
            self.requests.append(request)
            return _response

    class FakeRequest:
        def __init__(self) -> None:
            self.joint_trajectory = None

    def fake_response():
        return SimpleNamespace(successful=False, results=[])

    pose_client = MagicMock()
    motor_client = MagicMock()
    motor_client.get_motor_settings.return_value = (False, None)
    dependencies = {
        "rclpy": _module("rclpy", init=MagicMock()),
        "rclpy.node": _module("rclpy.node", Node=FakeNode),
        "datatypes.srv": _module(
            "datatypes.srv",
            ApplyJointTrajectory=SimpleNamespace(
                Request=FakeRequest, Response=fake_response
            ),
        ),
        "pib_api_client": _module(
            "pib_api_client", motor_client=motor_client, pose_client=pose_client
        ),
        "trajectory_msgs": _module("trajectory_msgs"),
        "trajectory_msgs.msg": _module(
            "trajectory_msgs.msg",
            JointTrajectory=FakeJointTrajectory,
            JointTrajectoryPoint=FakeJointTrajectoryPoint,
        ),
        "pib_motors.motor": _module("pib_motors.motor", Motor=FakeStartupMotor),
    }

    spec = importlib.util.spec_from_file_location(
        "startup_pose_executor_under_test", STARTUP_POSE_PATH
    )
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, dependencies):
        spec.loader.exec_module(module)

    executor = module.StartupPoseExecutor(FakeNode(), motors=[], joint_table=None)
    return executor, pose_client


def _stored_pose(pose_client, positions: list[dict]) -> None:
    """Program the pose client with the stored startup pose (motor centidegrees)."""
    pose_client.get_pose_by_name.return_value = (True, {"poseId": 1})
    pose_client.get_motor_positions_of_pose.return_value = (
        True,
        {"motorPositions": positions},
    )


def test_the_startup_pose_sends_a_joint_angle_not_a_motor_centidegree(table) -> None:
    executor, pose_client = _load_startup_pose_executor()
    executor.joint_table = table
    executor.motors = [FakeStartupMotor("elbow_left")]
    executor.DELAY_BETWEEN_MOTORS = 0.0
    _stored_pose(pose_client, [{"motorName": "elbow_left", "position": 500}])

    executor.execute()

    assert len(executor.node.requests) == 1
    point = executor.node.requests[0].joint_trajectory.points[0]
    # 500 motor centidegrees are 5 degrees of the joint, sent as radians.
    assert point.positions[0] == pytest.approx(math.radians(5.0), abs=1e-9)


def test_the_startup_pose_skips_every_motor_without_a_joint_table() -> None:
    executor, pose_client = _load_startup_pose_executor()
    executor.motors = [FakeStartupMotor("elbow_left")]
    executor.DELAY_BETWEEN_MOTORS = 0.0
    _stored_pose(pose_client, [{"motorName": "elbow_left", "position": 500}])

    completed = executor.execute()

    assert completed is True
    assert executor.node.requests == []
    assert any("no joint table" in message for message in executor.node.logged)

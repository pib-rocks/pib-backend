"""ROS joint trajectory unit contract tests (PR-2048)."""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from pathlib import Path
from queue import SimpleQueue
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

# The node's command path needs a joint table; this file's motors are its own names.
from test_motor_control_joint_space import StubJointTable  # noqa: E402


def _module(name: str, **attributes: object) -> types.ModuleType:
    module = types.ModuleType(name)
    for attribute, value in attributes.items():
        setattr(module, attribute, value)
    return module


def _motor_control_ros_import_stubs() -> dict[str, types.ModuleType]:
    import pib_motors.joint_state_sweep as real_joint_sweep
    import pib_motors.perf_trace as real_perf_trace

    sensor_msgs = _module("sensor_msgs")
    sensor_msgs_msg = _module("sensor_msgs.msg", JointState=MagicMock())
    sensor_msgs.msg = sensor_msgs_msg
    std_msgs_msg = _module("std_msgs.msg", Header=MagicMock())
    return {
        "pib_motors.perf_trace": real_perf_trace,
        "pib_motors.joint_state_sweep": real_joint_sweep,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "std_msgs.msg": std_msgs_msg,
    }


class FakeMotor:
    def __init__(
        self,
        name: str,
        *,
        rotation_range_min: int = -9000,
        rotation_range_max: int = 9000,
    ) -> None:
        self.name = name
        self.rotation_range_min = rotation_range_min
        self.rotation_range_max = rotation_range_max
        self._position = 0
        self.writes: list[int] = []

    def set_position(self, position: int) -> bool:
        self.writes.append(int(position))
        self._position = int(position)
        return True

    def get_position(self) -> int:
        return self._position

    def get_settings(self) -> dict[str, object]:
        return {
            "name": self.name,
            "velocity": 4000,
            "acceleration": 3000,
            "deceleration": 3000,
        }

    def apply_settings(self, settings: dict[str, object]) -> bool:
        return True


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


def _load_motor_control_helpers():
    elbow = FakeMotor("elbow_left")
    lookup = {"elbow_left": [elbow]}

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

    class FakeMotorResult:
        def __init__(self) -> None:
            self.motor_name = ""
            self.successful = False
            self.error_code = ""
            self.detail = ""

    datatypes_msg = _module(
        "datatypes.msg",
        MotorSettings=MagicMock(),
        SolidStateRelayState=MagicMock(),
        MotorResult=FakeMotorResult,
    )

    pib_motors = _module("pib_motors")
    pib_motors_motor = _module(
        "pib_motors.motor", name_to_motors=lookup, motors=[elbow], Motor=FakeMotor
    )
    pib_motors.motor = pib_motors_motor
    pib_motors_startup = _module(
        "pib_motors.startup_pose_executor", StartupPoseExecutor=MagicMock()
    )
    import pib_motors.joint_trajectory_command as joint_trajectory_command
    import pib_motors.trajectory_executor as trajectory_executor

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

    import pib_motors.units as real_units

    dependencies = {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "pib_motors.units": real_units,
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
        "pib_motors.startup_pose_executor": pib_motors_startup,
        "pib_motors.trajectory_executor": pib_motors_trajectory,
        "pib_motors.joint_trajectory_command": pib_motors_joint_cmd,
        "trajectory_msgs": trajectory_msgs,
        "trajectory_msgs.msg": trajectory_msgs_msg,
        **_motor_control_ros_import_stubs(),
    }

    spec = importlib.util.spec_from_file_location(
        "motor_control_ros_units_under_test", MOTOR_CONTROL_PATH
    )
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, dependencies):
        spec.loader.exec_module(module)
    return module, lookup, elbow


@pytest.fixture
def motor_control_module():
    return _load_motor_control_helpers()


def test_as_joint_trajectory_publishes_radians(motor_control_module) -> None:
    module, _, _ = motor_control_module
    message = module.as_joint_trajectory("elbow_left", 9000)
    assert message.points[0].positions[0] == pytest.approx(math.pi / 2.0)


def test_service_conversion_produces_centidegrees_for_executor(
    motor_control_module,
) -> None:
    module, lookup, _ = motor_control_module
    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow_left"]
    point = FakeJointTrajectoryPoint()
    point.positions.append(math.pi / 2.0)
    jt.points.append(point)

    converted = module.joint_trajectory_radians_to_centidegrees(jt, lookup)
    assert converted.points[0].positions[0] == pytest.approx(9000.0)


def test_out_of_range_radian_request_is_clamped(motor_control_module) -> None:
    """A servo slightly beyond its range is clamped to the boundary, not rejected.

    Live feedback can land a few centidegrees past the configured range (measured on .168:
    shoulder_vertical_left -9018). Rejecting the whole trajectory for that made the robot
    un-drivable, so the conversion clamps instead.
    """
    module, lookup, _ = motor_control_module
    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow_left"]
    point = FakeJointTrajectoryPoint()
    point.positions.append(2.0)
    jt.points.append(point)

    converted = module.joint_trajectory_radians_to_centidegrees(jt, lookup)
    # 2.0 rad ~= 11459 centideg, clamped to the elbow's +9000 range.
    assert converted.points[0].positions[0] == pytest.approx(9000.0)


def test_non_finite_radian_request_is_rejected(motor_control_module) -> None:
    module, lookup, _ = motor_control_module
    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow_left"]
    point = FakeJointTrajectoryPoint()
    point.positions.append(float("inf"))
    jt.points.append(point)

    with pytest.raises(ValueError, match="finite"):
        module.joint_trajectory_radians_to_centidegrees(jt, lookup)


def test_apply_joint_trajectory_passes_centidegrees_to_motor(
    motor_control_module,
) -> None:
    module, _lookup, elbow = motor_control_module
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = MagicMock()
    node.joint_table = StubJointTable(["elbow_left"])

    request = MagicMock()
    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow_left"]
    point = FakeJointTrajectoryPoint()
    point.positions.append(math.pi / 4.0)
    jt.points.append(point)
    request.joint_trajectory = jt

    response = MagicMock()
    response.successful = True
    response.results = []
    result = module.MotorControl.apply_joint_trajectory(node, request, response)

    assert result.successful is True
    assert elbow.get_position() == 4500
    assert len(result.results) == 1
    assert result.results[0].motor_name == "elbow_left"
    assert result.results[0].successful is True
    assert result.results[0].error_code == ""
    published = node.joint_trajectory_publisher.publish.call_args[0][0]
    assert published.points[0].positions[0] == pytest.approx(math.pi / 4.0)


def _six_motor_lookup():
    motors = [FakeMotor(f"joint_{index}") for index in range(6)]
    return {motor.name: [motor] for motor in motors}, motors


def _load_motor_control_multi(lookup, motors_list):
    trajectory_msgs = _module("trajectory_msgs")
    trajectory_msgs_msg = _module(
        "trajectory_msgs.msg",
        JointTrajectory=FakeJointTrajectory,
        JointTrajectoryPoint=FakeJointTrajectoryPoint,
    )
    trajectory_msgs.msg = trajectory_msgs_msg

    class FakeMotorResult:
        def __init__(self) -> None:
            self.motor_name = ""
            self.successful = False
            self.error_code = ""
            self.detail = ""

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
        "pib_motors.motor",
        name_to_motors=lookup,
        motors=motors_list,
        Motor=FakeMotor,
    )
    pib_motors.motor = pib_motors_motor
    import pib_motors.joint_trajectory_command as joint_trajectory_command
    import pib_motors.trajectory_executor as trajectory_executor

    pib_motors_startup = _module(
        "pib_motors.startup_pose_executor", StartupPoseExecutor=MagicMock()
    )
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

    import pib_motors.units as real_units

    dependencies = {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "pib_motors.units": real_units,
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
        "pib_motors.startup_pose_executor": pib_motors_startup,
        "pib_motors.trajectory_executor": pib_motors_trajectory,
        "pib_motors.joint_trajectory_command": pib_motors_joint_cmd,
        "trajectory_msgs": trajectory_msgs,
        "trajectory_msgs.msg": trajectory_msgs_msg,
        **_motor_control_ros_import_stubs(),
    }

    spec = importlib.util.spec_from_file_location(
        "motor_control_ros_units_under_test_multi", MOTOR_CONTROL_PATH
    )
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, dependencies):
        spec.loader.exec_module(module)
    return module, lookup, motors_list


def test_single_point_six_joints_commands_all_motors() -> None:
    lookup, motors = _six_motor_lookup()
    module, _, motor_list = _load_motor_control_multi(lookup, motors)
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = module.TrajectoryExecutor(None, lookup)
    node.joint_table = StubJointTable([motor.name for motor in motor_list])

    jt = FakeJointTrajectory()
    jt.joint_names = [motor.name for motor in motor_list]
    point = FakeJointTrajectoryPoint()
    for centideg in (100, 200, 300, 400, 500, 600):
        point.positions.append(module.centideg_to_rad(centideg))
    jt.points.append(point)

    request = MagicMock()
    request.joint_trajectory = jt
    response = MagicMock()
    response.successful = True
    response.results = []

    result = module.MotorControl.apply_joint_trajectory(node, request, response)
    assert result.successful is True
    assert [motor.writes for motor in motor_list] == [
        [100],
        [200],
        [300],
        [400],
        [500],
        [600],
    ]
    assert len(result.results) == 6
    assert all(item.successful for item in result.results)


def test_invalid_joint_in_command_writes_no_motors() -> None:
    lookup, motors = _six_motor_lookup()
    module, _, motor_list = _load_motor_control_multi(lookup, motors)
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = module.TrajectoryExecutor(None, lookup)
    node.joint_table = StubJointTable([motor.name for motor in motor_list])

    jt = FakeJointTrajectory()
    jt.joint_names = [motor.name for motor in motor_list]
    point = FakeJointTrajectoryPoint()
    for centideg in (100, 200, 300, 400, 500, 600):
        point.positions.append(module.centideg_to_rad(centideg))
    point.positions[3] = float("inf")
    jt.points.append(point)

    request = MagicMock()
    request.joint_trajectory = jt
    response = MagicMock()
    response.successful = True
    response.results = []

    result = module.MotorControl.apply_joint_trajectory(node, request, response)
    assert result.successful is False
    assert all(len(motor.writes) == 0 for motor in motor_list)
    assert result.results[3].error_code == "not_finite"


def test_legacy_zip_shape_rejected_with_no_writes() -> None:
    motor_a = FakeMotor("a")
    motor_b = FakeMotor("b")
    lookup = {"a": [motor_a], "b": [motor_b]}
    module, _, motors = _load_motor_control_multi(lookup, [motor_a, motor_b])
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = MagicMock()

    jt = FakeJointTrajectory()
    jt.joint_names = ["a", "b"]
    for value in (10.0, 20.0):
        point = FakeJointTrajectoryPoint()
        point.positions.append(value)
        jt.points.append(point)

    request = MagicMock()
    request.joint_trajectory = jt
    response = MagicMock()
    response.successful = True
    response.results = []

    result = module.MotorControl.apply_joint_trajectory(node, request, response)
    assert result.successful is False
    assert all(motor.writes == [] for motor in motors)
    assert {item.error_code for item in result.results} == {"legacy_shape_rejected"}


class _FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def time(self) -> float:
        return self.now

    def sleep(self, dt: float) -> None:
        self.now += dt


def test_multi_point_trajectory_uses_software_executor() -> None:
    lookup = {"elbow": [FakeMotor("elbow")]}
    module, _, _ = _load_motor_control_multi(lookup, [lookup["elbow"][0]])
    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    clock = _FakeClock()
    executor = module.TrajectoryExecutor(
        None,
        lookup,
        rate_hz=10.0,
        sleep_fn=clock.sleep,
        clock_fn=clock.time,
    )
    node.trajectory_executor = executor
    node._trajectory_completion_queue = SimpleQueue()
    node.joint_table = StubJointTable(["elbow"])

    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow"]
    for position, time_sec in ((0.0, 0.0), (100.0, 1.0)):
        point = FakeJointTrajectoryPoint()
        point.positions.append(module.centideg_to_rad(int(position)))
        point.time_from_start = time_sec
        jt.points.append(point)

    request = MagicMock()
    request.joint_trajectory = jt
    response = MagicMock()
    response.successful = True
    response.results = []

    result = module.MotorControl.apply_joint_trajectory(node, request, response)
    assert executor.join(timeout=1.0) is True
    assert result.successful is True
    assert lookup["elbow"][0].writes[-1] == 100


def test_partial_write_failure_reports_per_motor_results() -> None:
    class FailingMotor(FakeMotor):
        def set_position(self, position: int) -> bool:
            return False

    failing = FailingMotor("elbow_left")
    lookup = {"elbow_left": [failing]}
    module, _, _ = _load_motor_control_multi(lookup, [failing])

    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = MagicMock()
    node.joint_table = StubJointTable(["elbow_left"])

    jt = FakeJointTrajectory()
    jt.joint_names = ["elbow_left"]
    point = FakeJointTrajectoryPoint()
    point.positions.append(math.pi / 4.0)
    jt.points.append(point)

    request = MagicMock()
    request.joint_trajectory = jt
    response = MagicMock()
    response.successful = True
    response.results = []

    result = module.MotorControl.apply_joint_trajectory(node, request, response)
    assert result.successful is False
    assert len(result.results) == 1
    assert result.results[0].error_code == "write_failed"


class StreamPrioritySpyMotor(FakeMotor):
    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.bus_priorities: list[object | None] = []

    def set_position(self, position: int, **kwargs: object) -> bool:
        self.bus_priorities.append(kwargs.get("bus_priority"))
        return super().set_position(position)


def test_multi_joint_single_point_trajectory_uses_stream_priority() -> None:
    from pib_motors.bus_writer import BusPriority

    elbow_left = StreamPrioritySpyMotor("elbow_left")
    elbow_right = StreamPrioritySpyMotor("elbow_right")
    lookup = {
        "elbow_left": [elbow_left],
        "elbow_right": [elbow_right],
    }
    module, _, _ = _load_motor_control_multi(lookup, [elbow_left, elbow_right])

    node = module.MotorControl.__new__(module.MotorControl)
    node.get_logger = MagicMock(return_value=MagicMock())
    node.joint_trajectory_publisher = MagicMock()
    node.trajectory_executor = module.TrajectoryExecutor(None, lookup)
    node.joint_table = StubJointTable(["elbow_left", "elbow_right"])

    def run_trajectory(joint_names: list[str], centidegs: list[int]) -> None:
        jt = FakeJointTrajectory()
        jt.joint_names = joint_names
        point = FakeJointTrajectoryPoint()
        for centideg in centidegs:
            point.positions.append(module.centideg_to_rad(centideg))
        jt.points.append(point)
        request = MagicMock()
        request.joint_trajectory = jt
        response = MagicMock()
        response.successful = True
        response.results = []
        module.MotorControl.apply_joint_trajectory(node, request, response)

    run_trajectory(["elbow_left", "elbow_right"], [100, 200])
    assert elbow_left.bus_priorities == [BusPriority.STREAM]
    assert elbow_right.bus_priorities == [BusPriority.STREAM]
    node.joint_trajectory_publisher.publish.assert_not_called()
    node.get_logger.return_value.info.assert_not_called()

    elbow_left.bus_priorities.clear()
    elbow_right.bus_priorities.clear()
    run_trajectory(["elbow_left"], [300])
    assert elbow_left.bus_priorities == [None]
    node.joint_trajectory_publisher.publish.assert_called_once()
    assert node.get_logger.return_value.info.call_count == 3

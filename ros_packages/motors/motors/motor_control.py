from typing import Iterable, Mapping, Sequence, Tuple
import math
import os
import time
from dataclasses import dataclass
from queue import SimpleQueue
import rclpy
from datatypes.msg import MotorResult, MotorSettings, SolidStateRelayState
from datatypes.srv import (
    ApplyMotorSettings,
    ApplyJointTrajectory,
    GetAllJointPositions,
    GetJointPosition,
)
from pib_api_client import motor_client
from pib_motors.bricklet import ipcon, connected_enumerate, solid_state_relay_bricklet
from pib_motors.motor import name_to_motors, motors
from rclpy.node import Node
from pib_motors.startup_pose_executor import StartupPoseExecutor
from pib_motors.motor import Motor
from pib_motors.joint_trajectory_command import (
    MotorOutcome,
    is_legacy_zip_shape,
    iter_single_point_centideg_targets,
    legacy_zip_outcomes,
    outcomes_to_success,
    validate_radians_trajectory,
)
from pib_motors.trajectory_executor import (
    TrajectoryExecutor,
    is_software_trajectory,
    validate_software_trajectory_schedule,
)
from pib_motors.perf_trace import (
    format_perf_trace_joint_state_sweep,
    format_perf_trace_trajectory_done,
    format_perf_trace_trajectory_start,
    log_perf_trace,
)
from pib_motors.bus_writer import (
    BusPriority,
    all_bus_writers,
    bus_writer_snapshot_has_anomaly,
    format_bus_writer_summary,
    shutdown_all_bus_writers,
)
from pib_motors.units import centideg_to_rad, rad_to_centideg
from pib_motors.joint_table import (
    JointTable,
    JointTableError,
    OperationalLimitError,
    UnverifiedJointError,
    load_joint_table,
)
from motors.motor_settings_merge import (
    copy_dto_into_motor_settings,
    merge_partial_settings,
    unknown_apply_fields,
)
from pib_motors.joint_state_sweep import sweep_feetech_joint_positions
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def motor_settings_ros_to_dto(ms: MotorSettings):
    return {
        "name": ms.motor_name,
        "turnedOn": ms.turned_on,
        "pulseWidthMin": ms.pulse_width_min,
        "pulseWidthMax": ms.pulse_width_max,
        "rotationRangeMin": ms.rotation_range_min,
        "rotationRangeMax": ms.rotation_range_max,
        "velocity": ms.velocity,
        "acceleration": ms.acceleration,
        "deceleration": ms.deceleration,
        "period": ms.period,
        "visible": ms.visible,
        "upperEndpoint": ms.upper_endpoint,
    }


def as_motor_positions(jt: JointTrajectory) -> Iterable[Tuple[str, int]]:
    """Unpack a single-point trajectory into ``(motor_name, centidegree)`` pairs."""
    return iter_single_point_centideg_targets(jt)


def motor_outcomes_to_ros(outcomes: Sequence[MotorOutcome]) -> list[MotorResult]:
    results: list[MotorResult] = []
    for motor_name, successful, error_code, detail in outcomes:
        result = MotorResult()
        result.motor_name = motor_name
        result.successful = successful
        result.error_code = error_code
        result.detail = detail
        results.append(result)
    return results


def as_joint_trajectory(motor_name: str, position_centideg: int) -> JointTrajectory:
    """Build a single-joint ``/joint_trajectory`` message (positions in radians)."""
    jt = JointTrajectory()
    jt.joint_names = [motor_name]
    point = JointTrajectoryPoint()
    point.positions.append(centideg_to_rad(position_centideg))
    jt.points = [point]
    return jt


def joint_trajectory_radians_to_centidegrees(
    jt: JointTrajectory,
    name_to_motors: Mapping[str, Sequence[Motor]],
) -> JointTrajectory:
    """Validate ROS radians and return a trajectory for internal centidegree control.

    Legacy 1:1 conversion for callers without a joint table. The node itself
    converts through ``JointTable.joint_to_motor_centideg`` instead, so a joint
    angle only reaches a motor through the calibrated transform.
    """
    converted = JointTrajectory()
    converted.joint_names = list(jt.joint_names)
    names = converted.joint_names
    points = list(jt.points)
    if not names or not points:
        return converted

    for point in points:
        positions = list(point.positions)
        if len(positions) < len(names):
            raise ValueError(
                f"trajectory point has {len(positions)} positions for "
                f"{len(names)} joint names"
            )
        new_point = JointTrajectoryPoint()
        new_point.time_from_start = point.time_from_start
        new_point.velocities = list(point.velocities)
        new_point.accelerations = list(point.accelerations)
        new_point.effort = list(point.effort)
        for joint_name, rad in zip(names, positions):
            new_point.positions.append(
                _rad_to_centideg_for_joint(joint_name, float(rad), name_to_motors)
            )
        converted.points.append(new_point)

    return converted


def _rad_to_centideg_for_joint(
    joint_name: str,
    radians: float,
    name_to_motors: Mapping[str, Sequence[Motor]],
) -> float:
    if joint_name not in name_to_motors:
        raise ValueError(f"unknown joint name '{joint_name}'")
    if not math.isfinite(radians):
        raise ValueError(f"joint '{joint_name}' position must be finite, got {radians}")
    centideg = rad_to_centideg(radians)
    motor = name_to_motors[joint_name][0]
    min_pos = motor.rotation_range_min
    max_pos = motor.rotation_range_max
    # A servo reports its position with its own tolerance, so live feedback can land a few
    # centidegrees beyond the configured range (measured: shoulder_vertical_left -9018).
    # Rejecting the whole trajectory for that makes the robot un-drivable, so the value is
    # clamped to the boundary instead - the same clamping Motor.set_position already applies.
    return float(min(max(centideg, min_pos), max_pos))


#: Error code for a command that arrived while no joint table could be read.
NO_JOINT_TABLE_ERROR_CODE = "no_joint_table"
#: Error code for a joint whose calibration nobody has verified.
UNVERIFIED_JOINT_ERROR_CODE = "unverified"
#: Error code for a name the joint table does not know.
UNKNOWN_JOINT_ERROR_CODE = "unknown_joint"

_NO_JOINT_TABLE_DETAIL = (
    "no joint table is available on this node, so no joint angle can be turned into a "
    "motor command; the command is refused instead of falling back to a one-to-one move"
)

#: How often the tables are re-read in the background. Reading 26 joined rows costs
#: nothing next to a bus sweep, and an install that lands after startup becomes
#: visible without a restart.
JOINT_TABLE_RELOAD_INTERVAL_SEC = 5.0


@dataclass(frozen=True)
class JointTarget:
    """One motor target that a requested joint name resolved to.

    ``requested`` is the name the caller sent (``dof_<key>``, the stable ``<key>`` or a
    multi-motor group such as ``all_fingers_left``) and ``requested_index`` is its
    position in that name list, so every expanded motor receives the angle the caller
    sent for the group. ``key`` and ``motor_name`` are the joint table's answer.
    """

    requested: str
    requested_index: int
    key: str
    motor_name: str


def classify_joint_error(error: BaseException) -> tuple[str, str]:
    """The ``(error_code, detail)`` a joint-table refusal is reported with."""
    detail = str(error)
    if isinstance(error, UnverifiedJointError):
        return UNVERIFIED_JOINT_ERROR_CODE, detail
    if isinstance(error, OperationalLimitError):
        return "out_of_range", detail
    lowered = detail.lower()
    if "unknown joint" in lowered:
        return UNKNOWN_JOINT_ERROR_CODE, detail
    if "no joint table" in lowered:
        return NO_JOINT_TABLE_ERROR_CODE, detail
    if "finite" in lowered:
        return "not_finite", detail
    if isinstance(error, JointTableError):
        return "joint_table_error", detail
    return "out_of_range", detail


def refinement_of_validation_code(error_code: str, detail: str) -> str:
    """Name a refusal that ``validate_radians_trajectory`` only saw through its text.

    It classifies a bare ``ValueError`` into a transport-level code, so an unverified
    joint would read as an out-of-range value. The table's own words are more precise,
    and they travel with the detail either way.
    """
    lowered = (detail or "").lower()
    if "not verified" in lowered:
        return UNVERIFIED_JOINT_ERROR_CODE
    if "no joint table" in lowered:
        return NO_JOINT_TABLE_ERROR_CODE
    if "unknown joint" in lowered:
        return UNKNOWN_JOINT_ERROR_CODE
    return error_code


def joint_radians_to_motor_centidegrees(
    jt: JointTrajectory,
    targets: Sequence[JointTarget],
    joint_table: JointTable,
) -> JointTrajectory:
    """Convert a normalized joint-space trajectory into a motor-centidegree one.

    The result carries the motor names, so ``as_motor_positions`` and
    ``TrajectoryExecutor`` keep working unchanged. Every point goes through
    ``JointTable.joint_to_motor_centideg`` - the one transform - and the motor's hard
    rotation range stays the final clamp in ``Motor.set_position``.
    """
    converted = JointTrajectory()
    converted.joint_names = [target.motor_name for target in targets]
    for point in list(jt.points):
        positions = list(point.positions)
        new_point = JointTrajectoryPoint()
        new_point.time_from_start = point.time_from_start
        new_point.velocities = list(point.velocities or [])
        new_point.accelerations = list(point.accelerations or [])
        new_point.effort = list(point.effort or [])
        # ``normalize_joint_trajectory`` already laid the positions out in target
        # order, so a group member reads the angle the caller sent for the group.
        for index, target in enumerate(targets):
            new_point.positions.append(
                float(
                    joint_table.joint_to_motor_centideg(
                        target.key, float(positions[index])
                    )
                )
            )
        converted.points.append(new_point)
    return converted


def joint_state_from_measurements(
    message,
    positions_centideg: Mapping[str, int],
    joint_table: JointTable,
) -> int:
    """Fill a ``JointState`` with the table's ``dof_*`` names and joint radians.

    The 26 driven joints are published in release order. A joint whose motor was not
    measured in this sweep is skipped; a mimic follower or a motor name is never
    published. Returns the number of joints written.
    """
    written = 0
    for urdf_name in joint_table.published_joint_names():
        joint = joint_table.joint(urdf_name)
        motor_name = joint.motor_name
        if motor_name not in positions_centideg:
            continue
        try:
            radians = joint_table.motor_to_joint_rad(
                joint.key, positions_centideg[motor_name]
            )
        except JointTableError:
            continue
        message.name.append(joint.urdf_joint)
        message.position.append(radians)
        written += 1
    return written


def normalize_joint_trajectory(
    jt: JointTrajectory, targets: Sequence[JointTarget]
) -> JointTrajectory:
    """A copy of ``jt`` that carries the table's stable keys on its motor targets.

    ``validate_radians_trajectory`` looks the names up in ``name_to_motors``, which
    knows the stable keys, so ``dof_<key>`` has to be resolved before it runs. A
    multi-motor group expands to one entry per driven motor, each carrying the joint
    angle the caller sent for the group.
    """
    normalized = JointTrajectory()
    normalized.joint_names = [target.key for target in targets]
    for point in list(jt.points):
        positions = list(point.positions)
        new_point = JointTrajectoryPoint()
        new_point.time_from_start = point.time_from_start
        new_point.positions = [
            float(positions[target.requested_index]) for target in targets
        ]
        new_point.velocities = list(point.velocities or [])
        new_point.accelerations = list(point.accelerations or [])
        new_point.effort = list(point.effort or [])
        normalized.points.append(new_point)
    return normalized


def outcomes_per_requested_name(
    requested_names: Sequence[str],
    targets: Sequence[JointTarget],
    outcomes_by_motor: Mapping[str, MotorOutcome],
) -> list[MotorOutcome]:
    """One ``MotorOutcome`` per requested name; a group fails if any member failed."""
    results: list[MotorOutcome] = []
    reported: list[str] = []
    for requested in requested_names:
        if requested in reported:
            continue
        reported.append(requested)
        members = [target for target in targets if target.requested == requested]
        failed = [
            member
            for member in members
            if not outcomes_by_motor.get(member.motor_name, ("", True, "", ""))[1]
        ]
        if not failed:
            results.append((requested, True, "", ""))
        else:
            _, _, error_code, detail = outcomes_by_motor[failed[0].motor_name]
            results.append((requested, False, error_code, detail))
    if not results:
        results.append(
            ("", False, "invalid_trajectory", "no joint name in the command")
        )
    return results


def validation_outcomes_per_requested_name(
    requested_names: Sequence[str],
    targets: Sequence[JointTarget],
    validation_errors: Mapping[str, Tuple[str, str]],
) -> list[MotorOutcome]:
    """Report ``validate_radians_trajectory``'s refusals under the caller's names.

    The validator works on the stable keys; a ``dof_*`` or group name has to be
    reported back as the caller wrote it. Its generic code is refined from the
    detail, so an unverified joint reads as ``unverified`` instead of ``out_of_range``.
    """
    results: list[MotorOutcome] = []
    reported: list[str] = []
    for requested in requested_names:
        if requested in reported:
            continue
        reported.append(requested)
        members = [target for target in targets if target.requested == requested]
        refusals = [
            validation_errors[member.key]
            for member in members
            if member.key in validation_errors
        ]
        if refusals:
            error_code, detail = refusals[0]
            results.append(
                (
                    requested,
                    False,
                    refinement_of_validation_code(error_code, detail),
                    detail,
                )
            )
        else:
            results.append((requested, False, "", "command rejected"))
    return results


def joint_radians_to_centideg_converter(joint_table: JointTable):
    """The per-joint converter ``validate_radians_trajectory`` expects.

    It is the table's one transform, so validation already refuses an unverified
    joint, an operational-limit violation and a value outside a calibrated curve -
    before any motor is written.
    """

    def convert(
        joint_key: str,
        radians: float,
        _name_to_motors: Mapping[str, Sequence[Motor]],
    ) -> float:
        return float(joint_table.joint_to_motor_centideg(joint_key, radians))

    return convert


class MotorControl(Node):

    def __init__(self):

        super().__init__("motor_control")

        # Toggle Devmode
        self.declare_parameter("dev", False)
        self.dev = self.get_parameter("dev").value

        self.declare_parameter("joint_state_publish_rate_hz", 10.0)
        rate_hz = float(self.get_parameter("joint_state_publish_rate_hz").value)
        if rate_hz <= 0:
            rate_hz = 10.0

        # Service for JointTrajectory
        self.srv = self.create_service(
            ApplyJointTrajectory, "apply_joint_trajectory", self.apply_joint_trajectory
        )

        # Publisher for JointTrajectory
        self.joint_trajectory_publisher = self.create_publisher(
            JointTrajectory, "joint_trajectory", 10
        )

        # Service for MotorSettings
        self.srv = self.create_service(
            ApplyMotorSettings, "apply_motor_settings", self.apply_motor_settings
        )

        # Service for Getting Joint Position
        self.srv_get_position = self.create_service(
            GetJointPosition, "get_joint_position", self.get_joint_position
        )

        self.srv_get_all_positions = self.create_service(
            GetAllJointPositions,
            "get_all_joint_positions",
            self.get_all_joint_positions,
        )

        self.joint_state_publisher = self.create_publisher(
            JointState, "joint_states", 10
        )
        self._joint_state_timer = self.create_timer(
            1.0 / rate_hz, self._publish_joint_states
        )
        self._trajectory_completion_queue: SimpleQueue = SimpleQueue()
        self._trajectory_completion_timer = self.create_timer(
            0.05, self._process_trajectory_completions
        )
        self._bus_writer_stats_timer = self.create_timer(
            1.0, self._log_bus_writer_stats
        )

        # Publisher for MotorSettings
        self.motor_settings_publisher = self.create_publisher(
            MotorSettings, "motor_settings", 10
        )

        self._startup_done = False

        # load motor-settings if not in dev mode
        if not self.dev:
            for motor in motors:
                if motor.check_if_motor_is_connected():
                    successful, motor_settings_dto = motor_client.get_motor_settings(
                        motor.name
                    )
                    if successful:
                        if not self._startup_done:
                            motor_settings_dto["turnedOn"] = False
                        motor.apply_settings(motor_settings_dto)

        # Log that initialization is complete
        self.get_logger().info("Now Running MOTOR_CONTROL")

        # Register and trigger enumeration of available bricklets to detect connected devices
        ipcon.register_callback(ipcon.CALLBACK_ENUMERATE, connected_enumerate)
        ipcon.enumerate()

        self.ssr_subscriber = self.create_subscription(
            SolidStateRelayState,
            "solid_state_relay_state",
            self.on_ssr_state_change,
            10,
        )

        #: The joint tables of this robot, or None when the data has not been installed.
        #: Read once here, then re-read on a short timer and before every command, so a
        #: re-install or a re-calibration is visible without restarting the node.
        self.joint_table: JointTable | None = self._load_joint_table()
        self._joint_table_timer = self.create_timer(
            JOINT_TABLE_RELOAD_INTERVAL_SEC, self._reload_joint_table
        )

        self.startup_pose_executor = StartupPoseExecutor(
            self, motors=motors, joint_table=self.joint_table
        )
        self.trajectory_executor = TrajectoryExecutor(self, name_to_motors)
        self._bricklet_positions_cache: dict[str, int] = {}
        self._bricklet_last_poll_monotonic: float = 0.0
        self._bricklet_motion_until_monotonic: float = 0.0

        #: Last known motor power state: None until a source told us, then True/False.
        self._relay_on: bool | None = None
        if solid_state_relay_bricklet is None:
            self.get_logger().info(
                "No SSR configured. Executing startup pose immediately."
            )
            self._startup_done = True
            self._execute_startup_pose()
        else:
            self._read_relay_state()

    def _load_joint_table(self, *, announce: bool = True) -> JointTable | None:
        """Read the joint tables, or name why there are none instead of guessing."""
        try:
            table = load_joint_table()
        except JointTableError as error:
            if announce:
                self.get_logger().error(
                    "joint table unavailable, so every joint command is refused and no "
                    f"joint state is published: {error}"
                )
            else:
                self.get_logger().debug(f"joint table still unavailable: {error}")
            return None
        self.get_logger().info(
            f"joint table loaded: variant {table.variant!r}, "
            f"{len(table.joints)} driven joints from {table.db_path}"
        )
        return table

    def _reload_joint_table(self) -> JointTable | None:
        """Re-read the tables; a failure keeps the previous table if there is one."""
        table = getattr(self, "joint_table", None)
        if table is None:
            # Nothing to fall back to: an install that lands after startup shows up
            # here, so the retry is quiet until it succeeds.
            table = self._load_joint_table(announce=False)
        else:
            try:
                table.reload()
            except JointTableError as error:
                # Keep the table that was good a moment ago: a half-written database
                # must not turn a working robot into one that refuses every command.
                self.get_logger().warning(
                    f"joint table reload failed, keeping the previous table: {error}"
                )
                return table
        self.joint_table = table
        executor = getattr(self, "startup_pose_executor", None)
        if executor is not None:
            executor.joint_table = table
        return table

    def _trajectory_targets(
        self, joint_table: JointTable, requested_names: Sequence[str]
    ) -> list[JointTarget]:
        """Resolve every requested name to the motor the joint table binds it to.

        A name the table does not know raises ``JointTableError`` naming it, so an
        unknown joint never becomes a one-to-one motor command. The aggregate names
        the SDK offers (``all_fingers_left``) expand to one target per driven motor,
        each receiving the group's angle and its own calibrated transform.
        """
        targets: list[JointTarget] = []
        for index, requested in enumerate(requested_names):
            motors_for_name = name_to_motors.get(requested)
            if motors_for_name is not None and len(motors_for_name) > 1:
                for motor in motors_for_name:
                    joint = joint_table.joint(motor.name)
                    targets.append(
                        JointTarget(
                            requested=requested,
                            requested_index=index,
                            key=joint.key,
                            motor_name=joint.motor_name,
                        )
                    )
                continue
            joint = joint_table.joint(requested)
            targets.append(
                JointTarget(
                    requested=requested,
                    requested_index=index,
                    key=joint.key,
                    motor_name=joint.motor_name,
                )
            )
        return targets

    def _read_relay_state(self) -> None:
        """Ask the relay brick directly once, so the first tick is not blind.

        The topic only fires on a change; without this the node would assume
        nothing and pay 26 serial timeouts per sweep while the power is off.
        """
        if solid_state_relay_bricklet is None:
            return
        try:
            self._relay_on = bool(solid_state_relay_bricklet.get_state())
        except Exception as error:  # noqa: BLE001 - unknown is a valid state
            self.get_logger().warn(f"Could not read the relay state: {error}")
            self._relay_on = None

    def _motor_power_is_off(self) -> bool:
        """True only when the relay definitely reports off.

        Unknown counts as on: a build without a relay, or a relay that has not
        answered yet, must not silently stop publishing joint states.
        """
        return self._relay_on is False

    def _execute_startup_pose(self):
        try:
            success = self.startup_pose_executor.execute()
            if success:
                self.get_logger().info("Startup pose execution completed successfully.")
            else:
                self.get_logger().warn(
                    "Startup pose execution completed with warnings."
                )
        except Exception as e:
            self.get_logger().error(
                f"Unexpected error while applying startup pose: {str(e)}"
            )

    def on_ssr_state_change(self, msg: SolidStateRelayState):
        self._relay_on = bool(msg.turned_on)
        if not msg.turned_on or self._startup_done:
            return
        self._startup_done = True
        self._execute_startup_pose()

    def apply_motor_settings(
        self, request: ApplyMotorSettings.Request, response: ApplyMotorSettings.Response
    ) -> ApplyMotorSettings.Response:

        response.settings_applied = True
        response.settings_persisted = True

        motor_settings_ros = request.motor_settings
        motor_settings_dto = motor_settings_ros_to_dto(motor_settings_ros)

        try:
            motors = name_to_motors[request.motor_settings.motor_name]
            apply_fields = [field for field in request.apply_fields if field]
            unknown = unknown_apply_fields(apply_fields)
            if unknown:
                self.get_logger().error(
                    "apply_motor_settings: unknown field(s) "
                    f"{unknown} for motor '{request.motor_settings.motor_name}' - "
                    "refusing the request instead of applying nothing silently."
                )
                response.settings_applied = False
                response.settings_persisted = False
                return response
            if (
                motor_settings_ros.pulse_width_min == -1
                and motor_settings_ros.pulse_width_max == -1
            ):
                for motor in motors:
                    applied = motor.calibrate_zero()
                    response.settings_applied &= applied
                    if applied:
                        self.joint_trajectory_publisher.publish(
                            as_joint_trajectory(motor.name, 0)
                        )
                        stored = motor.get_settings()
                        motor_settings_dto["pulseWidthMin"] = stored["pulseWidthMin"]
                        motor_settings_dto["pulseWidthMax"] = stored["pulseWidthMax"]
                        motor_settings_dto["turnedOn"] = True
                        motor_settings_ros.pulse_width_min = stored["pulseWidthMin"]
                        motor_settings_ros.pulse_width_max = stored["pulseWidthMax"]
                        motor_settings_ros.turned_on = True
                        if applied or self.dev:
                            persisted, _ = motor_client.update_motor_settings(
                                motor.name, motor_settings_dto
                            )
                            response.settings_persisted &= persisted
                            self.motor_settings_publisher.publish(motor_settings_ros)
                        self.get_logger().info(
                            f"calibrated zero on motor: {str(motor)}"
                        )
                return response

            for motor in motors:
                if apply_fields:
                    motor_settings_dto_for_motor = merge_partial_settings(
                        motor.get_settings(), motor_settings_dto, apply_fields
                    )
                else:
                    motor_settings_dto_for_motor = dict(motor_settings_dto)
                motor_settings_dto_for_motor["name"] = motor.name
                motor_settings_ros.motor_name = motor.name
                applied = motor.apply_settings(motor_settings_dto_for_motor)
                response.settings_applied &= applied
                if applied or self.dev:
                    persisted, _ = motor_client.update_motor_settings(
                        motor.name, motor_settings_dto_for_motor
                    )
                    response.settings_persisted &= persisted
                    copy_dto_into_motor_settings(
                        motor_settings_dto_for_motor, motor_settings_ros
                    )
                    self.motor_settings_publisher.publish(motor_settings_ros)
                self.get_logger().info(
                    f"updated motor: {str(motor)}"
                    + (f" (apply_fields={apply_fields})" if apply_fields else "")
                )

        except Exception as e:
            response.settings_applied = False
            response.settings_persisted = False
            self.get_logger().warn(
                f"Error while processing motor-settings-message: {str(e)}"
            )

        return response

    def _process_trajectory_completions(self) -> None:
        while not self._trajectory_completion_queue.empty():
            completion = self._trajectory_completion_queue.get()
            log_perf_trace(
                self.get_logger(),
                format_perf_trace_trajectory_done(
                    completion.duration_sec,
                    completion.successful,
                    completion.cancelled,
                ),
            )
            if completion.successful and not completion.cancelled:
                for motor_name in completion.joint_names:
                    for motor in name_to_motors[motor_name]:
                        self.joint_trajectory_publisher.publish(
                            as_joint_trajectory(motor.name, motor.get_position())
                        )

    def _stop_running_software_trajectory(self) -> None:
        if self.trajectory_executor.is_running():
            self.trajectory_executor.cancel()

    def apply_joint_trajectory(
        self,
        request: ApplyJointTrajectory.Request,
        response: ApplyJointTrajectory.Response,
    ) -> ApplyJointTrajectory.Response:
        """Apply a ``trajectory_msgs/JointTrajectory`` whose positions are in radians.

        Every name is resolved through the joint table, so a joint angle only reaches a
        motor through the one calibrated transform. The full command is validated -
        including the verified gate and the operational limits - before any motor write.
        """
        raw = request.joint_trajectory
        joint_names = list(raw.joint_names)
        response.results = []
        trace_started = time.monotonic()
        point_count = len(raw.points)

        if not joint_names and not raw.points:
            if self.trajectory_executor.is_running():
                self._stop_running_software_trajectory()
                response.successful = True
                response.results = []
            else:
                response.successful = False
                response.results = motor_outcomes_to_ros(
                    [
                        (
                            "",
                            False,
                            "invalid_trajectory",
                            "empty trajectory does not cancel a running sequence",
                        )
                    ]
                )
            return response

        if is_legacy_zip_shape(raw):
            outcomes = legacy_zip_outcomes(joint_names)
            response.successful = False
            response.results = motor_outcomes_to_ros(outcomes)
            self.get_logger().warning(
                f"apply_joint_trajectory rejected legacy zip shape for {len(joint_names)} joints"
            )
            return response

        joint_table = self._reload_joint_table()
        if joint_table is None:
            response.successful = False
            response.results = motor_outcomes_to_ros(
                [
                    (name, False, NO_JOINT_TABLE_ERROR_CODE, _NO_JOINT_TABLE_DETAIL)
                    for name in joint_names
                ]
            )
            self.get_logger().error(
                "apply_joint_trajectory rejected the command: "
                f"{_NO_JOINT_TABLE_DETAIL}"
            )
            return response

        try:
            targets = self._trajectory_targets(joint_table, joint_names)
        except JointTableError as error:
            error_code, detail = classify_joint_error(error)
            response.successful = False
            response.results = motor_outcomes_to_ros(
                [(name, False, error_code, detail) for name in joint_names]
            )
            self.get_logger().warning(f"apply_joint_trajectory rejected: {detail}")
            return response

        normalized = normalize_joint_trajectory(raw, targets)
        validation_errors, validation_outcomes = validate_radians_trajectory(
            normalized,
            name_to_motors,
            joint_radians_to_centideg_converter(joint_table),
        )
        if validation_errors is not None:
            response.successful = False
            response.results = motor_outcomes_to_ros(
                validation_outcomes_per_requested_name(
                    joint_names, targets, validation_errors
                )
            )
            self.get_logger().warning(
                f"apply_joint_trajectory rejected invalid trajectory: {validation_errors}"
            )
            return response

        if is_software_trajectory(raw):
            schedule_error = validate_software_trajectory_schedule(raw)
            if schedule_error is not None:
                response.successful = False
                response.results = motor_outcomes_to_ros(
                    [
                        (name, False, "invalid_schedule", schedule_error)
                        for name in joint_names
                    ]
                )
                self.get_logger().warning(
                    f"apply_joint_trajectory rejected invalid schedule: {schedule_error}"
                )
                return response

        try:
            jt = joint_radians_to_motor_centidegrees(normalized, targets, joint_table)
            motor_targets = list(as_motor_positions(jt))
            use_stream_priority = len(motor_targets) > 1 and not is_software_trajectory(
                jt
            )
            if not use_stream_priority:
                self._emit_trajectory_start(point_count, trace_started)
            if is_software_trajectory(jt):
                if self.trajectory_executor.is_running():
                    self._stop_running_software_trajectory()
                started, start_error = self.trajectory_executor.start_async(
                    jt, self._trajectory_completion_queue
                )
                if not started:
                    detail = start_error or "failed to start software trajectory"
                    outcomes = [
                        (name, False, "trajectory_rejected", detail)
                        for name in joint_names
                    ]
                    response.successful = False
                    response.results = motor_outcomes_to_ros(outcomes)
                    return response
                self._bricklet_motion_until_monotonic = time.monotonic() + 5.0
                outcomes = [(name, True, "", "") for name in joint_names]
                response.successful = outcomes_to_success(outcomes)
                response.results = motor_outcomes_to_ros(outcomes)
                return response

            if self.trajectory_executor.is_running():
                self._stop_running_software_trajectory()

            self._bricklet_motion_until_monotonic = time.monotonic() + 2.5
            outcomes_by_motor: dict[str, MotorOutcome] = {}
            for motor_name, position in motor_targets:
                motors_for_name = name_to_motors.get(motor_name)
                if not motors_for_name:
                    outcomes_by_motor[motor_name] = (
                        motor_name,
                        False,
                        "unknown_joint",
                        f"the joint table binds motor '{motor_name}', which this node "
                        "does not drive",
                    )
                    continue
                motor_ok = True
                detail = ""
                for motor in motors_for_name:
                    if not use_stream_priority:
                        self.get_logger().info(
                            f"setting position of {motor.name} to {position}"
                        )
                    if use_stream_priority:
                        try:
                            successful = motor.set_position(
                                position, bus_priority=BusPriority.STREAM
                            )
                        except TypeError:
                            successful = motor.set_position(position)
                    else:
                        successful = motor.set_position(position)
                    if not use_stream_priority:
                        self.get_logger().info(
                            f"setting position {'succeeded' if successful else 'failed'}."
                        )
                    motor_ok &= successful
                    if successful:
                        if not use_stream_priority:
                            self.joint_trajectory_publisher.publish(
                                as_joint_trajectory(motor.name, position)
                            )
                    else:
                        detail = f"failed to write position for motor '{motor.name}'"
                if motor_ok:
                    outcomes_by_motor[motor_name] = (motor_name, True, "", "")
                else:
                    outcomes_by_motor[motor_name] = (
                        motor_name,
                        False,
                        "write_failed",
                        detail,
                    )
            apply_outcomes = outcomes_per_requested_name(
                joint_names, targets, outcomes_by_motor
            )
            response.successful = outcomes_to_success(apply_outcomes)
            response.results = motor_outcomes_to_ros(apply_outcomes)
        except Exception as e:
            error_code, detail = classify_joint_error(e)
            response.successful = False
            response.results = motor_outcomes_to_ros(
                [(name, False, error_code, detail) for name in joint_names]
            )
            self.get_logger().error(f"error while applying joint-trajectory: {detail}")
        return response

    def _emit_trajectory_start(
        self, point_count: int, started_monotonic: float
    ) -> None:
        elapsed_ms = (time.monotonic() - started_monotonic) * 1000.0
        log_perf_trace(
            self.get_logger(),
            format_perf_trace_trajectory_start(point_count, elapsed_ms),
        )

    def _publish_joint_states(self) -> None:
        if self._motor_power_is_off():
            # No power on the bus: every read would burn its serial timeout.
            self._relay_off_skips = getattr(self, "_relay_off_skips", 0) + 1
            return
        started = time.monotonic()
        sweep = sweep_feetech_joint_positions(motors)
        positions = dict(sweep.positions_centideg)
        if not positions and sweep.ports_attempted == 0 and not sweep.ports_unreachable:
            cache = getattr(self, "_bricklet_positions_cache", None)
            if cache is None:
                cache = {}
                self._bricklet_positions_cache = cache
            last_poll = float(
                getattr(self, "_bricklet_last_poll_monotonic", 0.0) or 0.0
            )
            motion_until = float(
                getattr(self, "_bricklet_motion_until_monotonic", 0.0) or 0.0
            )
            traj_exec = getattr(self, "trajectory_executor", None)
            traj_running = bool(
                traj_exec is not None
                and callable(getattr(traj_exec, "is_running", None))
                and traj_exec.is_running()
            )
            idle_interval = float(
                os.environ.get("PIB_BRICKLET_IDLE_POLL_SEC", "1.0") or "1.0"
            )
            should_poll_hw = (
                not cache
                or traj_running
                or started < motion_until
                or (started - last_poll) >= idle_interval
            )
            if should_poll_hw:
                fresh: dict[str, int] = {}
                any_moving = False
                for motor in motors:
                    try:
                        if motor.check_if_motor_is_connected():
                            pos = int(round(motor.get_current_position()))
                            fresh[motor.name] = pos
                            has_reached = getattr(motor, "has_reached_position", None)
                            if callable(has_reached) and not has_reached():
                                any_moving = True
                    except Exception:
                        continue
                cache.clear()
                cache.update(fresh)
                self._bricklet_last_poll_monotonic = started
                if any_moving:
                    self._bricklet_motion_until_monotonic = max(
                        motion_until, started + 0.5
                    )
            positions.update(cache)
        if not positions:
            return

        joint_table = getattr(self, "joint_table", None)
        if joint_table is None:
            self.get_logger().debug(
                "no joint table, so no joint state is published: the motor "
                "measurements have no joint to belong to"
            )
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        published = joint_state_from_measurements(msg, positions, joint_table)
        if not published:
            return
        self.joint_state_publisher.publish(msg)
        elapsed_ms = (time.monotonic() - started) * 1000.0
        if os.environ.get("PIB_PERF_TRACE_SWEEP", "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            log_perf_trace(
                self.get_logger(),
                format_perf_trace_joint_state_sweep(
                    published,
                    elapsed_ms,
                    sweep.ports_succeeded,
                    sweep.ports_attempted,
                ),
            )

    def _log_bus_writer_stats(self) -> None:
        verbose = os.environ.get("PIB_PERF_TRACE_BUS_WRITER", "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        )
        for writer in all_bus_writers():
            snap = writer.counters().snapshot()
            if verbose or bus_writer_snapshot_has_anomaly(snap):
                log_perf_trace(
                    self.get_logger(), format_bus_writer_summary(writer, snap)
                )

    def get_all_joint_positions(
        self,
        request: GetAllJointPositions.Request,
        response: GetAllJointPositions.Response,
    ) -> GetAllJointPositions.Response:
        filter_names = [name for name in request.joint_names if name]
        if filter_names:
            target_names = filter_names
        else:
            target_names = sorted(name_to_motors.keys())

        response.header = Header()
        response.header.stamp = self.get_clock().now().to_msg()
        response.results = []
        response.positions = []

        if self._motor_power_is_off():
            response.successful = False
            response.message = "motor power is off (solid state relay off)"
            for joint_name in target_names:
                result = MotorResult()
                result.motor_name = joint_name
                result.successful = False
                if joint_name not in name_to_motors:
                    result.error_code = "unknown_joint"
                    result.detail = f"unknown joint name '{joint_name}'"
                else:
                    result.error_code = "bus_unavailable"
                    result.detail = response.message
                response.results.append(result)
                response.positions.append(0)
            return response

        sweep = sweep_feetech_joint_positions(motors)
        if (
            sweep.ports_attempted == 0
            and not sweep.ports_unreachable
            and not sweep.positions_centideg
        ):
            response.successful = False
            response.message = "no sweepable actuator family on this robot (servo bricklets report no position feedback)"
            for joint_name in target_names:
                result = MotorResult()
                result.motor_name = joint_name
                if joint_name not in name_to_motors:
                    result.successful = False
                    result.error_code = "unknown_joint"
                    result.detail = f"unknown joint name '{joint_name}'"
                else:
                    result.successful = False
                    result.error_code = "bus_unavailable"
                    result.detail = response.message
                response.results.append(result)
                response.positions.append(0)
            return response

        bus_error = ""
        if not sweep.positions_centideg and sweep.ports_unreachable:
            bus_error = (
                "no Feetech bus reachable "
                f"({sweep.ports_unreachable} port(s) did not answer; "
                "adapter absent or motor power off)"
            )
        response.successful = not bus_error
        response.message = bus_error
        for joint_name in target_names:
            result = MotorResult()
            result.motor_name = joint_name
            if joint_name not in name_to_motors:
                result.successful = False
                result.error_code = "unknown_joint"
                result.detail = f"unknown joint name '{joint_name}'"
                response.positions.append(0)
            elif joint_name in sweep.positions_centideg:
                result.successful = True
                result.error_code = ""
                result.detail = ""
                response.positions.append(int(sweep.positions_centideg[joint_name]))
            elif bus_error:
                result.successful = False
                result.error_code = "bus_unavailable"
                result.detail = bus_error
                response.positions.append(0)
            else:
                result.successful = False
                result.error_code = "position_unavailable"
                result.detail = "no measurement in bus sweep"
                response.positions.append(0)
            response.results.append(result)
        return response

    def get_joint_position(
        self,
        request: GetJointPosition.Request,
        response: GetJointPosition.Response,
    ) -> GetJointPosition.Response:
        joint_name = request.joint_name
        response.successful = True
        try:
            if joint_name not in name_to_motors:
                response.successful = False
                response.message = f"unknown joint name '{joint_name}'"
                return response

            motors_for_joint = name_to_motors[joint_name]
            motor = motors_for_joint[0]
            response.position = int(round(motor.get_current_position()))

        except Exception as e:
            response.successful = False
            response.message = str(e)
            self.get_logger().error(f"error getting position: {str(e)}")
        return response


def main(args=None):

    rclpy.init(args=args)
    motor_control = MotorControl()
    try:
        rclpy.spin(motor_control)
    finally:
        shutdown_all_bus_writers()
        motor_control.destroy_node()
    rclpy.shutdown()
    ipcon.disconnect()


if __name__ == "__main__":
    main()

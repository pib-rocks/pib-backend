#!/usr/bin/env python3
"""Per-joint hardware acceptance for the 26 driven joints (PR-2409, stage S8).

One joint at a time, on a powered robot, this runner measures where the joint is,
moves it to the positions a verification has to report (step, zero, min, max) and
watches it arrive. Only a run that passed every check may record the verdict: the
``POST /joints/<key>/verify`` call is made from here and nowhere else in the tool,
and only in ``--mode full``.

The default is report-only. Without ``--confirm-motion`` nothing is commanded: the
runner reads ``GET /bricklet/preflight``, reads ``GET /joints``, subscribes to
``/joint_states`` and prints the plan it would follow. The same three read-only
checks gate a motion run, and none of them may be skipped:

1. ``GET /bricklet/preflight`` has to answer ``ok: true`` - the controllers are the
   devices brickd reports and the relay is there, so the motors can be powered.
2. ``GET /joints`` has to describe the active variant's joints, including the
   ``zeroRad`` each joint's zero position is.
3. ``/joint_states`` has to carry a position for every joint in the run. The
   radians published there are the only source of a measured joint angle;
   ``/get_all_joint_positions`` answers motor centidegrees and is used only as an
   optional cross-check that the bus reports a value at all.

``--mode step`` never verifies a joint, not even a green one: a step only shows the
joint moves and settles, which is not the zero, min and max a verification claims.
``--mode full`` may verify, and only after every required check of that joint
passed. A failed run leaves the calibration exactly as it was.

Every run writes a JSON report: variant, joint, mode, start, targets, measured
values, checks, pass/fail, the preflight answer and a timestamp.

Only the standard library is imported at module level. ``rclpy`` and the ROS
message packages are imported inside ``RclpyBridge``, so this file imports and its
dry-run logic can be tested on a host without ROS. A real run needs the
``ros-motors`` image; see ``docs/runbooks/joint-acceptance.md``.

    python3 tools/joint_acceptance.py --joint elbow_left
    python3 tools/joint_acceptance.py --joint elbow_left --mode full --confirm-motion
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
import time
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence
from urllib.error import HTTPError, URLError
from urllib.parse import quote
from urllib.request import Request, urlopen

#: pib-api base URL: the compose service name, then the client's own default.
DEFAULT_API_BASE_URL = "http://flask-app:5000"
API_BASE_URL_ENV = "FLASK_API_BASE_URL"

PREFLIGHT_PATH = "/bricklet/preflight"
JOINTS_PATH = "/joints"
VERIFY_PATH = "/joints/{key}/verify"

HTTP_TIMEOUT_SECONDS = 30.0

#: The step every run takes first: five degrees away from the measured position.
STEP_DEGREES = 5.0
#: How close a measurement has to land to count as "reached".
DEFAULT_TOLERANCE_DEG = 2.0
DEFAULT_SETTLE_TIMEOUT_SECONDS = 6.0
DEFAULT_POLL_SECONDS = 0.15
DEFAULT_JOINT_STATE_TIMEOUT_SECONDS = 10.0

MODE_STEP = "step"
MODE_FULL = "full"
MODES = (MODE_STEP, MODE_FULL)

#: The checks a verification reports, the same set ``joint_api_service`` demands.
REQUIRED_CHECKS = ("step", "zero", "min", "max")
#: A finger or thumb joint also has to confirm its hand, as the backend demands.
HAND_JOINT_SUFFIXES = ("_stretch", "_opposition")

CENTIDEGREES_PER_RADIAN = 18000.0 / math.pi

REPORT_SCHEMA_VERSION = 1
REPORT_TOOL_NAME = "joint_acceptance"

EXIT_PASS = 0
EXIT_FAIL = 1
EXIT_BLOCKED = 2
EXIT_ERROR = 3

#: Two targets closer than this are the same physical move and are merged.
_MERGE_EPS_RAD = 1e-6
_EPS = 1e-9
#: A settle loop never spins longer than this, whatever the clock says.
_MAX_SETTLE_READS = 10000


# --- errors ------------------------------------------------------------------


class AcceptanceRefused(Exception):
    """The run cannot start or cannot go on, and nothing more was moved."""

    code = "refused"

    def __init__(self, message: str, *, code: str | None = None) -> None:
        super().__init__(message)
        if code:
            self.code = code


class RosUnavailable(AcceptanceRefused):
    """This Python cannot talk to ROS: the run belongs in the ros-motors image."""

    code = "ros_unavailable"


# --- the joint payload -------------------------------------------------------


@dataclass(frozen=True)
class JointRange:
    """One joint of the active variant, in joint radians."""

    key: str
    urdf_joint: str
    min_rad: float
    max_rad: float
    zero_rad: float
    verified: bool

    @property
    def is_hand(self) -> bool:
        """Whether this joint moves a finger or a thumb."""
        return self.key.endswith(HAND_JOINT_SUFFIXES)

    @property
    def required_checks(self) -> tuple[str, ...]:
        """The checks a verification of this joint has to report, and pass."""
        if self.is_hand:
            return REQUIRED_CHECKS + ("hands",)
        return REQUIRED_CHECKS


def _number(entry: Mapping[str, Any], field: str) -> float:
    value = entry.get(field)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise AcceptanceRefused(
            f"joint {entry.get('key')!r} has no numeric {field!r}, found {value!r}",
            code="joint_payload_invalid",
        )
    number = float(value)
    if not math.isfinite(number):
        raise AcceptanceRefused(
            f"joint {entry.get('key')!r} has a {field!r} of {value!r}, which is not "
            "finite",
            code="joint_payload_invalid",
        )
    return number


def parse_joint_payload(payload: Any) -> tuple[str, list[JointRange]]:
    """``(variant, joints)`` from ``GET /joints``, or a named refusal."""
    if not isinstance(payload, Mapping):
        raise AcceptanceRefused(
            f"GET {JOINTS_PATH} answered {type(payload).__name__}, expected an object",
            code="joint_payload_invalid",
        )
    variant = payload.get("variant")
    if not isinstance(variant, str) or not variant:
        raise AcceptanceRefused(
            f"GET {JOINTS_PATH} names no hardware variant, found {variant!r}",
            code="joint_payload_invalid",
        )
    entries = payload.get("joints")
    if not isinstance(entries, Sequence) or isinstance(entries, (str, bytes)):
        raise AcceptanceRefused(
            f"GET {JOINTS_PATH} carries no joint list, found "
            f"{type(entries).__name__}",
            code="joint_payload_invalid",
        )
    if not entries:
        raise AcceptanceRefused(
            f"GET {JOINTS_PATH} carries an empty joint list for variant {variant!r}",
            code="joint_payload_invalid",
        )

    joints: list[JointRange] = []
    for entry in entries:
        if not isinstance(entry, Mapping):
            raise AcceptanceRefused(
                f"GET {JOINTS_PATH} carries a {type(entry).__name__} where a joint "
                "entry belongs",
                code="joint_payload_invalid",
            )
        key = entry.get("key")
        urdf_joint = entry.get("urdfJoint")
        if not isinstance(key, str) or not key:
            raise AcceptanceRefused(
                f"a joint entry of GET {JOINTS_PATH} names no key, found {key!r}",
                code="joint_payload_invalid",
            )
        if not isinstance(urdf_joint, str) or not urdf_joint:
            raise AcceptanceRefused(
                f"joint {key!r} names no urdfJoint, found {urdf_joint!r}",
                code="joint_payload_invalid",
            )
        joint = JointRange(
            key=key,
            urdf_joint=urdf_joint,
            min_rad=_number(entry, "minRad"),
            max_rad=_number(entry, "maxRad"),
            zero_rad=_number(entry, "zeroRad"),
            verified=entry.get("verified") is True,
        )
        if joint.min_rad > joint.max_rad:
            raise AcceptanceRefused(
                f"joint {key!r} has minRad {joint.min_rad!r} above maxRad "
                f"{joint.max_rad!r}",
                code="joint_payload_invalid",
            )
        joints.append(joint)
    return variant, joints


def select_joints(
    joints: Sequence[JointRange], requested: Sequence[str]
) -> list[JointRange]:
    """The named joints in the order asked for, or all of them when none is named."""
    if not requested:
        return list(joints)
    by_key = {joint.key: joint for joint in joints}
    unknown = [key for key in requested if key not in by_key]
    if unknown:
        raise AcceptanceRefused(
            "unknown joint " + ", ".join(repr(key) for key in unknown) + "; the "
            "variant drives " + ", ".join(repr(joint.key) for joint in joints),
            code="unknown_joint",
        )
    selected: list[JointRange] = []
    for key in requested:
        if by_key[key] not in selected:
            selected.append(by_key[key])
    return selected


# --- the plan ----------------------------------------------------------------


@dataclass(frozen=True)
class MotionStep:
    """One commanded position and the checks its measurement stands for."""

    name: str
    target_rad: float
    checks: tuple[str, ...]
    clamped: bool = False


def clamp_to_range(joint: JointRange, value: float) -> float:
    return min(max(value, joint.min_rad), joint.max_rad)


def plan_step_moves(
    joint: JointRange,
    start_rad: float,
    step_rad: float,
    tolerance_rad: float,
    *,
    both_directions: bool,
) -> list[MotionStep]:
    """Steps away from the measured position, preferring the positive direction.

    A joint already near its upper limit steps down instead, and one whose reachable
    travel is shorter than the tolerance has no step to offer: a move nobody could
    tell from standing still is not evidence.
    """
    moves: list[MotionStep] = []
    for name, sign in (("step_positive", 1.0), ("step_negative", -1.0)):
        wanted = start_rad + sign * step_rad
        target = clamp_to_range(joint, wanted)
        if abs(target - start_rad) + _EPS < tolerance_rad:
            continue
        moves.append(
            MotionStep(
                name=name,
                target_rad=target,
                checks=("step",),
                clamped=abs(target - wanted) > _EPS,
            )
        )
        if not both_directions:
            break
    if not moves:
        raise AcceptanceRefused(
            f"joint {joint.key!r} has no room for a {math.degrees(step_rad):.2f} deg "
            f"step from {start_rad:.4f} rad inside {joint.min_rad:.4f}.."
            f"{joint.max_rad:.4f} rad",
            code="no_step_room",
        )
    return moves


def _merged(steps: list[MotionStep], step: MotionStep) -> None:
    """Append, or fold into the previous step when both name the same position.

    Only the previous step can be folded into: a later move to the same place is a
    separate observation, because what matters is where the joint was in between.
    """
    if steps and abs(steps[-1].target_rad - step.target_rad) <= _MERGE_EPS_RAD:
        previous = steps[-1]
        steps[-1] = replace(
            previous,
            name=f"{previous.name}+{step.name}",
            checks=previous.checks
            + tuple(check for check in step.checks if check not in previous.checks),
            clamped=previous.clamped or step.clamped,
        )
        return
    steps.append(step)


def plan_motion(
    joint: JointRange,
    start_rad: float,
    step_rad: float,
    tolerance_rad: float,
    *,
    full: bool,
) -> list[MotionStep]:
    """The ordered moves of one joint: the step, the full checks, then the way back."""
    steps: list[MotionStep] = []
    for step in plan_step_moves(
        joint,
        start_rad,
        step_rad,
        tolerance_rad,
        both_directions=bool(full and joint.is_hand),
    ):
        _merged(steps, step)

    if full:
        hand_check: tuple[str, ...] = ("hands",) if joint.is_hand else ()
        for name, wanted, check in (
            ("zero", joint.zero_rad, "zero"),
            ("min", joint.min_rad, "min"),
            ("max", joint.max_rad, "max"),
        ):
            target = clamp_to_range(joint, wanted)
            checks: tuple[str, ...] = (check,)
            if name in ("min", "max"):
                checks += hand_check
            _merged(
                steps,
                MotionStep(
                    name=name,
                    target_rad=target,
                    checks=checks,
                    clamped=abs(target - wanted) > _EPS,
                ),
            )

    _merged(
        steps,
        MotionStep(name="return", target_rad=start_rad, checks=("return",)),
    )
    return steps


# --- running the steps -------------------------------------------------------


@dataclass
class StepObservation:
    """What one commanded position was measured to be."""

    name: str
    target_rad: float
    checks: tuple[str, ...]
    clamped: bool
    measured_rad: float | None = None
    error_rad: float | None = None
    settled: bool = False
    direction_ok: bool | None = None
    passed: bool = False
    error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "targetRad": _round(self.target_rad),
            "checks": list(self.checks),
            "clamped": self.clamped,
            "measuredRad": _round(self.measured_rad),
            "errorRad": _round(self.error_rad),
            "settled": self.settled,
            "directionOk": self.direction_ok,
            "passed": self.passed,
            "error": self.error,
        }


def settle_on(
    ros: Any,
    joint: JointRange,
    target_rad: float,
    tolerance_rad: float,
    timeout_seconds: float,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    poll_seconds: float,
) -> tuple[float | None, bool, str | None]:
    """Read the joint until it is within tolerance of the target or time is up.

    Returns ``(measured, settled, error)``. A read that refuses is not raised: the
    joint has already moved, so the run records what was seen and stops moving it.
    """
    deadline = clock() + timeout_seconds
    # A joint state arrives about every 100 ms. Asking for a message "newer than the
    # last one" with a near-zero window would miss it every time, so each poll waits
    # at least a couple of poll intervals and the deadline bounds the loop.
    grace = max(poll_seconds * 2.0, 0.5)
    measured: float | None = None
    read_error: str | None = None
    for _ in range(_MAX_SETTLE_READS):
        remaining = min(max(deadline - clock(), 0.0), 1.0)
        try:
            positions = ros.read_positions(
                [joint], within_seconds=max(remaining, grace)
            )
        except AcceptanceRefused as error:
            # One missed message is not a verdict: the deadline decides, so a
            # transient DDS hiccup does not fail a joint that did move.
            read_error = str(error)
            if clock() >= deadline:
                return measured, False, read_error
            sleep(poll_seconds)
            continue
        read_error = None
        measured = positions.get(joint.key)
        if measured is not None and abs(measured - target_rad) <= tolerance_rad:
            return measured, True, None
        if clock() >= deadline:
            return measured, False, None
        sleep(poll_seconds)
    return measured, False, read_error


def execute_step(
    ros: Any,
    joint: JointRange,
    step: MotionStep,
    reference_rad: float,
    tolerance_rad: float,
    *,
    timeout_seconds: float,
    poll_seconds: float,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> StepObservation:
    """Command one position, wait for it, and judge the measurement."""
    observation = StepObservation(
        name=step.name,
        target_rad=step.target_rad,
        checks=step.checks,
        clamped=step.clamped,
    )
    ros.move(joint, step.target_rad)
    measured, settled, error = settle_on(
        ros,
        joint,
        step.target_rad,
        tolerance_rad,
        timeout_seconds,
        clock,
        sleep,
        poll_seconds,
    )
    observation.measured_rad = measured
    observation.settled = settled
    observation.error = error
    if measured is None:
        return observation
    observation.error_rad = measured - step.target_rad
    wanted_delta = step.target_rad - reference_rad
    measured_delta = measured - reference_rad
    # The direction is judged from the measurement alone, never from "it settled":
    # a joint that ended up where it was asked to be went the right way, and one
    # that did not is worth reporting even when the numbers look close.
    observation.direction_ok = (
        None if abs(wanted_delta) <= _EPS else bool(measured_delta * wanted_delta > 0)
    )
    observation.passed = settled and observation.direction_ok is not False
    return observation


def checks_from_observations(
    joint: JointRange, observations: Sequence[StepObservation]
) -> dict[str, bool]:
    """Every required check of the joint, true only where every observation passed.

    A check nobody observed is false: "I did not measure it" is not "it passed",
    the same rule the backend's verification write path applies. A check several
    observations carry (a hand joint's step, taken in both directions) is true only
    when all of them passed.
    """
    seen: set[str] = set()
    verdicts = {name: True for name in joint.required_checks}
    for observation in observations:
        for check in observation.checks:
            if check in verdicts:
                seen.add(check)
                verdicts[check] = verdicts[check] and observation.passed
    return {
        name: bool(verdicts[name] and name in seen) for name in joint.required_checks
    }


# --- the HTTP side -----------------------------------------------------------


class HttpApi:
    """The three pib-api routes the runner needs, over the standard library."""

    def __init__(self, base_url: str, timeout: float = HTTP_TIMEOUT_SECONDS) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def _url(self, path: str) -> str:
        return self.base_url + path

    def _read(self, request: Request) -> Any:
        url = request.full_url
        try:
            with urlopen(request, timeout=self.timeout) as response:
                body = response.read().decode("utf-8")
        except HTTPError as error:
            detail = ""
            if error.fp is not None:
                detail = error.fp.read().decode("utf-8", errors="replace")[:300]
            raise AcceptanceRefused(
                f"{url} answered {error.code} {error.reason}: {detail}".rstrip(": "),
                code="api_error",
            ) from error
        except URLError as error:
            raise AcceptanceRefused(
                f"{url} is unreachable: {error.reason}",
                code="api_unreachable",
            ) from error
        try:
            return json.loads(body)
        except ValueError as error:
            raise AcceptanceRefused(
                f"{url} did not answer JSON: {error}", code="api_error"
            ) from error

    def preflight(self) -> dict[str, Any]:
        payload = self._read(Request(self._url(PREFLIGHT_PATH), method="GET"))
        if not isinstance(payload, Mapping):
            raise AcceptanceRefused(
                f"GET {PREFLIGHT_PATH} answered {type(payload).__name__}, expected "
                "an object",
                code="preflight_invalid",
            )
        return dict(payload)

    def joints(self) -> Any:
        return self._read(Request(self._url(JOINTS_PATH), method="GET"))

    def verify(
        self,
        key: str,
        checks: Mapping[str, bool],
        *,
        operator: str | None = None,
        note: str | None = None,
    ) -> dict[str, Any]:
        payload: dict[str, Any] = {"checks": dict(checks)}
        if operator:
            payload["operator"] = operator
        if note:
            payload["note"] = note
        request = Request(
            self._url(VERIFY_PATH.format(key=quote(key, safe=""))),
            data=json.dumps(payload).encode("utf-8"),
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        answer = self._read(request)
        return dict(answer) if isinstance(answer, Mapping) else {"answer": answer}


# --- the ROS side ------------------------------------------------------------


class RclpyBridge:
    """``/joint_states`` in, single-point trajectories out. Imports rclpy lazily."""

    def __init__(
        self,
        *,
        node_name: str = "joint_acceptance",
        joint_state_timeout: float = DEFAULT_JOINT_STATE_TIMEOUT_SECONDS,
        service_timeout: float = 20.0,
    ) -> None:
        try:
            import rclpy
            from datatypes.srv import (  # noqa: F401  (needed at runtime)
                ApplyJointTrajectory,
                GetAllJointPositions,
            )
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        except ImportError as error:
            raise RosUnavailable(
                "rclpy and the datatypes messages are not importable from "
                f"{sys.executable}: {error}. Run the acceptance inside the "
                "ros-motors image (see docs/runbooks/joint-acceptance.md).",
                code="ros_unavailable",
            ) from error

        self._rclpy = rclpy
        self._ApplyJointTrajectory = ApplyJointTrajectory
        self._GetAllJointPositions = GetAllJointPositions
        self._JointTrajectory = JointTrajectory
        self._JointTrajectoryPoint = JointTrajectoryPoint
        self._joint_state_timeout = joint_state_timeout
        self._service_timeout = service_timeout
        self._latest: Any = None
        self._messages_seen = 0
        self._closed = False

        rclpy.init()
        self._node = Node(node_name)
        self._subscription = self._node.create_subscription(
            JointState, "joint_states", self._remember, 10
        )
        self._trajectory_client = self._node.create_client(
            ApplyJointTrajectory, "apply_joint_trajectory"
        )
        self._positions_client = self._node.create_client(
            GetAllJointPositions, "get_all_joint_positions"
        )

    # -- reading ---------------------------------------------------------

    def _remember(self, message: Any) -> None:
        self._latest = message
        self._messages_seen += 1

    def _spin(self, seconds: float = 0.05) -> None:
        self._rclpy.spin_once(self._node, timeout_sec=seconds)

    def _fresh_state(self, within_seconds: float) -> Any:
        """The next ``/joint_states`` message newer than the last one read."""
        seen = self._messages_seen
        deadline = time.monotonic() + within_seconds
        while time.monotonic() < deadline:
            self._spin()
            if self._messages_seen != seen:
                return self._latest
        return None

    def read_positions(
        self,
        joints: Sequence[JointRange],
        *,
        within_seconds: float | None = None,
    ) -> dict[str, float]:
        """The joint radians of ``/joint_states`` for the named joints."""
        timeout = (
            self._joint_state_timeout if within_seconds is None else within_seconds
        )
        message = self._fresh_state(timeout)
        if message is None:
            raise AcceptanceRefused(
                f"/joint_states published nothing within {timeout:.1f} s: the "
                "motors node is not running, or the relay keeps the bus unpowered",
                code="joint_states_missing",
            )
        index = {name: position for position, name in enumerate(message.name)}
        measured: dict[str, float] = {}
        for joint in joints:
            position = index.get(joint.urdf_joint)
            if position is None or position >= len(message.position):
                continue
            value = float(message.position[position])
            if math.isfinite(value):
                measured[joint.key] = value
        return measured

    def read_motor_centidegrees(
        self, joints: Sequence[JointRange]
    ) -> dict[str, int] | None:
        """The optional ``/get_all_joint_positions`` cross-check, or ``None``."""
        if not self._positions_client.service_is_ready():
            return None
        request = self._GetAllJointPositions.Request()
        request.joint_names = [joint.key for joint in joints]
        future = self._positions_client.call_async(request)
        self._rclpy.spin_until_future_complete(
            self._node, future, timeout_sec=self._service_timeout
        )
        response = future.result()
        if response is None:
            return None
        measured: dict[str, int] = {}
        results = list(getattr(response, "results", []) or [])
        positions = list(getattr(response, "positions", []) or [])
        for index, result in enumerate(results):
            name = getattr(result, "motor_name", "")
            if not getattr(result, "successful", False) or index >= len(positions):
                continue
            measured[str(name)] = int(positions[index])
        return measured or None

    # -- moving ----------------------------------------------------------

    def move(self, joint: JointRange, target_rad: float) -> None:
        """One single-point ``/apply_joint_trajectory`` command in joint radians."""
        if not self._trajectory_client.service_is_ready() and (
            not self._trajectory_client.wait_for_service(timeout_sec=5.0)
        ):
            raise AcceptanceRefused(
                "/apply_joint_trajectory is not available: the motors node is not "
                "up, so no joint may be commanded",
                code="ros_unavailable",
            )
        request = self._ApplyJointTrajectory.Request()
        trajectory = self._JointTrajectory()
        trajectory.joint_names = [joint.urdf_joint]
        point = self._JointTrajectoryPoint()
        point.positions = [float(target_rad)]
        trajectory.points.append(point)
        request.joint_trajectory = trajectory

        future = self._trajectory_client.call_async(request)
        self._rclpy.spin_until_future_complete(
            self._node, future, timeout_sec=self._service_timeout
        )
        response = future.result()
        if response is None:
            raise AcceptanceRefused(
                f"/apply_joint_trajectory did not answer within "
                f"{self._service_timeout:.0f} s while moving {joint.key!r} to "
                f"{target_rad:.6f} rad",
                code="motion_timeout",
            )
        if getattr(response, "successful", False) is not True:
            raise AcceptanceRefused(
                f"the driver refused moving {joint.key!r} to {target_rad:.6f} rad: "
                + _describe_results(getattr(response, "results", [])),
                code="motion_refused",
            )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._node.destroy_node()
        finally:
            self._rclpy.shutdown()


def _describe_results(results: Sequence[Any], limit: int = 3) -> str:
    parts = []
    for result in list(results)[:limit]:
        code = getattr(result, "error_code", "") or "refused"
        detail = getattr(result, "detail", "") or ""
        parts.append(f"[{code}] {detail}".strip())
    return "; ".join(parts) or "the driver reported no reason"


# --- the report --------------------------------------------------------------


def _round(value: float | None, digits: int = 6) -> float | None:
    return None if value is None else round(float(value), digits)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def centidegrees_to_radians(value: float) -> float:
    """The motor angle a centidegree reading stands for, as a rough cross-check."""
    return float(value) / CENTIDEGREES_PER_RADIAN


def cross_check_entry(
    joint: JointRange, measured_rad: float | None, centidegrees: int | None
) -> dict[str, Any]:
    """What ``/get_all_joint_positions`` said, never a verdict on its own.

    It answers motor centidegrees, not the joint transform that produced
    ``/joint_states``, so the two can differ by the calibration and the number is
    recorded for the operator rather than compared against the joint's range.
    """
    if centidegrees is None:
        return {"performed": False}
    motor_rad = centidegrees_to_radians(centidegrees)
    delta = None if measured_rad is None else motor_rad - measured_rad
    return {
        "performed": True,
        "centidegrees": int(centidegrees),
        "motorRad": _round(motor_rad),
        "deltaToJointStatesRad": _round(delta),
        "note": (
            f"motor-side centidegrees for {joint.key}, not the calibrated joint "
            "transform; a delta here is not a failure"
        ),
    }


def _describe_issues(issues: Sequence[Any], limit: int = 3) -> str:
    if not issues:
        return "the report carries no issue explaining why"
    parts = []
    for issue in issues[:limit]:
        if isinstance(issue, Mapping):
            code = issue.get("code") or "issue"
            message = issue.get("message") or ""
            parts.append(f"[{code}] {message}".strip())
        else:
            parts.append(str(issue))
    if len(issues) > limit:
        parts.append(f"and {len(issues) - limit} more")
    return "; ".join(parts)


@dataclass(frozen=True)
class Options:
    """Everything the runner was asked to do."""

    api_base_url: str = DEFAULT_API_BASE_URL
    joints: tuple[str, ...] = ()
    mode: str = MODE_STEP
    confirm_motion: bool = False
    dry_run: bool = False
    report_path: str | None = None
    step_deg: float = STEP_DEGREES
    tolerance_deg: float = DEFAULT_TOLERANCE_DEG
    settle_timeout: float = DEFAULT_SETTLE_TIMEOUT_SECONDS
    poll_interval: float = DEFAULT_POLL_SECONDS
    joint_state_timeout: float = DEFAULT_JOINT_STATE_TIMEOUT_SECONDS
    cross_check: bool = False
    operator: str | None = None
    note: str | None = None

    @property
    def motion_requested(self) -> bool:
        """Whether this run may command a joint at all."""
        return self.confirm_motion and not self.dry_run


@dataclass
class RunOutcome:
    report: dict[str, Any]
    exit_code: int


def run_acceptance(
    options: Options,
    *,
    api: Any,
    ros_factory: Callable[[], Any],
    now: Callable[[], str] = _utc_now,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> RunOutcome:
    """Run one acceptance pass and never raise: a refusal is a report too."""
    report = _report_envelope(options, now=now)
    try:
        return _run_acceptance(
            options,
            report=report,
            api=api,
            ros_factory=ros_factory,
            now=now,
            clock=clock,
            sleep=sleep,
        )
    except AcceptanceRefused as error:
        # The report keeps whatever the run had already learned: the preflight
        # answer, the variant, the joints measured before the refusal.
        report["blocked"] = {"code": error.code, "message": str(error)}
        report["pass"] = False
        report["exitCode"] = EXIT_BLOCKED
        return RunOutcome(report=report, exit_code=EXIT_BLOCKED)


def _report_envelope(options: Options, *, now: Callable[[], str]) -> dict[str, Any]:
    return {
        "schemaVersion": REPORT_SCHEMA_VERSION,
        "tool": REPORT_TOOL_NAME,
        "timestamp": now(),
        "api": options.api_base_url,
        "mode": options.mode,
        "motionRequested": options.motion_requested,
        "motionPerformed": False,
        "operator": options.operator,
        "note": options.note,
        "variant": None,
        "preflight": None,
        "warnings": [],
        "joints": [],
        "blocked": None,
        "pass": False,
        "exitCode": EXIT_BLOCKED,
    }


def _check_options(options: Options) -> None:
    if options.mode not in MODES:
        raise AcceptanceRefused(
            f"unknown mode {options.mode!r}; use one of {', '.join(MODES)}",
            code="bad_options",
        )
    if not math.isfinite(options.step_deg) or options.step_deg <= 0:
        raise AcceptanceRefused(
            f"--step-deg has to be a positive number of degrees, found "
            f"{options.step_deg!r}",
            code="bad_options",
        )
    if not math.isfinite(options.tolerance_deg) or options.tolerance_deg <= 0:
        raise AcceptanceRefused(
            f"--tolerance-deg has to be a positive number of degrees, found "
            f"{options.tolerance_deg!r}",
            code="bad_options",
        )
    if options.tolerance_deg >= options.step_deg:
        raise AcceptanceRefused(
            f"a {options.tolerance_deg:.2f} deg tolerance cannot tell a "
            f"{options.step_deg:.2f} deg step from standing still; lower the "
            "tolerance or raise the step",
            code="step_too_small",
        )
    if options.motion_requested and not options.joints:
        raise AcceptanceRefused(
            "a motion run has to name its joints: pass --joint <key> once per "
            "joint, so no joint moves by accident",
            code="motion_needs_explicit_joint",
        )


def _warn_unverified_for_motion(
    selected: Sequence[JointRange], options: Options, report: dict[str, Any]
) -> None:
    """Record, before anything moves, that the driver may refuse this joint.

    The driver derives no motor command from an unverified calibration, so the
    first move of a fresh joint comes back as ``unverified``. That answer belongs
    to the driver, not to a guess made here from the same database: the runner
    records the warning, attempts the first move, and reports the refusal if the
    driver gives one. Nothing else is commanded after it.
    """
    if not options.motion_requested:
        return
    for joint in selected:
        if joint.verified:
            continue
        report["warnings"].append(
            {
                "code": "joint_not_verified",
                "joint": joint.key,
                "message": (
                    f"joint {joint.key!r} has no verification yet; the driver "
                    "refuses to command an unverified joint, so this run will stop "
                    "at its first move unless the calibration is confirmed first"
                ),
            }
        )


def _skipped_entry(
    joint: JointRange,
    options: Options,
    *,
    code: str,
    message: str | None = None,
) -> dict[str, Any]:
    """A joint the run stopped before: measured nothing, moved nothing, failed."""
    entry = _joint_entry(joint, options)
    entry["pass"] = False
    entry["error"] = message or f"not attempted: the run stopped with {code}"
    entry["errorCode"] = code
    return entry


def _run_acceptance(
    options: Options,
    *,
    report: dict[str, Any],
    api: Any,
    ros_factory: Callable[[], Any],
    now: Callable[[], str],
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> RunOutcome:
    _check_options(options)
    step_rad = math.radians(options.step_deg)
    tolerance_rad = math.radians(options.tolerance_deg)

    preflight = api.preflight()
    report["preflight"] = {
        "ok": preflight.get("ok") is True,
        "issues": list(preflight.get("issues") or []),
    }
    if preflight.get("ok") is not True:
        raise AcceptanceRefused(
            "GET /bricklet/preflight is not ok: "
            + _describe_issues(list(preflight.get("issues") or []))
            + ". The wiring has to be green before any joint moves",
            code="preflight_not_ok",
        )

    variant, joints = parse_joint_payload(api.joints())
    report["variant"] = variant
    selected = select_joints(joints, options.joints)
    _warn_unverified_for_motion(selected, options, report)

    aborted: AcceptanceRefused | None = None
    ros = ros_factory()
    try:
        # Read every joint of the run before the first command: a joint the bus
        # does not report would otherwise be discovered after another joint moved.
        try:
            starts = ros.read_positions(selected)
        except AcceptanceRefused as error:
            for joint in selected:
                report["joints"].append(
                    _skipped_entry(joint, options, code=error.code, message=str(error))
                )
            raise
        missing = [joint for joint in selected if joint.key not in starts]
        if missing:
            message = (
                "/joint_states carries no position for "
                + ", ".join(repr(joint.key) for joint in missing)
                + " ("
                + ", ".join(joint.urdf_joint for joint in missing)
                + "); the bus sweep skipped it or the motor is not answering. "
                "Nothing was moved."
            )
            for joint in selected:
                report["joints"].append(
                    _skipped_entry(
                        joint,
                        options,
                        code="joint_states_missing",
                        message=message,
                    )
                )
            raise AcceptanceRefused(message, code="joint_states_missing")
        for joint in selected:
            if aborted is not None:
                # Nothing further is commanded: an earlier joint stopped the run.
                report["joints"].append(
                    _skipped_entry(joint, options, code=aborted.code)
                )
                continue
            entry = _accept_joint(
                joint,
                options,
                ros,
                start=starts[joint.key],
                step_rad=step_rad,
                tolerance_rad=tolerance_rad,
                api=api,
                now=now,
                clock=clock,
                sleep=sleep,
            )
            report["joints"].append(entry)
            if not entry["pass"]:
                # A joint that did not arrive stops the run: the robot just showed
                # something is wrong, and the next command would ignore that.
                aborted = AcceptanceRefused(
                    entry.get("error") or f"joint {joint.key!r} failed its acceptance",
                    code=entry.get("errorCode") or "joint_failed",
                )
    finally:
        ros.close()

    report["motionPerformed"] = any(entry.get("steps") for entry in report["joints"])
    if aborted is not None:
        report["blocked"] = {"code": aborted.code, "message": str(aborted)}

    passed = all(entry["pass"] for entry in report["joints"])
    if options.mode == MODE_FULL and options.motion_requested:
        passed = passed and all(
            entry.get("verifiedAfter") is True for entry in report["joints"]
        )
    report["pass"] = bool(passed)
    report["exitCode"] = EXIT_PASS if passed else EXIT_FAIL
    return RunOutcome(report=report, exit_code=report["exitCode"])


def _accept_joint(
    joint: JointRange,
    options: Options,
    ros: Any,
    *,
    start: float,
    step_rad: float,
    tolerance_rad: float,
    api: Any,
    now: Callable[[], str],
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> dict[str, Any]:
    """Plan one joint, (maybe) move it, and (in full mode only) verify it.

    Never raises for this joint's own trouble: a refusal becomes a failed entry that
    carries what was known at the time, because the report is the only record of what
    happened on the bench.
    """
    entry = _joint_entry(joint, options)
    entry["startRad"] = _round(start)
    entry["crossCheck"] = cross_check_entry(joint, start, None)
    if options.cross_check:
        try:
            centidegrees = ros.read_motor_centidegrees([joint]) or {}
        except AcceptanceRefused:
            centidegrees = {}
        entry["crossCheck"] = cross_check_entry(
            joint, start, centidegrees.get(joint.key)
        )

    try:
        plan = plan_motion(
            joint,
            start,
            step_rad,
            tolerance_rad,
            full=options.mode == MODE_FULL,
        )
    except AcceptanceRefused as error:
        entry.update(_failed(error.code, str(error)))
        return entry
    entry["plannedTargets"] = [
        {
            "name": step.name,
            "targetRad": _round(step.target_rad),
            "checks": list(step.checks),
            "clamped": step.clamped,
        }
        for step in plan
    ]

    if not options.motion_requested:
        return entry

    observations: list[StepObservation] = []
    reference = start
    for step in plan:
        try:
            observation = execute_step(
                ros,
                joint,
                step,
                reference,
                tolerance_rad,
                timeout_seconds=options.settle_timeout,
                poll_seconds=options.poll_interval,
                clock=clock,
                sleep=sleep,
            )
        except AcceptanceRefused as error:
            # The driver refused this target. Nothing after it is attempted, so the
            # operator finds the robot where the report says it is.
            entry["steps"].append(
                {
                    "name": step.name,
                    "targetRad": _round(step.target_rad),
                    "checks": list(step.checks),
                    "clamped": step.clamped,
                    "measuredRad": _round(reference),
                    "errorRad": None,
                    "settled": False,
                    "directionOk": None,
                    "passed": False,
                    "error": str(error),
                }
            )
            entry.update(_failed(error.code, str(error)))
            break
        observations.append(observation)
        entry["steps"].append(observation.as_dict())
        entry["endRad"] = _round(observation.measured_rad)
        if not observation.passed:
            entry["pass"] = False
            entry["error"] = (
                f"the joint did not reach {step.target_rad:.6f} rad in step "
                f"{step.name!r}; no further move was attempted"
            )
            break
        if observation.measured_rad is not None:
            reference = observation.measured_rad

    last = observations[-1] if observations else None
    entry["returnedToStart"] = (
        bool(last.passed)
        if last is not None
        and "return" in last.checks
        and abs(last.target_rad - start) <= _MERGE_EPS_RAD
        else None
    )

    if options.mode == MODE_FULL:
        entry["checks"] = checks_from_observations(joint, observations)
    if entry["pass"] and options.mode == MODE_FULL:
        if all(entry["checks"].values()):
            entry["pass"], entry["verifiedAfter"], entry["verifyError"] = _verify(
                api, joint, entry["checks"], options=options, now=now
            )
        else:
            entry["pass"] = False
            entry["error"] = (
                "not every required check passed, so the joint stays unverified"
            )
    return entry


def _joint_entry(joint: JointRange, options: Options) -> dict[str, Any]:
    """The report entry of one joint, before anything was measured."""
    return {
        "key": joint.key,
        "urdfJoint": joint.urdf_joint,
        "handJoint": joint.is_hand,
        "limitsRad": {
            "min": _round(joint.min_rad),
            "zero": _round(joint.zero_rad),
            "max": _round(joint.max_rad),
        },
        "requiredChecks": list(joint.required_checks),
        "verificationRequested": options.mode == MODE_FULL and options.motion_requested,
        "verifiedBefore": joint.verified,
        "verifiedAfter": joint.verified,
        "startRad": None,
        "mode": options.mode,
        "plannedTargets": [],
        "steps": [],
        "checks": {},
        "endRad": None,
        "returnedToStart": None,
        "crossCheck": {"performed": False},
        "pass": True,
        "error": None,
        "errorCode": None,
        "verifyError": None,
    }


def _failed(code: str, message: str) -> dict[str, Any]:
    return {"pass": False, "error": message, "errorCode": code}


def _verify(
    api: Any,
    joint: JointRange,
    checks: Mapping[str, bool],
    *,
    options: Options,
    now: Callable[[], str],
) -> tuple[bool, bool, str | None]:
    """Record the verdict, and report a refusal instead of claiming one.

    Returns ``(passed, verified_after, error)``. ``verified_after`` is what the API
    answered, never what the runner hoped: a refusal leaves it at the value the
    joint had before, and an explicit ``"verified": false`` is reported as such.
    """
    note = options.note or f"{REPORT_TOOL_NAME} {options.mode} run at {now()}"
    try:
        answer = api.verify(joint.key, checks, operator=options.operator, note=note)
    except AcceptanceRefused as error:
        return False, joint.verified, str(error)
    verified = answer.get("verified")
    if verified is True:
        return True, True, None
    if verified is False:
        return (
            False,
            False,
            f"the API did not confirm the verdict, it answered {verified!r}",
        )
    return False, joint.verified, f"the API did not answer with a verdict: {answer}"


# --- the summary -------------------------------------------------------------


def format_summary(report: Mapping[str, Any]) -> list[str]:
    """The short human summary printed next to the JSON."""
    preflight = report.get("preflight")
    if preflight is None:
        preflight_line = "preflight: not asked"
    elif preflight.get("ok") is True:
        preflight_line = "preflight: ok"
    else:
        preflight_line = "preflight: not ok"
    motion = "yes" if report.get("motionPerformed") else "no (report only)"
    lines = [
        preflight_line,
        f"variant: {report.get('variant') or 'unknown'}"
        f"   mode: {report.get('mode')}"
        f"   motion: {motion}",
    ]
    for entry in report.get("joints") or []:
        start = entry.get("startRad")
        start_text = (
            f"{start:.4f} rad"
            if isinstance(start, (int, float)) and not isinstance(start, bool)
            else "not measured"
        )
        if entry.get("steps"):
            passed = sum(1 for step in entry["steps"] if step.get("passed"))
            end = entry.get("endRad")
            end_text = (
                f"{end:.4f} rad"
                if isinstance(end, (int, float)) and not isinstance(end, bool)
                else "unknown"
            )
            lines.append(
                f"{entry['key']}: start {start_text}, end {end_text}, "
                f"{passed}/{len(entry['steps'])} steps passed"
            )
        elif entry.get("plannedTargets"):
            targets = ", ".join(
                f"{target['name']} {target['targetRad']:.4f}"
                for target in entry["plannedTargets"]
            )
            lines.append(f"{entry['key']}: start {start_text}, planned {targets}")
        else:
            lines.append(f"{entry['key']}: start {start_text}, nothing planned")
        if entry.get("checks"):
            lines.append(
                "    checks: "
                + ", ".join(
                    f"{name}={'true' if value else 'false'}"
                    for name, value in entry["checks"].items()
                )
            )
        if entry.get("verifyError"):
            lines.append(f"    verify failed: {entry['verifyError']}")
        if entry.get("error"):
            lines.append(f"    {entry['error']}")
    blocked = report.get("blocked")
    if blocked:
        lines.append(f"blocked [{blocked['code']}]: {blocked['message']}")
    for warning in report.get("warnings") or []:
        lines.append(f"warning [{warning['code']}]: {warning['message']}")
    lines.append("result: " + ("PASS" if report.get("pass") else "FAIL"))
    return lines


def write_report(report: Mapping[str, Any], path: str | Path) -> Path:
    """Write the JSON report beside a temporary file, then move it into place."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    handle = tempfile.NamedTemporaryFile(
        "w",
        dir=str(target.parent),
        prefix=target.name + ".",
        suffix=".tmp",
        delete=False,
        encoding="utf-8",
    )
    try:
        json.dump(report, handle, indent=2, sort_keys=True)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    finally:
        handle.close()
    os.replace(handle.name, target)
    return target


# --- the command line --------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Per-joint hardware acceptance: measure, step, and (only in full mode) "
            "verify one or more joints. Report-only unless --confirm-motion is given."
        )
    )
    parser.add_argument(
        "--api",
        dest="api_base_url",
        default=os.environ.get(API_BASE_URL_ENV) or DEFAULT_API_BASE_URL,
        help=f"pib-api base URL (default: {DEFAULT_API_BASE_URL})",
    )
    parser.add_argument(
        "--joint",
        dest="joints",
        action="append",
        default=[],
        help="joint key to accept; repeat for several (default: every joint)",
    )
    parser.add_argument(
        "--mode",
        choices=MODES,
        default=MODE_STEP,
        help="step: move and settle only; full: step, zero, min, max and verify",
    )
    parser.add_argument(
        "--confirm-motion",
        action="store_true",
        help="allow the runner to command joints; without it nothing moves",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="never command a joint, even with --confirm-motion",
    )
    parser.add_argument(
        "--report",
        default=None,
        help="write the JSON report here (default: print it to stdout)",
    )
    parser.add_argument(
        "--step-deg",
        type=float,
        default=STEP_DEGREES,
        help=f"size of the first step in degrees (default: {STEP_DEGREES})",
    )
    parser.add_argument(
        "--tolerance-deg",
        type=float,
        default=DEFAULT_TOLERANCE_DEG,
        help="how close counts as arrived, in degrees "
        f"(default: {DEFAULT_TOLERANCE_DEG})",
    )
    parser.add_argument(
        "--settle-timeout",
        type=float,
        default=DEFAULT_SETTLE_TIMEOUT_SECONDS,
        help="seconds to wait for a move to settle "
        f"(default: {DEFAULT_SETTLE_TIMEOUT_SECONDS})",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=DEFAULT_POLL_SECONDS,
        help=f"seconds between /joint_states reads (default: {DEFAULT_POLL_SECONDS})",
    )
    parser.add_argument(
        "--joint-state-timeout",
        type=float,
        default=DEFAULT_JOINT_STATE_TIMEOUT_SECONDS,
        help="seconds to wait for the first /joint_states message "
        f"(default: {DEFAULT_JOINT_STATE_TIMEOUT_SECONDS})",
    )
    parser.add_argument(
        "--cross-check",
        action="store_true",
        help="also read /get_all_joint_positions and record it (never a verdict)",
    )
    parser.add_argument("--operator", default=None, help="name for the report")
    parser.add_argument("--note", default=None, help="free note for the report")
    return parser


def options_from_args(argv: Sequence[str] | None = None) -> Options:
    arguments = build_parser().parse_args(argv)
    return Options(
        api_base_url=arguments.api_base_url,
        joints=tuple(arguments.joints),
        mode=arguments.mode,
        confirm_motion=arguments.confirm_motion,
        dry_run=arguments.dry_run,
        report_path=arguments.report,
        step_deg=arguments.step_deg,
        tolerance_deg=arguments.tolerance_deg,
        settle_timeout=arguments.settle_timeout,
        poll_interval=arguments.poll_interval,
        joint_state_timeout=arguments.joint_state_timeout,
        cross_check=arguments.cross_check,
        operator=arguments.operator,
        note=arguments.note,
    )


def main(argv: Sequence[str] | None = None) -> int:
    options = options_from_args(argv)
    try:
        outcome = run_acceptance(
            options,
            api=HttpApi(options.api_base_url),
            ros_factory=lambda: RclpyBridge(
                joint_state_timeout=options.joint_state_timeout
            ),
        )
    except Exception as error:  # noqa: BLE001 - an operator tool reports, never dumps
        print(f"joint_acceptance: {type(error).__name__}: {error}", file=sys.stderr)
        return EXIT_ERROR

    for line in format_summary(outcome.report):
        print(line)
    if options.report_path:
        path = write_report(outcome.report, options.report_path)
        print(f"report: {path}")
    else:
        print(json.dumps(outcome.report, indent=2, sort_keys=True))
    return outcome.exit_code


if __name__ == "__main__":
    sys.exit(main())

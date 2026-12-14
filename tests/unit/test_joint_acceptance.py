"""Unit tests for the per-joint hardware acceptance runner (PR-2409, stage S8).

Nothing here touches ROS, a motor or the network. The tool under test imports only
the standard library, so it loads on the CI image; the ROS side is replaced by a
stub that answers with scripted positions, and the API side by a stub that records
the calls it got. That is what lets the safe-default rules be held by a test:

- nothing moves without ``--confirm-motion``,
- nothing moves while the preflight is red,
- ``--mode step`` never verifies a joint,
- ``--mode full`` verifies only after every required check passed,
- ``/joint_states`` radians are the measurement, ``/get_all_joint_positions`` is
  not.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_PATH = REPO_ROOT / "tools" / "joint_acceptance.py"

#: The acceptance values of the release for the two joints used here: an elbow
#: (0..135 deg, zero at 45 deg) and a finger stretch (0..90 deg, zero at 0).
#: ``verified`` is true because the driver refuses to command a joint no
#: calibration has confirmed, so only a confirmed joint can be measured by a
#: motion run; the unverified case has its own test.
ELBOW = {
    "key": "elbow_left",
    "urdfJoint": "dof_elbow_left",
    "minRad": 0.0,
    "maxRad": 2.35619,
    "zeroRad": 0.7854,
    "mechanicalMinRad": -0.1,
    "mechanicalMaxRad": 2.4,
    "verified": True,
}
FINGER = {
    "key": "index_left_stretch",
    "urdfJoint": "dof_index_left_stretch",
    "minRad": 0.0,
    "maxRad": 1.5708,
    "zeroRad": 0.0,
    "mechanicalMinRad": 0.0,
    "mechanicalMaxRad": 1.6,
    "verified": True,
}


def _load_tool():
    spec = importlib.util.spec_from_file_location("joint_acceptance_tool", TOOL_PATH)
    module = importlib.util.module_from_spec(spec)
    # Dataclasses resolve their module through sys.modules, so it has to be there.
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def tool():
    return _load_tool()


def _payload(*entries: dict, variant: str = "pib5edu") -> dict:
    return {"variant": variant, "joints": [dict(entry) for entry in entries]}


class _FakeApi:
    """The three routes the runner uses, answering from a script."""

    def __init__(
        self,
        *,
        preflight_ok: bool = True,
        payload: dict | None = None,
        verify_verified: bool = True,
    ) -> None:
        self.preflight_ok = preflight_ok
        self.payload = payload if payload is not None else _payload(ELBOW, FINGER)
        self.verify_verified = verify_verified
        self.calls: list[tuple] = []
        self.verify_bodies: list[dict] = []

    def preflight(self) -> dict:
        self.calls.append(("preflight",))
        issues = (
            []
            if self.preflight_ok
            else [{"code": "missing_ssr", "message": "the relay is not connected"}]
        )
        return {"ok": self.preflight_ok, "controllers": [], "issues": issues}

    def joints(self) -> dict:
        self.calls.append(("joints",))
        return self.payload

    def verify(self, key, checks, *, operator=None, note=None) -> dict:
        self.calls.append(("verify", key))
        self.verify_bodies.append(
            {"key": key, "checks": dict(checks), "operator": operator, "note": note}
        )
        return {"key": key, "verified": self.verify_verified}

    def verified_keys(self) -> list[str]:
        return [call[1] for call in self.calls if call[0] == "verify"]


class _FakeRos:
    """Scripted ``/joint_states``: a move is "arrived" unless told otherwise.

    ``stuck`` keeps a joint where it is, ``refuse_at`` refuses the n-th move and
    ``centidegrees`` answers the optional cross-check.
    """

    def __init__(
        self,
        positions: dict[str, float],
        *,
        stuck: bool = False,
        refuse_at: int | None = None,
        centidegrees: dict[str, int] | None = None,
        refusal=None,
    ) -> None:
        self.positions = dict(positions)
        self.stuck = stuck
        self.refuse_at = refuse_at
        self.centidegrees = centidegrees
        self.refusal = refusal
        self.moves: list[tuple[str, float]] = []
        self.reads = 0
        self.closed = False

    def read_positions(self, joints, within_seconds=None):
        self.reads += 1
        return {
            joint.key: self.positions[joint.key]
            for joint in joints
            if joint.key in self.positions
        }

    def move(self, joint, target_rad):
        self.moves.append((joint.key, target_rad))
        if self.refuse_at is not None and len(self.moves) == self.refuse_at:
            raise self.refusal()
        if not self.stuck:
            self.positions[joint.key] = target_rad

    def read_motor_centidegrees(self, joints):
        if self.centidegrees is None:
            return None
        return {
            joint.key: self.centidegrees[joint.key]
            for joint in joints
            if joint.key in self.centidegrees
        }

    def close(self) -> None:
        self.closed = True


def _refusal(tool, message: str, code: str) -> Exception:
    """A refusal of the module under test, built from the loaded module."""
    return tool.AcceptanceRefused(message, code=code)


class _Clock:
    """A monotonic clock that only moves when the runner sleeps."""

    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += max(float(seconds), 0.001)


def _run(
    tool,
    *,
    api: _FakeApi | None = None,
    ros: _FakeRos | None = None,
    ros_factory=None,
    **options,
):
    clock = _Clock()
    api = api if api is not None else _FakeApi()
    ros = ros if ros is not None else _FakeRos({"elbow_left": 0.9})
    factory = ros_factory if ros_factory is not None else (lambda: ros)
    outcome = tool.run_acceptance(
        tool.Options(**options),
        api=api,
        ros_factory=factory,
        now=lambda: "2026-12-14T16:00:00+00:00",
        clock=clock,
        sleep=clock.sleep,
    )
    return outcome, api, ros


# --- the tool loads without ROS ----------------------------------------------


def test_the_tool_imports_without_rclpy(tool):
    assert "rclpy" not in tool.__dict__
    assert tool.__file__ == str(TOOL_PATH)


def test_a_run_needs_ros_and_says_where_it_belongs(tool, monkeypatch):
    """A host Python has no rclpy: the bridge refuses instead of half-working."""
    monkeypatch.setitem(sys.modules, "rclpy", None)

    with pytest.raises(tool.RosUnavailable) as error:
        tool.RclpyBridge()

    assert "ros-motors" in str(error.value)
    assert error.value.code == "ros_unavailable"


# --- the joint payload -------------------------------------------------------


def test_the_payload_is_read_in_radians_and_keeps_the_zero(tool):
    variant, joints = tool.parse_joint_payload(
        {
            "variant": "pib5edu",
            "joints": [
                {
                    **{**ELBOW, "verified": False},
                    "source": "cad+servo",
                    # A field the runner does not use must not make it refuse.
                    "mechanicalMinRad": None,
                }
            ],
        }
    )

    assert variant == "pib5edu"
    assert [joint.key for joint in joints] == ["elbow_left"]
    assert joints[0].zero_rad == pytest.approx(0.7854)
    assert joints[0].min_rad == 0.0
    assert joints[0].max_rad == pytest.approx(2.35619)
    assert joints[0].verified is False


@pytest.mark.parametrize(
    "payload",
    [
        [],
        "joints",
        {"joints": [ELBOW]},
        {"variant": "", "joints": [ELBOW]},
        {"variant": "pib5edu"},
        {"variant": "pib5edu", "joints": "none"},
        {"variant": "pib5edu", "joints": []},
        {"variant": "pib5edu", "joints": [None]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "key": ""}]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "urdfJoint": None}]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "minRad": "0"}]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "maxRad": float("nan")}]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "zeroRad": True}]},
        {"variant": "pib5edu", "joints": [{**ELBOW, "minRad": 2.0, "maxRad": 1.0}]},
    ],
)
def test_a_payload_that_cannot_describe_the_joints_is_refused(tool, payload):
    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.parse_joint_payload(payload)

    assert error.value.code == "joint_payload_invalid"
    assert str(error.value)


def test_the_named_joints_are_selected_and_duplicates_dropped(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW, FINGER))

    assert [joint.key for joint in tool.select_joints(joints, [])] == [
        "elbow_left",
        "index_left_stretch",
    ]
    assert [
        joint.key for joint in tool.select_joints(joints, ["index_left_stretch"])
    ] == ["index_left_stretch"]
    assert [
        joint.key for joint in tool.select_joints(joints, ["elbow_left", "elbow_left"])
    ] == ["elbow_left"]


def test_an_unknown_joint_is_named_and_blocks_the_run(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW, FINGER))

    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.select_joints(joints, ["elbow_left", "tail_wag"])

    assert error.value.code == "unknown_joint"
    assert "tail_wag" in str(error.value)
    assert "elbow_left" in str(error.value)


# --- the plan ----------------------------------------------------------------


def test_step_mode_plans_one_step_and_the_way_back(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW))
    joint = joints[0]

    plan = tool.plan_motion(
        joint,
        start_rad=0.9,
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=False,
    )

    assert [step.name for step in plan] == ["step_positive", "return"]
    assert plan[0].target_rad == pytest.approx(0.9 + math.radians(5.0))
    assert plan[0].checks == ("step",)
    assert plan[0].clamped is False
    assert plan[-1].target_rad == pytest.approx(0.9)
    assert plan[-1].checks == ("return",)


def test_full_mode_plans_step_zero_min_max_and_return(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW))

    plan = tool.plan_motion(
        joints[0],
        start_rad=0.9,
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=True,
    )

    assert [step.name for step in plan] == [
        "step_positive",
        "zero",
        "min",
        "max",
        "return",
    ]
    assert plan[1].target_rad == pytest.approx(0.7854)
    assert plan[1].checks == ("zero",)
    assert plan[2].checks == ("min",)
    assert plan[3].checks == ("max",)
    assert plan[0].target_rad == pytest.approx(0.9 + math.radians(5.0))
    assert plan[-1].target_rad == pytest.approx(0.9)


def test_a_hand_joint_steps_both_ways_and_checks_its_hand(tool):
    _, joints = tool.parse_joint_payload(_payload(FINGER))
    joint = joints[0]

    assert joint.is_hand is True
    assert joint.required_checks == ("step", "zero", "min", "max", "hands")

    plan = tool.plan_motion(
        joint,
        start_rad=0.3,
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=True,
    )

    # zero and min are the same position for this joint, so they merge into one move
    # that carries both checks: one measurement can only be one position.
    assert [step.name for step in plan] == [
        "step_positive",
        "step_negative",
        "zero+min",
        "max",
        "return",
    ]
    # The hand check rides on min (a finger end position) and on max, the two places
    # where a stuck finger would show; it merged with the zero move because that is
    # the same physical position as this joint's min.
    assert plan[2].checks == ("zero", "min", "hands")
    assert plan[3].checks == ("max", "hands")


def test_a_single_joint_never_steps_twice(tool):
    _, joints = tool.parse_joint_payload(_payload(FINGER))

    plan = tool.plan_motion(
        joints[0],
        start_rad=0.3,
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=True,
    )

    assert [step.name for step in plan].count("step_positive") == 1
    assert plan[0].target_rad > 0.3
    assert plan[1].target_rad < 0.3


def test_a_joint_at_its_upper_limit_steps_down_instead(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW))

    plan = tool.plan_motion(
        joints[0],
        start_rad=joints[0].max_rad,
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=False,
    )

    # The positive step has nowhere to go and is dropped rather than clamped onto
    # the start, which would be a "pass" without the joint moving.
    assert plan[0].target_rad == pytest.approx(joints[0].max_rad - math.radians(5.0))


def test_a_step_target_never_leaves_the_accepted_range(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW))

    plan = tool.plan_motion(
        joints[0],
        start_rad=joints[0].max_rad - math.radians(3.0),
        step_rad=math.radians(5.0),
        tolerance_rad=math.radians(2.0),
        full=False,
    )

    target = plan[0]
    assert target.target_rad == pytest.approx(joints[0].max_rad)
    assert target.clamped is True
    assert joints[0].min_rad <= target.target_rad <= joints[0].max_rad


def test_a_joint_with_no_room_for_a_step_is_refused(tool):
    _, joints = tool.parse_joint_payload(
        _payload({**ELBOW, "minRad": 0.5, "maxRad": 0.5, "zeroRad": 0.5})
    )

    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.plan_motion(
            joints[0],
            start_rad=0.5,
            step_rad=math.radians(5.0),
            tolerance_rad=math.radians(2.0),
            full=False,
        )

    assert error.value.code == "no_step_room"


# --- the safe default --------------------------------------------------------


def test_without_confirm_motion_nothing_moves_and_only_reads_happen(tool):
    outcome, api, ros = _run(tool, joints=("elbow_left",))

    assert outcome.exit_code == tool.EXIT_PASS
    assert ros.moves == []
    assert api.verified_keys() == []
    assert [call[0] for call in api.calls] == ["preflight", "joints"]
    report = outcome.report
    assert report["pass"] is True
    assert report["motionRequested"] is False
    assert report["motionPerformed"] is False
    assert report["variant"] == "pib5edu"
    assert report["preflight"] == {"ok": True, "issues": []}


def test_a_dry_run_never_moves_even_with_confirm_motion(tool):
    outcome, api, ros = _run(
        tool,
        api=_FakeApi(),
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
        dry_run=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert ros.moves == []
    assert api.verified_keys() == []
    assert outcome.report["motionRequested"] is False


def test_a_red_preflight_blocks_the_run_before_ros_is_even_opened(tool):
    api = _FakeApi(preflight_ok=False)

    def _must_not_be_called():
        raise AssertionError("no ROS session may be opened while the preflight is red")

    outcome, api, _ = _run(
        tool,
        api=api,
        ros_factory=_must_not_be_called,
        joints=("elbow_left",),
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert outcome.report["pass"] is False
    assert outcome.report["blocked"]["code"] == "preflight_not_ok"
    assert "missing_ssr" in outcome.report["blocked"]["message"]
    # What was learned is kept, so the operator can see why it stopped.
    assert outcome.report["preflight"]["ok"] is False
    assert outcome.report["preflight"]["issues"][0]["code"] == "missing_ssr"
    assert outcome.report["joints"] == []
    # The joints were not even read: a red preflight ends the run there.
    assert [call[0] for call in api.calls] == ["preflight"]


def test_the_preflight_is_asked_before_the_joints_and_before_any_move(tool):
    api = _FakeApi()

    outcome, api, ros = _run(
        tool,
        api=api,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    # preflight, joints, verify - and nothing else, in that order.
    assert [call[0] for call in api.calls] == ["preflight", "joints", "verify"]
    assert ros.moves


def test_a_python_without_ros_is_a_blocked_report_not_a_crash(tool):
    def _no_ros():
        raise tool.RosUnavailable(
            "rclpy is not importable: run the acceptance in the ros-motors image",
            code="ros_unavailable",
        )

    outcome, api, _ = _run(
        tool,
        ros_factory=_no_ros,
        joints=("elbow_left",),
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert outcome.report["blocked"]["code"] == "ros_unavailable"
    assert "ros-motors" in outcome.report["blocked"]["message"]
    # The read-only checks did run, and the variant they named is kept.
    assert outcome.report["variant"] == "pib5edu"
    assert outcome.report["preflight"]["ok"] is True
    assert api.verified_keys() == []


def test_a_motion_run_has_to_name_its_joints(tool):
    def _must_not_be_called():
        raise AssertionError("an unnamed motion run must not open a ROS session")

    outcome, _, _ = _run(
        tool,
        ros_factory=_must_not_be_called,
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert outcome.report["blocked"]["code"] == "motion_needs_explicit_joint"


def test_a_tolerance_the_step_cannot_beat_is_refused(tool):
    outcome, api, ros = _run(
        tool,
        joints=("elbow_left",),
        confirm_motion=True,
        step_deg=2.0,
        tolerance_deg=2.0,
    )

    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert outcome.report["blocked"]["code"] == "step_too_small"
    assert ros.moves == []
    assert api.calls == []


# --- step mode ---------------------------------------------------------------


def test_step_mode_moves_out_and_back_and_never_verifies(tool):
    ros = _FakeRos({"elbow_left": 0.9})

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left",),
        mode="step",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert [key for key, _ in ros.moves] == ["elbow_left", "elbow_left"]
    assert ros.moves[0][1] == pytest.approx(0.9 + math.radians(5.0))
    assert ros.moves[1][1] == pytest.approx(0.9)
    # A step is not a verification, however well it went.
    assert api.verified_keys() == []
    entry = outcome.report["joints"][0]
    assert entry["pass"] is True
    # The verdict is exactly what it was: a step neither sets nor clears it.
    assert entry["verifiedBefore"] is True
    assert entry["verifiedAfter"] is True
    assert entry["verificationRequested"] is False
    assert entry["checks"] == {}
    assert entry["returnedToStart"] is True
    assert [step["name"] for step in entry["steps"]] == ["step_positive", "return"]
    assert all(step["passed"] for step in entry["steps"])


def test_step_mode_reports_the_error_of_every_measurement(tool):
    ros = _FakeRos({"elbow_left": 0.9})

    outcome, _, ros = _run(tool, ros=ros, joints=("elbow_left",), confirm_motion=True)

    first = outcome.report["joints"][0]["steps"][0]
    assert first["targetRad"] == pytest.approx(0.987266, abs=1e-6)
    assert first["measuredRad"] == pytest.approx(0.987266, abs=1e-6)
    assert first["errorRad"] == pytest.approx(0.0, abs=1e-6)
    assert first["settled"] is True
    assert first["directionOk"] is True


def test_a_joint_that_does_not_arrive_stops_the_run_without_verifying(tool):
    ros = _FakeRos({"elbow_left": 0.9}, stuck=True)

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    assert len(ros.moves) == 1
    assert api.verified_keys() == []
    entry = outcome.report["joints"][0]
    assert entry["pass"] is False
    # The verdict is untouched: nothing was verified, and nothing was withdrawn.
    assert entry["verifiedBefore"] is True
    assert entry["verifiedAfter"] is True
    assert entry["steps"][0]["settled"] is False
    assert entry["steps"][0]["passed"] is False
    assert "did not reach" in entry["error"]
    assert outcome.report["pass"] is False


def test_a_driver_refusal_is_reported_and_nothing_after_it_is_sent(tool):
    ros = _FakeRos(
        {"elbow_left": 0.9},
        refuse_at=2,
        refusal=lambda: _refusal(tool, "the driver said no", "motion_refused"),
    )

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    assert len(ros.moves) == 2
    assert api.verified_keys() == []
    entry = outcome.report["joints"][0]
    assert entry["pass"] is False
    assert entry["errorCode"] == "motion_refused"
    assert "the driver said no" in entry["error"]
    assert [step["passed"] for step in entry["steps"]] == [True, False]
    # The refused target carries where the joint actually was, not a guess.
    assert entry["steps"][1]["measuredRad"] == pytest.approx(0.9 + math.radians(5.0))


def test_an_unverified_joint_is_warned_about_and_the_driver_decides(tool):
    """The runner does not guess the driver's gate; it records the risk and tries."""
    payload = _payload({**ELBOW, "verified": False})

    outcome, api, ros = _run(
        tool,
        api=_FakeApi(payload=payload),
        ros=_FakeRos(
            {"elbow_left": 0.9},
            refuse_at=1,
            refusal=lambda: _refusal(
                tool,
                "joint 'elbow_left' is not verified; no command is derived from "
                "an uncalibrated joint",
                "motion_refused",
            ),
        ),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    assert [warning["code"] for warning in outcome.report["warnings"]] == [
        "joint_not_verified"
    ]
    assert outcome.report["warnings"][0]["joint"] == "elbow_left"
    assert "unverified" in outcome.report["warnings"][0]["message"]
    # One move was attempted, the driver refused it, nothing else was sent.
    assert len(ros.moves) == 1
    assert api.verified_keys() == []
    entry = outcome.report["joints"][0]
    assert entry["pass"] is False
    assert entry["errorCode"] == "motion_refused"
    assert "not verified" in entry["error"]
    assert entry["verifiedAfter"] is False


def test_a_verified_joint_is_not_warned_about(tool):
    outcome, _, _ = _run(
        tool,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert outcome.report["warnings"] == []


def test_a_report_only_run_does_not_warn_about_motion(tool):
    payload = _payload({**ELBOW, "verified": False})

    outcome, _, ros = _run(tool, api=_FakeApi(payload=payload), joints=("elbow_left",))

    # Nothing was going to move, so there is nothing to warn about.
    assert outcome.exit_code == tool.EXIT_PASS
    assert outcome.report["warnings"] == []
    assert ros.moves == []


def test_no_joint_states_at_all_is_reported_for_every_joint(tool):
    class _SilentRos(_FakeRos):
        def read_positions(self, joints, within_seconds=None):
            raise _refusal(
                tool,
                "/joint_states published nothing: the motors node is not running",
                "joint_states_missing",
            )

    outcome, api, ros = _run(
        tool,
        ros=_SilentRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert outcome.report["blocked"]["code"] == "joint_states_missing"
    assert [joint["errorCode"] for joint in outcome.report["joints"]] == [
        "joint_states_missing"
    ]
    assert ros.moves == []
    assert api.verified_keys() == []


# --- full mode ---------------------------------------------------------------


def test_full_mode_verifies_only_after_every_check_passed(tool):
    outcome, api, ros = _run(
        tool,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
        operator="bench",
        note="after the cable swap",
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert api.verified_keys() == ["elbow_left"]
    body = api.verify_bodies[0]
    assert body["checks"] == {
        "step": True,
        "zero": True,
        "min": True,
        "max": True,
    }
    assert body["operator"] == "bench"
    assert body["note"] == "after the cable swap"
    entry = outcome.report["joints"][0]
    # The joint carried a verdict before the run (the driver would not move it
    # otherwise) and carries one after it: a full run re-records it.
    assert entry["verifiedBefore"] is True
    assert entry["verifiedAfter"] is True
    assert entry["verificationRequested"] is True
    assert entry["checks"] == body["checks"]
    assert entry["returnedToStart"] is True
    assert outcome.report["pass"] is True


def test_a_hand_joint_verifies_with_its_hand_check(tool):
    outcome, api, _ = _run(
        tool,
        ros=_FakeRos({"index_left_stretch": 0.3}),
        joints=("index_left_stretch",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert api.verify_bodies[0]["checks"] == {
        "step": True,
        "zero": True,
        "min": True,
        "max": True,
        "hands": True,
    }


def test_an_unverified_run_leaves_the_joint_unverified(tool):
    """The API's own refusal is reported, never turned into a pass."""
    api = _FakeApi(verify_verified=False)

    outcome, api, _ = _run(
        tool,
        api=api,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    assert api.verified_keys() == ["elbow_left"]
    entry = outcome.report["joints"][0]
    assert entry["pass"] is False
    assert entry["verifiedAfter"] is False
    assert "did not confirm" in entry["verifyError"]
    assert outcome.report["pass"] is False


def test_a_check_that_was_never_observed_is_false(tool):
    _, joints = tool.parse_joint_payload(_payload(FINGER))
    joint = joints[0]

    observed = tool.StepObservation(
        name="step_positive",
        target_rad=0.4,
        checks=("step",),
        clamped=False,
        measured_rad=0.4,
        settled=True,
        passed=True,
    )

    assert tool.checks_from_observations(joint, [observed]) == {
        "step": True,
        "zero": False,
        "min": False,
        "max": False,
        "hands": False,
    }


def test_a_failed_check_keeps_the_rest_of_the_verdict_honest(tool):
    _, joints = tool.parse_joint_payload(_payload(ELBOW))
    joint = joints[0]

    def observed(name, check, passed):
        return tool.StepObservation(
            name=name,
            target_rad=0.0,
            checks=(check,),
            clamped=False,
            measured_rad=0.0,
            error_rad=0.0,
            settled=passed,
            passed=passed,
        )

    observations = [
        observed("step_positive", "step", True),
        observed("zero", "zero", False),
        observed("min", "min", True),
        observed("max", "max", True),
    ]

    # One check failing fails only its own check: the verification the API is asked
    # for then carries a false, and the backend refuses it.
    assert tool.checks_from_observations(joint, observations) == {
        "step": True,
        "zero": False,
        "min": True,
        "max": True,
    }


def test_a_later_passing_move_cannot_overwrite_an_earlier_failure(tool):
    """A hand joint steps twice for `step`: one direction failing fails the check."""
    _, joints = tool.parse_joint_payload(_payload(FINGER))
    joint = joints[0]

    def observed(name, check, passed):
        return tool.StepObservation(
            name=name,
            target_rad=0.0,
            checks=(check,),
            clamped=False,
            measured_rad=0.0,
            error_rad=0.0,
            settled=passed,
            passed=passed,
        )

    observations = [
        observed("step_positive", "step", False),
        observed("step_negative", "step", True),
        observed("zero+min", "zero", True),
        observed("min", "min", True),
        observed("max", "max", True),
        observed("max", "hands", True),
    ]

    checks = tool.checks_from_observations(joint, observations)

    assert checks["step"] is False
    assert checks["zero"] is True
    assert checks["hands"] is True


# --- the joint state and the cross-check -------------------------------------


def test_a_joint_missing_from_joint_states_blocks_the_run_before_any_move(tool):
    ros = _FakeRos({"elbow_left": 0.9})

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left", "index_left_stretch"),
        mode="full",
        confirm_motion=True,
    )

    # One joint the bus does not report stops the whole run before the first
    # command: moving the other one first would hide the problem behind a move.
    assert outcome.exit_code == tool.EXIT_BLOCKED
    assert ros.moves == []
    assert api.verified_keys() == []
    assert outcome.report["blocked"]["code"] == "joint_states_missing"
    assert "index_left_stretch" in outcome.report["blocked"]["message"]
    assert "dof_index_left_stretch" in outcome.report["blocked"]["message"]
    assert [joint["pass"] for joint in outcome.report["joints"]] == [False, False]
    assert all(
        joint["errorCode"] == "joint_states_missing"
        for joint in outcome.report["joints"]
    )


def test_the_cross_check_is_recorded_and_is_not_a_verdict(tool):
    # 1000 centidegrees is 10 deg, nowhere near the 0.9 rad start: a comparison
    # against the joint range would fail, and the runner must not do that.
    ros = _FakeRos({"elbow_left": 0.9}, centidegrees={"elbow_left": 1000})

    outcome, api, _ = _run(
        tool,
        ros=ros,
        joints=("elbow_left",),
        confirm_motion=True,
        cross_check=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    cross = outcome.report["joints"][0]["crossCheck"]
    assert cross["performed"] is True
    assert cross["centidegrees"] == 1000
    assert cross["motorRad"] == pytest.approx(math.radians(10.0))
    assert cross["deltaToJointStatesRad"] == pytest.approx(math.radians(10.0) - 0.9)
    assert "not the calibrated joint transform" in cross["note"]


def test_the_cross_check_is_off_unless_asked_for(tool):
    ros = _FakeRos({"elbow_left": 0.9}, centidegrees={"elbow_left": 1000})

    outcome, _, _ = _run(tool, ros=ros, joints=("elbow_left",))

    assert outcome.report["joints"][0]["crossCheck"] == {"performed": False}


def test_a_centidegree_reading_converts_through_the_shared_constant(tool):
    assert tool.centidegrees_to_radians(100) == pytest.approx(math.radians(1.0))
    assert tool.centidegrees_to_radians(-9000) == pytest.approx(-math.pi / 2)


# --- several joints ----------------------------------------------------------


def test_a_failing_joint_stops_the_joints_after_it(tool):
    ros = _FakeRos({"elbow_left": 0.9, "index_left_stretch": 0.3}, stuck=True)

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left", "index_left_stretch"),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    assert len(ros.moves) == 1
    assert api.verified_keys() == []
    elb, finger = outcome.report["joints"]
    assert elb["key"] == "elbow_left"
    assert elb["pass"] is False
    assert finger["key"] == "index_left_stretch"
    assert finger["pass"] is False
    assert finger["steps"] == []
    assert "not attempted" in finger["error"]
    assert outcome.report["blocked"]["code"] == "joint_failed"


def test_both_joints_are_accepted_in_one_passing_run(tool):
    ros = _FakeRos({"elbow_left": 0.9, "index_left_stretch": 0.3})

    outcome, api, ros = _run(
        tool,
        ros=ros,
        joints=("elbow_left", "index_left_stretch"),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert api.verified_keys() == ["elbow_left", "index_left_stretch"]
    assert [joint["pass"] for joint in outcome.report["joints"]] == [True, True]
    assert outcome.report["blocked"] is None


# --- the API side ------------------------------------------------------------


class _FakeResponse:
    def __init__(self, body: str) -> None:
        self._body = body.encode("utf-8")

    def read(self) -> bytes:
        return self._body

    def close(self) -> None:
        return None

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        return False


def test_the_api_client_asks_the_preflight_and_the_joints(tool, monkeypatch):
    seen: list[str] = []

    def _urlopen(request, timeout=None):
        seen.append(request.full_url)
        if request.full_url.endswith("/bricklet/preflight"):
            return _FakeResponse(json.dumps({"ok": True, "issues": []}))
        return _FakeResponse(json.dumps(_payload(ELBOW)))

    monkeypatch.setattr(tool, "urlopen", _urlopen)
    api = tool.HttpApi("http://api.test/")

    assert api.preflight()["ok"] is True
    assert api.joints()["variant"] == "pib5edu"
    assert seen == [
        "http://api.test/bricklet/preflight",
        "http://api.test/joints",
    ]


def test_the_verify_call_sends_only_the_checks_and_the_record(tool, monkeypatch):
    captured: dict = {}

    def _urlopen(request, timeout=None):
        captured["url"] = request.full_url
        captured["method"] = request.get_method()
        captured["body"] = json.loads(request.data.decode("utf-8"))
        captured["headers"] = dict(request.header_items())
        return _FakeResponse(json.dumps({"key": "elbow_left", "verified": True}))

    monkeypatch.setattr(tool, "urlopen", _urlopen)

    answer = tool.HttpApi("http://api.test").verify(
        "elbow_left",
        {"step": True, "zero": True, "min": True, "max": True},
        operator="bench",
        note="run 1",
    )

    assert answer == {"key": "elbow_left", "verified": True}
    assert captured["url"] == "http://api.test/joints/elbow_left/verify"
    assert captured["method"] == "POST"
    assert captured["body"] == {
        "checks": {"step": True, "zero": True, "min": True, "max": True},
        "operator": "bench",
        "note": "run 1",
    }
    assert captured["headers"]["Content-type"] == "application/json"


def test_an_unreachable_api_is_a_named_refusal(tool, monkeypatch):
    from urllib.error import URLError

    def _unreachable(request, timeout=None):
        raise URLError("Connection refused")

    monkeypatch.setattr(tool, "urlopen", _unreachable)

    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.HttpApi("http://api.test").preflight()

    assert error.value.code == "api_unreachable"
    assert "unreachable" in str(error.value).lower()


def test_an_http_error_keeps_the_servers_reason(tool, monkeypatch):
    from urllib.error import HTTPError

    def _not_found(request, timeout=None):
        raise HTTPError(
            request.full_url, 404, "NOT FOUND", {}, _FakeResponse('{"error": "nope"}')
        )

    monkeypatch.setattr(tool, "urlopen", _not_found)

    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.HttpApi("http://api.test").verify("elbow_left", {"step": True})

    assert error.value.code == "api_error"
    assert "404" in str(error.value)
    assert "nope" in str(error.value)


def test_a_preflight_that_is_not_an_object_is_refused(tool, monkeypatch):
    monkeypatch.setattr(
        tool, "urlopen", lambda request, timeout=None: _FakeResponse("[1, 2]")
    )

    with pytest.raises(tool.AcceptanceRefused) as error:
        tool.HttpApi("http://api.test").preflight()

    assert error.value.code == "preflight_invalid"


def test_a_verify_that_cannot_be_sent_leaves_the_verdict_as_it_was(tool):
    class _VerifyDown(_FakeApi):
        def verify(self, key, checks, *, operator=None, note=None):
            raise _refusal(
                tool, "POST /joints/elbow_left/verify is unreachable", "api_unreachable"
            )

    outcome, api, ros = _run(
        tool,
        api=_VerifyDown(),
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_FAIL
    entry = outcome.report["joints"][0]
    assert entry["pass"] is False
    # The joint keeps the verdict it had; nothing was recorded and nothing cleared.
    assert entry["verifiedBefore"] is True
    assert entry["verifiedAfter"] is True
    assert "unreachable" in entry["verifyError"]
    assert outcome.report["pass"] is False


def test_a_transient_joint_states_miss_does_not_fail_a_joint_that_moved(tool):
    """One missed message inside the settle window is not a verdict."""

    class _Flaky(_FakeRos):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.failures = 1

        def read_positions(self, joints, within_seconds=None):
            if self.failures and within_seconds is not None:
                self.failures -= 1
                raise _refusal(
                    tool,
                    "/joint_states published nothing within 0.5 s",
                    "joint_states_missing",
                )
            return super().read_positions(joints, within_seconds=within_seconds)

    outcome, api, ros = _run(
        tool,
        ros=_Flaky({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    assert outcome.exit_code == tool.EXIT_PASS
    assert api.verified_keys() == ["elbow_left"]
    assert all(step["passed"] for step in outcome.report["joints"][0]["steps"])


# --- the report --------------------------------------------------------------


def test_the_report_carries_what_an_operator_has_to_write_down(tool):
    outcome, _, _ = _run(
        tool,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
        note="bench 3",
    )

    report = outcome.report
    assert set(report) == {
        "schemaVersion",
        "tool",
        "timestamp",
        "api",
        "mode",
        "motionRequested",
        "motionPerformed",
        "operator",
        "note",
        "variant",
        "preflight",
        "warnings",
        "joints",
        "blocked",
        "pass",
        "exitCode",
    }
    assert report["schemaVersion"] == tool.REPORT_SCHEMA_VERSION
    assert report["tool"] == "joint_acceptance"
    assert report["timestamp"] == "2026-12-14T16:00:00+00:00"
    assert report["api"] == "http://flask-app:5000"
    assert report["mode"] == "full"
    assert report["note"] == "bench 3"
    assert report["exitCode"] == tool.EXIT_PASS

    entry = report["joints"][0]
    assert set(entry) == {
        "key",
        "urdfJoint",
        "handJoint",
        "limitsRad",
        "requiredChecks",
        "verifiedBefore",
        "verifiedAfter",
        "startRad",
        "mode",
        "plannedTargets",
        "steps",
        "checks",
        "endRad",
        "returnedToStart",
        "crossCheck",
        "pass",
        "error",
        "errorCode",
        "verifyError",
        "verificationRequested",
    }
    assert entry["limitsRad"] == {
        "min": 0.0,
        "zero": 0.7854,
        "max": 2.35619,
    }
    # What the run was going to do with the verdict is on the entry itself, so a
    # reader of one joint does not have to combine mode and motionRequested.
    assert entry["verificationRequested"] is True
    assert entry["startRad"] == 0.9
    assert [target["name"] for target in entry["plannedTargets"]] == [
        "step_positive",
        "zero",
        "min",
        "max",
        "return",
    ]
    assert set(entry["steps"][0]) == {
        "name",
        "targetRad",
        "checks",
        "clamped",
        "measuredRad",
        "errorRad",
        "settled",
        "directionOk",
        "passed",
        "error",
    }


def test_the_report_is_json_and_written_atomically(tool, tmp_path):
    outcome, _, _ = _run(tool, joints=("elbow_left",))
    target = tmp_path / "reports" / "elbow.json"

    written = tool.write_report(outcome.report, target)

    assert written == target
    assert json.loads(target.read_text(encoding="utf-8")) == outcome.report
    assert list(target.parent.iterdir()) == [target]


def test_the_summary_names_the_verdict_and_every_joint(tool):
    outcome, _, _ = _run(
        tool,
        ros=_FakeRos({"elbow_left": 0.9}),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
    )

    text = "\n".join(tool.format_summary(outcome.report))

    assert "preflight: ok" in text
    assert "variant: pib5edu" in text
    assert "mode: full" in text
    assert "motion: yes" in text
    assert "elbow_left: start 0.9000 rad" in text
    assert "step=true" in text
    assert "result: PASS" in text


def test_the_summary_of_a_joint_that_was_never_measured_says_so(tool):
    outcome, _, _ = _run(
        tool,
        api=_FakeApi(payload=_payload({**ELBOW, "verified": False})),
        joints=("elbow_left",),
        mode="full",
        confirm_motion=True,
        ros_factory=lambda: _FakeRos({}),
    )

    text = "\n".join(tool.format_summary(outcome.report))

    assert "elbow_left: start not measured" in text
    assert "None rad" not in text


def test_the_summary_of_a_blocked_run_says_why(tool):
    outcome, _, _ = _run(
        tool,
        api=_FakeApi(preflight_ok=False),
        joints=("elbow_left",),
        confirm_motion=True,
    )

    text = "\n".join(tool.format_summary(outcome.report))

    assert "preflight: not ok" in text
    assert "blocked [preflight_not_ok]" in text
    assert "result: FAIL" in text


# --- the command line --------------------------------------------------------


def test_the_api_default_comes_from_the_environment(tool, monkeypatch):
    monkeypatch.delenv(tool.API_BASE_URL_ENV, raising=False)
    assert tool.options_from_args([]).api_base_url == "http://flask-app:5000"

    monkeypatch.setenv(tool.API_BASE_URL_ENV, "http://flask.test:5000")
    assert tool.options_from_args([]).api_base_url == "http://flask.test:5000"
    assert (
        tool.options_from_args(["--api", "http://other.test"]).api_base_url
        == "http://other.test"
    )


def test_the_defaults_are_report_only(tool):
    options = tool.options_from_args([])

    assert options.mode == "step"
    assert options.confirm_motion is False
    assert options.dry_run is False
    assert options.motion_requested is False
    assert options.joints == ()


def test_repeated_joint_flags_are_kept_in_order(tool):
    options = tool.options_from_args(["--joint", "elbow_left", "--joint", "wrist_left"])

    assert options.joints == ("elbow_left", "wrist_left")


def test_the_command_line_prints_the_summary_and_writes_the_report(
    tool, monkeypatch, tmp_path, capsys
):
    api = _FakeApi()
    ros = _FakeRos({"elbow_left": 0.9})
    monkeypatch.setattr(tool, "HttpApi", lambda base_url: api)
    monkeypatch.setattr(tool, "RclpyBridge", lambda **kwargs: ros)
    report_path = tmp_path / "acceptance.json"

    code = tool.main(
        ["--joint", "elbow_left", "--mode", "full", "--confirm-motion"]
        + ["--report", str(report_path)]
    )

    assert code == tool.EXIT_PASS
    output = capsys.readouterr().out
    assert "result: PASS" in output
    assert f"report: {report_path}" in output
    assert json.loads(report_path.read_text(encoding="utf-8"))["pass"] is True
    assert ros.closed is True


def test_the_command_line_returns_the_blocked_code(tool, monkeypatch, capsys):
    monkeypatch.setattr(tool, "HttpApi", lambda base_url: _FakeApi(preflight_ok=False))

    def _must_not_be_called(**kwargs):
        raise AssertionError("no ROS session may be opened while the preflight is red")

    monkeypatch.setattr(tool, "RclpyBridge", _must_not_be_called)

    assert tool.main(["--joint", "elbow_left", "--confirm-motion"]) == tool.EXIT_BLOCKED
    assert "result: FAIL" in capsys.readouterr().out


def test_the_command_line_reports_a_broken_environment(tool, monkeypatch, capsys):
    class _BrokenApi:
        def preflight(self):
            raise OSError("the socket layer went away")

        def joints(self):  # pragma: no cover - never reached
            raise AssertionError("unreachable")

        def verify(self, *args, **kwargs):  # pragma: no cover - never reached
            raise AssertionError("unreachable")

    monkeypatch.setattr(tool, "HttpApi", lambda base_url: _BrokenApi())
    monkeypatch.setattr(tool, "RclpyBridge", lambda **kwargs: _FakeRos({}))

    assert tool.main(["--joint", "elbow_left"]) == tool.EXIT_ERROR
    assert "OSError" in capsys.readouterr().err

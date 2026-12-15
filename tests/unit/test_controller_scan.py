"""Unit tests for controller_scan helpers (no ROS runtime required)."""

from __future__ import annotations

import sys
from pathlib import Path
from unittest import mock

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
MOTORS_PKG_DIR = REPO_ROOT / "ros_packages" / "motors"
API_CLIENT_DIR = REPO_ROOT / "pib_api" / "client"
PIB_MOTORS_DIR = MOTORS_PKG_DIR / "pib_motors"

for path in (
    str(API_CLIENT_DIR),
    str(MOTORS_PKG_DIR),
    str(PIB_MOTORS_DIR),
):
    if path not in sys.path:
        sys.path.insert(0, path)

from motors import controller_scan  # noqa: E402


def _controller_two_motors_payload():
    channels = [16, 17, 18, 19, 20]
    return {
        "motors": [
            {
                "name": f"motor_{ch}",
                "channel": ch,
                "controller": {"kind": "feetech_st_serial", "number": 2},
            }
            for ch in channels
        ]
    }


def test_expected_servo_ids_from_motor_api(monkeypatch):
    monkeypatch.setattr(
        controller_scan.motor_client,
        "get_all_motors",
        lambda: (True, _controller_two_motors_payload()),
    )
    assert controller_scan._expected_servo_ids() == {2: [16, 17, 18, 19, 20]}


def test_expected_servo_ids_empty_when_api_fails(monkeypatch):
    monkeypatch.setattr(
        controller_scan.motor_client,
        "get_all_motors",
        lambda: (False, None),
    )
    assert controller_scan._expected_servo_ids() == {}


def test_build_detected_assignments_picks_best_controller():
    serials = ["ADAPTER_A"]
    expected = {1: [1, 2], 2: [16, 17, 18]}
    counts = {1: 1, 2: 3}

    def fake_count(_serial, _expected):
        return counts

    assignments = controller_scan.build_detected_assignments(
        serials, expected, count_matches_fn=fake_count
    )
    assert assignments == [
        {
            "serial": "ADAPTER_A",
            "controllerNumber": 2,
            "matchCount": 3,
            "expectedCount": 3,
        }
    ]


def test_build_detected_assignments_no_controller_below_min_match():
    assignments = controller_scan.build_detected_assignments(
        ["ADAPTER_A"],
        {1: [1, 2]},
        count_matches_fn=lambda _s, _e: {1: 0},
    )
    assert assignments[0]["controllerNumber"] is None
    assert assignments[0]["matchCount"] == 0
    assert assignments[0]["expectedCount"] == 0


def test_count_matches_takes_the_port_per_probe() -> None:
    """Holding the port across all probes blocked the sweep for about a second.

    Each probe must be its own port acquisition, so an adapter is never held longer than
    one response timeout - a servo that is not on this adapter costs exactly that.
    """
    acquisitions: list[str] = []

    class _Access:
        def __init__(self, _ph, _lock) -> None:
            pass

        def __enter__(self) -> None:
            acquisitions.append("enter")

        def __exit__(self, *_args) -> None:
            acquisitions.append("exit")

    class _Pk:
        def ReadPosSpeed(self, servo_id: int):
            return (0, 0, 0, 0) if servo_id == 16 else (-1, 0, 1, "no answer")

    with mock.patch.object(
        controller_scan, "_get_or_open_port", return_value=(None, _Pk(), None)
    ):
        with mock.patch.object(controller_scan, "_BusAccess", _Access):
            counts = controller_scan._count_matches("test-serial", {2: [16, 17, 18]})

    assert counts == {2: 1}
    assert acquisitions == ["enter", "exit"] * 3, acquisitions


def test_present_servos_give_the_match_counts_without_a_scan() -> None:
    """The periodic picture comes from /joint_states, so it must not touch the bus."""
    expected = {1: [1, 2, 3], 2: [16, 17]}
    with mock.patch.object(controller_scan, "_count_matches") as count_matches:
        assignments = controller_scan.assignments_from_present_servos(
            ["serial-a", "serial-b"],
            expected,
            {"serial-a": 1, "serial-b": 2},
            {1, 2, 16},
        )
    count_matches.assert_not_called()
    assert assignments == [
        {
            "serial": "serial-a",
            "controllerNumber": 1,
            "matchCount": 2,
            "expectedCount": 3,
        },
        {
            "serial": "serial-b",
            "controllerNumber": 2,
            "matchCount": 1,
            "expectedCount": 2,
        },
    ]


def test_unassigned_adapter_is_reported_as_unassigned() -> None:
    """No stored address and several controllers: do not guess, report None."""
    expected = {1: [1, 2], 2: [16, 17]}
    assignments = controller_scan.assignments_from_present_servos(
        ["serial-x"], expected, {}, {1, 16}
    )
    assert assignments[0]["controllerNumber"] is None
    assert assignments[0]["matchCount"] == 0
    assert assignments[0]["expectedCount"] == 0


def test_motor_names_are_mapped_to_channels() -> None:
    """Regression: /joint_states publishes motor names, channels are integers.

    Feeding the names straight into the membership test made every matchCount zero, which
    the UI then showed as an unassigned controller with expectedCount 0.
    """
    payload = {
        "motors": [
            {
                "name": "turn_head_motor",
                "channel": 51,
                "controller": {"kind": "feetech_st_serial", "number": 1},
            },
            {
                "name": "mcp_joint",
                "channel": 19,
                "controller": {"kind": "feetech_st_serial", "number": 2},
            },
            {
                "name": "not_a_servo",
                "channel": 3,
                "controller": {"kind": "tinkerforge_bricklet", "number": 5},
            },
        ]
    }
    with mock.patch.object(
        controller_scan.motor_client, "get_all_motors", return_value=(True, payload)
    ):
        mapping = controller_scan._servo_channel_by_motor_name()
    assert mapping == {"turn_head_motor": 51, "mcp_joint": 19}

    present = controller_scan.present_channels_from_names(
        ["turn_head_motor", "unbekannt"], mapping
    )
    assert present == {51}
    assignments = controller_scan.assignments_from_present_servos(
        ["serial-a"], {1: [51, 21]}, {"serial-a": 1}, present
    )
    assert assignments[0]["matchCount"] == 1
    assert assignments[0]["expectedCount"] == 2


def test_load_startup_configuration_recovers_after_initial_api_failure() -> None:
    """PR-2198: when Flask is not ready on the first startup attempt, subsequent
    calls to load_startup_configuration() succeed and return the motor/controller maps.
    """
    attempts = [0]

    def flaky_expected():
        attempts[0] += 1
        return {} if attempts[0] < 3 else {1: [51, 21]}

    def flaky_names():
        return {} if attempts[0] < 3 else {"turn_head_motor": 51}

    def flaky_serials():
        return {} if attempts[0] < 3 else {"serial-a": 1}

    first = controller_scan.load_startup_configuration(
        expected_fn=flaky_expected,
        name_to_channel_fn=flaky_names,
        by_serial_fn=flaky_serials,
    )
    second = controller_scan.load_startup_configuration(
        expected_fn=flaky_expected,
        name_to_channel_fn=flaky_names,
        by_serial_fn=flaky_serials,
    )
    third = controller_scan.load_startup_configuration(
        expected_fn=flaky_expected,
        name_to_channel_fn=flaky_names,
        by_serial_fn=flaky_serials,
    )

    assert first == ({}, {}, {})
    assert second == ({}, {}, {})
    assert third == ({1: [51, 21]}, {"turn_head_motor": 51}, {"serial-a": 1})


def _tinkerforge_only_payload(count: int = 26):
    """pib5edu: a full motor list without a single serial servo."""
    return {
        "motors": [
            {
                "name": f"bricklet_motor_{index}",
                "channel": index,
                "controller": {"kind": "tinkerforge_bricklet", "number": index},
            }
            for index in range(count)
        ]
    }


def test_fetch_startup_configuration_accepts_tinkerforge_only_robot() -> None:
    """PR-2397: HTTP 200 with 0 serial motors is a final answer, not a cold start.

    Treating the empty mappings as "API not ready" retried for 60 s and logged 30
    warnings on every boot of a Tinkerforge-only pib5edu.
    """
    with (
        mock.patch.object(
            controller_scan.motor_client,
            "get_all_motors",
            return_value=(True, _tinkerforge_only_payload()),
        ),
        mock.patch.object(
            controller_scan.controller_client,
            "get_all_controllers",
            return_value=(True, {"controllers": []}),
        ),
    ):
        result = controller_scan.fetch_startup_configuration()
    assert result == (True, {}, {}, {})


def test_fetch_startup_configuration_reports_api_failure() -> None:
    with (
        mock.patch.object(
            controller_scan.motor_client, "get_all_motors", return_value=(False, None)
        ),
        mock.patch.object(
            controller_scan.controller_client,
            "get_all_controllers",
            return_value=(False, None),
        ),
    ):
        result = controller_scan.fetch_startup_configuration()
    assert result == (False, {}, {}, {})


def test_fetch_startup_configuration_survives_failed_controller_request() -> None:
    """The motor list already answered, so the API is up: keep it, drop by_serial."""
    with (
        mock.patch.object(
            controller_scan.motor_client,
            "get_all_motors",
            return_value=(True, _controller_two_motors_payload()),
        ),
        mock.patch.object(
            controller_scan.controller_client,
            "get_all_controllers",
            return_value=(False, None),
        ),
    ):
        api_ok, expected, name_to_channel, by_serial = (
            controller_scan.fetch_startup_configuration()
        )
    assert api_ok is True
    assert expected == {2: [16, 17, 18, 19, 20]}
    assert name_to_channel == {f"motor_{ch}": ch for ch in (16, 17, 18, 19, 20)}
    assert by_serial == {}


@pytest.fixture
def ros_controller_scan():
    """Reload controller_scan with a stub rclpy, so ControllerScan is defined.

    The unit environment has no rclpy, so the node class sits behind
    ``if rclpy is not None`` and does not exist otherwise. The module object is
    reloaded in place and restored to the ROS-free state afterwards.
    """
    import importlib
    import types

    rclpy_stub = types.ModuleType("rclpy")
    node_stub = types.ModuleType("rclpy.node")

    class _StubNode:
        def __init__(self, *args, **kwargs) -> None:
            pass

    node_stub.Node = _StubNode
    rclpy_stub.node = node_stub
    saved = {name: sys.modules.get(name) for name in ("rclpy", "rclpy.node")}
    sys.modules["rclpy"] = rclpy_stub
    sys.modules["rclpy.node"] = node_stub
    try:
        yield importlib.reload(controller_scan)
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
        importlib.reload(controller_scan)


def _startup_scan_node(module):
    """A ControllerScan with its state set up, without running Node.__init__."""
    node = object.__new__(module.ControllerScan)
    node._startup_attempts = 0
    node._startup_completed = False
    node._startup_timer = "initial-timer"
    node._expected = {}
    node._name_to_channel = {}
    node._by_serial = {}
    node._serials = []
    node._last_report = []
    node._last_report_at = 0.0
    node._last_evaluation = 0.0
    logger = mock.MagicMock()
    node.get_logger = lambda: logger
    node.create_timer = mock.MagicMock(return_value="retry-timer")
    node.destroy_timer = mock.MagicMock()
    node._report = mock.MagicMock()
    return node, logger


def test_startup_scan_completes_on_first_attempt_for_tinkerforge_only_robot(
    ros_controller_scan,
) -> None:
    """PR-2397: no retry timer, no warning, and no API polling at 10 Hz afterwards."""
    module = ros_controller_scan
    node, logger = _startup_scan_node(module)
    get_all_motors = mock.Mock(return_value=(True, _tinkerforge_only_payload()))
    with (
        mock.patch.object(module.motor_client, "get_all_motors", get_all_motors),
        mock.patch.object(
            module.controller_client,
            "get_all_controllers",
            return_value=(True, {"controllers": []}),
        ),
        mock.patch.object(module, "_detected_serials", return_value=[]),
    ):
        node._startup_scan()

        assert node._startup_attempts == 1
        assert node.create_timer.call_count == 0
        assert logger.warning.call_count == 0
        assert logger.info.call_count == 1
        assert node._startup_completed is False
        node._report.assert_called_once_with([])

        # /joint_states runs at 10 Hz; with no serial servos it must stay a no-op
        # instead of re-querying the API, which is why _startup_completed stays False.
        node._on_joint_states(mock.MagicMock())
        assert get_all_motors.call_count == 1


def test_startup_scan_retries_while_the_api_is_unreachable(ros_controller_scan) -> None:
    module = ros_controller_scan
    node, logger = _startup_scan_node(module)
    with (
        mock.patch.object(
            module.motor_client, "get_all_motors", return_value=(False, None)
        ),
        mock.patch.object(
            module.controller_client, "get_all_controllers", return_value=(False, None)
        ),
        mock.patch.object(module, "_detected_serials", return_value=[]),
    ):
        node._startup_scan()

    assert node._startup_attempts == 1
    assert node.create_timer.call_count == 1
    assert node.create_timer.call_args.args == (
        module._STARTUP_RETRY_DELAY_SEC,
        node._startup_scan,
    )
    assert node.destroy_timer.call_count == 1
    assert logger.warning.call_count == 1
    assert node._startup_completed is False
    node._report.assert_not_called()

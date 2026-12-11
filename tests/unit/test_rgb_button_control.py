from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest


class FakeTimer:
    def __init__(self, period, callback):
        self.period = period
        self.callback = callback
        self.destroyed = False

    def fire(self):
        # Deliberately allow an already-queued callback after destroy_timer.
        self.callback()


class FakeFuture:
    def __init__(self, response):
        self._response = response
        self._callback = None

    def add_done_callback(self, callback):
        self._callback = callback

    def result(self):
        return self._response

    def complete(self):
        self._callback(self)


def _module(monkeypatch, name, **attrs):
    module = types.ModuleType(name)
    module.__path__ = []
    for key, value in attrs.items():
        setattr(module, key, value)
    monkeypatch.setitem(sys.modules, name, module)
    return module


@pytest.fixture
def controller_factory(monkeypatch):
    class Node:
        pass

    class Request:
        pass

    _module(monkeypatch, "rclpy")
    _module(monkeypatch, "rclpy.node", Node=Node)
    _module(monkeypatch, "rclpy.client", Client=object)
    _module(monkeypatch, "rclpy.task", Future=object)

    class BrickletRGBLEDButton:
        CALLBACK_BUTTON_STATE_CHANGED = 1
        BUTTON_STATE_PRESSED = 1

    _module(monkeypatch, "tinkerforge")
    _module(
        monkeypatch,
        "tinkerforge.bricklet_rgb_led_button",
        BrickletRGBLEDButton=BrickletRGBLEDButton,
    )
    _module(monkeypatch, "pib_motors")
    _module(
        monkeypatch,
        "pib_motors.bricklet",
        uid_to_rgb_led_bricklet={},
    )
    _module(monkeypatch, "datatypes")
    _module(
        monkeypatch,
        "datatypes.srv",
        ProxyRunProgramStart=SimpleNamespace(Request=Request),
        ProxyRunProgramStop=SimpleNamespace(Request=Request),
    )
    _module(
        monkeypatch,
        "datatypes.msg",
        ProxyRunProgramResult=object,
        ButtonColor=object,
    )
    # PR-1439 adds this runtime import to the production module; keep the
    # isolated unit test independent of a ROS installation.
    _module(monkeypatch, "std_srvs")
    _module(monkeypatch, "std_srvs.srv", Empty=object)

    assignments = {"uid-a": "program-a", "uid-b": "program-b"}
    api_client = SimpleNamespace(
        get_button_programs=lambda: (
            True,
            {
                "buttonPrograms": [
                    {"brickletUid": uid, "programNumber": program}
                    for uid, program in assignments.items()
                ]
            },
        )
    )
    _module(monkeypatch, "pib_api_client", button_programs_client=api_client)
    _module(monkeypatch, "button_service")
    _module(
        monkeypatch,
        "button_service.srv",
        SetButtonManualOverride=object,
    )

    source = (
        Path(__file__).resolve().parents[2]
        / "ros_packages"
        / "motors"
        / "motors"
        / "rgb_button_control.py"
    )
    spec = importlib.util.spec_from_file_location(
        "rgb_button_control_under_test", source
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def make_controller():
        controller = module.RGBButtonControl.__new__(module.RGBButtonControl)
        colors = {}
        timers = []
        controller.rgb_led_bricklets = {"uid-a": object(), "uid-b": object()}
        controller.goal_to_uid = {}
        controller.starting_uids = set()
        controller.error_timers = {}
        controller.sticky_colors = {}
        controller.uid_to_program = {}
        controller.start_program_client = SimpleNamespace(
            call_async=lambda request: FakeFuture(None)
        )
        controller.get_logger = lambda: SimpleNamespace(
            info=lambda *args: None,
            warning=lambda *args: None,
            error=lambda *args: None,
        )
        controller.set_button_color = lambda uid, r, g, b: colors.__setitem__(
            uid, (r, g, b)
        )

        def create_timer(period, callback):
            timer = FakeTimer(period, callback)
            timers.append(timer)
            return timer

        controller.create_timer = create_timer
        controller.destroy_timer = lambda timer: setattr(timer, "destroyed", True)
        return controller, colors, timers

    return module, make_controller, assignments


def _fail(controller, uid, goal_id):
    controller.goal_to_uid[goal_id] = uid
    controller.program_result_callback(
        SimpleNamespace(proxy_goal_id=goal_id, exit_code=2)
    )


@pytest.mark.parametrize(
    ("assignment", "sticky_color", "expected_idle"),
    [
        (True, None, (0, 0, 255)),
        (False, None, (0, 0, 0)),
        (True, (32, 64, 96), (32, 64, 96)),
    ],
)
def test_assignment_refresh_preserves_red_until_error_timer_expires(
    controller_factory, assignment, sticky_color, expected_idle
):
    module, make_controller, assignments = controller_factory
    controller, colors, timers = make_controller()
    if not assignment:
        assignments.pop("uid-a")
    if sticky_color:
        controller.sticky_colors["uid-a"] = sticky_color

    _fail(controller, "uid-a", "goal-a")
    assert colors["uid-a"] == module.RED_COLOR

    controller.update_button_colors()
    assert colors["uid-a"] == module.RED_COLOR
    assert len(timers) == 1
    assert timers[0].period == module.ERROR_COLOR_DURATION_SECONDS

    timers[0].fire()
    assert colors["uid-a"] == expected_idle


def test_repeated_failure_replaces_timer_and_stale_callback_cannot_clear_red(
    controller_factory,
):
    module, make_controller, _ = controller_factory
    controller, colors, timers = make_controller()

    _fail(controller, "uid-a", "first-goal")
    first_timer = timers[-1]
    _fail(controller, "uid-a", "second-goal")
    second_timer = timers[-1]

    assert first_timer.destroyed
    assert second_timer is not first_timer
    first_timer.fire()
    assert colors["uid-a"] == module.RED_COLOR

    second_timer.fire()
    assert colors["uid-a"] == module.BLUE_COLOR


def test_error_timers_for_different_buttons_are_independent(controller_factory):
    module, make_controller, _ = controller_factory
    controller, colors, timers = make_controller()

    _fail(controller, "uid-a", "goal-a")
    _fail(controller, "uid-b", "goal-b")

    timers[0].fire()
    assert colors["uid-a"] == module.BLUE_COLOR
    assert colors["uid-b"] == module.RED_COLOR

    timers[1].fire()
    assert colors["uid-b"] == module.BLUE_COLOR


def test_refresh_preserves_green_while_program_start_response_is_pending(
    controller_factory,
):
    module, make_controller, _ = controller_factory
    controller, colors, _ = make_controller()
    future = FakeFuture(SimpleNamespace(proxy_goal_id="goal-a"))
    controller.start_program_client = SimpleNamespace(
        call_async=lambda request: future
    )

    controller.start_program("program-a", "uid-a")
    assert colors["uid-a"] == module.GREEN_COLOR

    controller.update_button_colors()
    assert colors["uid-a"] == module.GREEN_COLOR

    future.complete()
    controller.update_button_colors()
    assert colors["uid-a"] == module.GREEN_COLOR


def test_error_on_one_button_does_not_change_other_running_button(controller_factory):
    module, make_controller, _ = controller_factory
    controller, colors, timers = make_controller()
    controller.goal_to_uid["running-goal"] = "uid-b"
    colors["uid-b"] = module.GREEN_COLOR

    _fail(controller, "uid-a", "failed-goal")
    controller.update_button_colors()
    timers[0].fire()

    assert colors["uid-b"] == module.GREEN_COLOR


def test_second_press_does_not_start_duplicate_while_first_is_pending(
    controller_factory,
):
    module, make_controller, _ = controller_factory
    controller, colors, _ = make_controller()
    start_requests = []

    def call_async(request):
        start_requests.append(request)
        return FakeFuture(SimpleNamespace(proxy_goal_id="goal-a"))

    controller.start_program_client = SimpleNamespace(call_async=call_async)

    controller.on_button_state_changed(
        "uid-a", module.BrickletRGBLEDButton.BUTTON_STATE_PRESSED
    )
    controller.on_button_state_changed(
        "uid-a", module.BrickletRGBLEDButton.BUTTON_STATE_PRESSED
    )

    assert len(start_requests) == 1
    assert controller.starting_uids == {"uid-a"}
    assert colors["uid-a"] == module.GREEN_COLOR

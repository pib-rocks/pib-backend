"""Unit tests for the read-only bricklet preflight (PR-2408).

The enumeration connection is a stub. Nothing here talks to brickd, writes a
controller row or moves a motor.
"""

import importlib
import importlib.util
import json
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest
from sqlalchemy import event

from app.app import db
from model.controller_model import Controller
from service import bricklet_discovery_service, controller_service
from service import bricklet_preflight_service

REPO_ROOT = Path(__file__).resolve().parents[2]

SERVO = "Servo Bricklet"
RELAY = "Solid State Relay Bricklet"
BUTTON = "RGB LED Button Bricklet"

#: The pib5edu stack measured on 100.75.97.43: four servo bricklets on a-d, the
#: relay on e and three RGB buttons on f-h, under the HAT Brick.
_MEASURED_DEVICES = (
    ("2jtF", "0", "i", 111),
    ("2mg7", "2jtF", "a", 2157),
    ("2mfz", "2jtF", "b", 2157),
    ("2miA", "2jtF", "c", 2157),
    ("2mjg", "2jtF", "d", 2157),
    ("27Ga", "2jtF", "e", 296),
    ("2dt8", "2jtF", "f", 282),
    ("2dsY", "2jtF", "g", 282),
    ("2dsB", "2jtF", "h", 282),
)

_GREEN_UIDS = {
    1: "2mg7",
    2: "2mfz",
    3: "2miA",
    4: "2mjg",
    5: "27Ga",
    6: "2dt8",
    7: "2dsY",
    8: "2dsB",
}


class _StubConnection:
    """Stands in for IPConnection; enumerate() delivers the scripted devices."""

    def __init__(self, devices):
        self._devices = devices
        self.callbacks = {}
        self.enumerate_calls = 0

    def register_callback(self, callback_id, function):
        self.callbacks[callback_id] = function

    def enumerate(self):
        from tinkerforge.ip_connection import IPConnection

        self.enumerate_calls += 1
        callback = self.callbacks.get(IPConnection.CALLBACK_ENUMERATE)
        if callback is None:
            return
        for uid, connected_uid, position, identifier in self._devices:
            callback(
                uid,
                connected_uid,
                position,
                (2, 0, 0),
                (2, 0, 0),
                identifier,
                IPConnection.ENUMERATION_TYPE_CONNECTED,
            )

    def disconnect_link(self):
        from tinkerforge.ip_connection import IPConnection

        callback = self.callbacks[IPConnection.CALLBACK_DISCONNECTED]
        callback(IPConnection.DISCONNECT_REASON_ERROR)


def _ip_connection_stand_in_installed() -> bool:
    module = sys.modules.get("tinkerforge.ip_connection")
    if module is None:
        return False
    if isinstance(getattr(module, "IPConnection", None), Mock):
        return True
    return not hasattr(module, "get_device_display_name")


def _take_tinkerforge_stand_in() -> dict | None:
    if not _ip_connection_stand_in_installed():
        return None
    stolen = {}
    for name in list(sys.modules):
        if name == "tinkerforge" or name.startswith("tinkerforge."):
            stolen[name] = sys.modules.pop(name)
    return stolen


def _restore_tinkerforge_stand_in(stolen: dict) -> None:
    for name in list(sys.modules):
        if name == "tinkerforge" or name.startswith("tinkerforge."):
            sys.modules.pop(name, None)
    sys.modules.update(stolen)


@pytest.fixture(autouse=True)
def _isolated_discovery_state(monkeypatch):
    """A fresh enumeration cache per test, with no settle wait."""
    bricklet_discovery_service._reset_state()
    monkeypatch.setattr(bricklet_discovery_service, "ENUMERATE_DEADLINE_SECONDS", 0.0)
    stolen = _take_tinkerforge_stand_in()
    try:
        importlib.import_module("tinkerforge.ip_connection")
        yield
    finally:
        bricklet_discovery_service._reset_state()
        if stolen is not None:
            _restore_tinkerforge_stand_in(stolen)


def _use_devices(monkeypatch, devices=_MEASURED_DEVICES):
    connection = _StubConnection(devices)
    monkeypatch.setattr(bricklet_discovery_service, "_get_tf_ipcon", lambda: connection)
    return connection


def _configure(app, addresses: dict[int, str | None]) -> None:
    """Store UIDs the operator has entered. Test setup, not the code under test."""
    with app.app_context():
        for number, address in addresses.items():
            Controller.query.filter_by(number=number).one().address = address
        db.session.commit()


def _snapshot_rows(app) -> list[tuple]:
    with app.app_context():
        return [
            (
                row.id,
                row.number,
                row.kind,
                row.device_type,
                row.address,
                row.supply_voltage,
                row.updated_at,
            )
            for row in Controller.query.order_by(Controller.number).all()
        ]


def _get(app):
    with app.test_client() as client:
        response = client.get("/bricklet/preflight")
    return response


def _issues_by_code(body) -> dict[str, list[dict]]:
    grouped: dict[str, list[dict]] = {}
    for issue in body["issues"]:
        grouped.setdefault(issue["code"], []).append(issue)
    return grouped


# --- all green ----------------------------------------------------------------


def test_every_configured_controller_matches_the_measured_stack(app, monkeypatch):
    _configure(app, _GREEN_UIDS)
    _use_devices(monkeypatch)

    response = _get(app)

    assert response.status_code == 200
    body = response.get_json()
    assert body["ok"] is True
    assert body["issues"] == []
    assert sorted(entry["number"] for entry in body["controllers"]) == list(range(1, 9))
    for entry in body["controllers"]:
        assert set(entry) == {
            "number",
            "expectedType",
            "configuredUid",
            "state",
            "connected",
            "candidates",
        }
        assert entry["state"] == "ok"
        assert entry["configuredUid"] == _GREEN_UIDS[entry["number"]]
        assert entry["candidates"] == []
        assert entry["connected"]["uid"] == _GREEN_UIDS[entry["number"]]
    assert body["motorPower"] is None


def test_the_report_matches_by_uid_not_by_port_order(app, monkeypatch):
    """Servo UIDs shuffled against ports: every controller is still ok."""
    _configure(app, _GREEN_UIDS)
    shuffled = (
        ("2jtF", "0", "i", 111),
        ("2mjg", "2jtF", "a", 2157),
        ("2mg7", "2jtF", "b", 2157),
        ("2miA", "2jtF", "d", 2157),
        ("2mfz", "2jtF", "c", 2157),
        ("27Ga", "2jtF", "e", 296),
        ("2dt8", "2jtF", "f", 282),
        ("2dsY", "2jtF", "g", 282),
        ("2dsB", "2jtF", "h", 282),
    )
    _use_devices(monkeypatch, shuffled)

    body = _get(app).get_json()

    assert body["ok"] is True
    ports = {
        entry["number"]: entry["connected"]["port"] for entry in body["controllers"]
    }
    assert ports[1] == "b"
    assert ports[2] == "c"
    assert ports[4] == "a"


# --- the measured .43 case: configured UIDs are empty --------------------------


def test_empty_configured_uids_with_connected_devices_report_candidates(
    app, monkeypatch
):
    """UIDs and addresses are empty, the devices are there - never "ok"."""
    _configure(app, {number: None for number in range(1, 9)})
    _use_devices(monkeypatch)

    response = _get(app)

    assert response.status_code == 200
    body = response.get_json()
    assert body["ok"] is False
    issues = _issues_by_code(body)
    assert len(issues["missing_uid"]) == 8
    assert "ssr_not_connected" in issues

    servos = next(entry for entry in body["controllers"] if entry["number"] == 1)
    assert servos["state"] == "missing_uid"
    assert servos["connected"] is None
    assert {candidate["uid"] for candidate in servos["candidates"]} == {
        "2mg7",
        "2mfz",
        "2miA",
        "2mjg",
    }
    relay = next(entry for entry in body["controllers"] if entry["number"] == 5)
    assert [candidate["uid"] for candidate in relay["candidates"]] == ["27Ga"]
    buttons = next(entry for entry in body["controllers"] if entry["number"] == 6)
    assert {candidate["uid"] for candidate in buttons["candidates"]} == {
        "2dt8",
        "2dsY",
        "2dsB",
    }

    missing = next(issue for issue in issues["missing_uid"] if issue["controller"] == 5)
    assert set(missing) == {"code", "controller", "message"}
    assert "27Ga" in missing["message"]
    assert "candidate" in missing["message"].lower()


def test_a_connected_device_is_not_offered_to_several_controllers(app, monkeypatch):
    """One device, one candidate list: a UID already configured is not re-offered."""
    _configure(app, {number: None for number in range(1, 9)})
    _configure(app, {1: "2mg7"})
    _use_devices(monkeypatch)

    body = _get(app).get_json()

    controller_two = next(
        entry for entry in body["controllers"] if entry["number"] == 2
    )
    assert [candidate["uid"] for candidate in controller_two["candidates"]] == [
        "2mfz",
        "2miA",
        "2mjg",
    ]


# --- configured, but wrong -----------------------------------------------------


def test_a_configured_uid_that_is_not_connected_is_reported(app, monkeypatch):
    _configure(app, {**_GREEN_UIDS, 2: "ZZZZ"})
    _use_devices(monkeypatch)

    body = _get(app).get_json()

    assert body["ok"] is False
    entry = next(item for item in body["controllers"] if item["number"] == 2)
    assert entry["state"] == "not_connected"
    assert entry["configuredUid"] == "ZZZZ"
    assert entry["connected"] is None
    assert entry["candidates"] == []
    issue = _issues_by_code(body)["not_connected"][0]
    assert issue["controller"] == 2
    assert "ZZZZ" in issue["message"]


def test_a_servo_uid_stored_on_the_relay_controller_is_a_type_mismatch(
    app, monkeypatch
):
    """The measured failure that used to surface inside the Tinkerforge constructor."""
    _configure(app, {**_GREEN_UIDS, 5: "2mg7"})
    _use_devices(monkeypatch)

    body = _get(app).get_json()

    assert body["ok"] is False
    entry = next(item for item in body["controllers"] if item["number"] == 5)
    assert entry["state"] == "type_mismatch"
    assert entry["connected"]["name"] == "Servo Bricklet 2.0"
    issue = _issues_by_code(body)["type_mismatch"][0]
    assert issue["controller"] == 5
    assert "Servo Bricklet 2.0" in issue["message"]
    assert RELAY in issue["message"]
    assert [item["code"] for item in body["issues"]].count("ssr_not_connected") == 1


# --- the relay -----------------------------------------------------------------


def test_a_missing_relay_controller_is_its_own_issue(app, monkeypatch):
    """Without an SSR controller the motors never get power."""
    _configure(app, {**_GREEN_UIDS, 5: None})
    with app.app_context():
        # The profile declares controller 5 as the relay; make it a servo row so
        # no controller is configured as the relay at all.
        Controller.query.filter_by(number=5).one().device_type = SERVO
        db.session.commit()
    _use_devices(monkeypatch)

    body = _get(app).get_json()

    assert body["ok"] is False
    issues = _issues_by_code(body)
    assert "missing_ssr" in issues
    assert issues["missing_ssr"][0]["controller"] is None
    assert RELAY in issues["missing_ssr"][0]["message"]


def test_an_absent_relay_device_is_reported_as_not_connected(app, monkeypatch):
    _configure(app, _GREEN_UIDS)
    without_relay = tuple(device for device in _MEASURED_DEVICES if device[3] != 296)
    _use_devices(monkeypatch, without_relay)

    body = _get(app).get_json()

    assert body["ok"] is False
    issues = _issues_by_code(body)
    assert issues["not_connected"][0]["controller"] == 5
    ssr_issue = issues["ssr_not_connected"][0]
    assert ssr_issue["controller"] == 5
    assert "motor power" in ssr_issue["message"]
    assert "27Ga" in ssr_issue["message"]


# --- the daemon is not there ---------------------------------------------------


def test_unreachable_daemon_answers_503_and_never_ok(app, monkeypatch):
    _configure(app, _GREEN_UIDS)
    monkeypatch.setattr(bricklet_discovery_service, "_get_tf_ipcon", lambda: None)

    response = _get(app)

    assert response.status_code == 503
    body = response.get_json()
    assert body.get("ok") is not True
    assert "unreachable" in body["error"].lower()
    assert "controllers" not in body


def test_a_missing_tinkerforge_library_answers_503(app, monkeypatch):
    _configure(app, _GREEN_UIDS)
    monkeypatch.setattr(bricklet_discovery_service, "_get_tf_ipcon", lambda: None)

    def _missing(*_args, **_kwargs):
        raise bricklet_discovery_service.BrickletLibraryMissingError(
            "The optional tinkerforge package is not installed"
        )

    monkeypatch.setattr(bricklet_discovery_service, "_import_ip_connection", _missing)

    response = _get(app)

    assert response.status_code == 503
    body = response.get_json()
    assert body.get("ok") is not True
    assert "tinkerforge" in body["error"].lower()


# --- read-only ----------------------------------------------------------------


def test_the_endpoint_writes_nothing_and_moves_no_motor(app, monkeypatch):
    _configure(app, {**_GREEN_UIDS, 2: "ZZZZ"})
    _use_devices(monkeypatch)
    before = _snapshot_rows(app)

    def _must_not_be_called(*_args, **_kwargs):
        raise AssertionError("preflight must not store a controller address")

    monkeypatch.setattr(
        controller_service, "set_controller_address", _must_not_be_called
    )

    statements: list[str] = []

    def _record(_conn, _cursor, statement, _parameters, _context, _many):
        statements.append(statement.strip().lower())

    with app.app_context():
        engine = db.engine
        event.listen(engine, "before_cursor_execute", _record)

    try:
        response = _get(app)
    finally:
        event.remove(engine, "before_cursor_execute", _record)

    assert response.status_code == 200
    writes = [
        statement
        for statement in statements
        if statement.startswith(("insert", "update", "delete", "alter", "create"))
    ]
    assert writes == []
    assert _snapshot_rows(app) == before


def test_the_static_route_is_not_captured_by_the_number_route(app, monkeypatch):
    _configure(app, _GREEN_UIDS)
    _use_devices(monkeypatch)

    with app.test_client() as client:
        preflight = client.get("/bricklet/preflight")
        numbered = client.get("/bricklet/1")

    assert preflight.status_code == 200
    assert set(preflight.get_json()) == {"ok", "controllers", "issues", "motorPower"}
    assert numbered.status_code == 200
    assert set(numbered.get_json()) == {"uid"}


def test_the_service_reads_controllers_and_devices_without_side_effects(monkeypatch):
    devices = [
        {
            "name": "Servo Bricklet 2.0",
            "uid": "2mg7",
            "port": "a",
            "parentUid": "2jtF",
            "deviceIdentifier": 2157,
        },
        {
            "name": "Solid State Relay Bricklet 2.0",
            "uid": "27Ga",
            "port": "e",
            "parentUid": "2jtF",
            "deviceIdentifier": 296,
        },
    ]
    controllers = [
        Mock(number=1, kind="tinkerforge_bricklet", device_type=SERVO, address="2mg7"),
        Mock(number=5, kind="tinkerforge_bricklet", device_type=RELAY, address="27Ga"),
        Mock(number=9, kind="feetech_st_serial", device_type=None, address="/dev/x"),
    ]
    monkeypatch.setattr(controller_service, "get_all_controllers", lambda: controllers)
    monkeypatch.setattr(
        bricklet_discovery_service, "get_connected_bricklets", lambda: devices
    )

    report = bricklet_preflight_service.build_preflight_report()

    assert report["ok"] is True
    assert [entry["number"] for entry in report["controllers"]] == [1, 5]
    assert report["controllers"][0]["connected"]["port"] == "a"


# --- the operator tool ---------------------------------------------------------


def _load_tool():
    spec = importlib.util.spec_from_file_location(
        "bricklet_preflight_tool", REPO_ROOT / "tools" / "bricklet_preflight.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _FakeResponse:
    def __init__(self, body: str):
        self._body = body.encode("utf-8")

    def read(self):
        return self._body

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        return False


def test_tool_exits_zero_only_when_the_report_is_ok(monkeypatch):
    module = _load_tool()
    monkeypatch.setattr(
        module,
        "urlopen",
        lambda _request, timeout=None: _FakeResponse(json.dumps({"ok": True})),
    )

    assert module.main(["--base-url", "http://api.test"]) == module.EXIT_OK


def test_tool_exits_non_zero_on_a_not_ready_report(monkeypatch):
    module = _load_tool()
    report = {
        "ok": False,
        "controllers": [],
        "issues": [{"code": "missing_ssr", "controller": None, "message": "no relay"}],
        "motorPower": None,
    }
    monkeypatch.setattr(
        module,
        "urlopen",
        lambda _request, timeout=None: _FakeResponse(json.dumps(report)),
    )

    assert module.main(["--base-url", "http://api.test"]) == module.EXIT_NOT_READY


def test_tool_reports_an_unreachable_api(monkeypatch, capsys):
    from urllib.error import URLError

    module = _load_tool()

    def _unreachable(_request, timeout=None):
        raise URLError("Connection refused")

    monkeypatch.setattr(module, "urlopen", _unreachable)

    assert module.main(["--base-url", "http://api.test"]) == module.EXIT_UNREACHABLE
    assert "unreachable" in capsys.readouterr().err.lower()

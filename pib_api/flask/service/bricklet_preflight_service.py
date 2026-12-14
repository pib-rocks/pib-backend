"""Read-only preflight for the Bricklet, SSR and motor-power wiring (PR-2408).

The report answers the question an operator asks before a robot is handed to
children: are the configured controllers the devices brickd reports right now?
It only enumerates and reads. It never writes a controller row, never calls
``controller_service.set_controller_address`` and never sends a motor command:
a wrong UID is a person's decision, so the report points at the connected
candidates instead of picking one.

Matching is by configured UID and device type, never by port order - the stack
on the robot answers in an order that has nothing to do with controller numbers.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from model.controller_model import SOLID_STATE_RELAY_BRICKLET, TINKERFORGE_BRICKLET
from service import bricklet_discovery_service, controller_service

#: brickd's display names carry the hardware revision ("Servo Bricklet 2.0"),
#: so a configured type is matched as a prefix. The identifiers are the fallback
#: for a device the library reports without a usable name.
DEVICE_IDENTIFIERS = {
    "Servo Bricklet": 2157,
    "Solid State Relay Bricklet": 296,
    "RGB LED Button Bricklet": 282,
}

STATE_OK = "ok"
STATE_MISSING_UID = "missing_uid"
STATE_NOT_CONNECTED = "not_connected"
STATE_TYPE_MISMATCH = "type_mismatch"

#: Daemon or library trouble ends the report. The route answers 503 for these;
#: reporting "ok" would hide a robot whose motors cannot be powered.
DISCOVERY_ERRORS = (
    bricklet_discovery_service.BrickdUnreachableError,
    bricklet_discovery_service.BrickletLibraryMissingError,
)


def build_preflight_report() -> Dict[str, Any]:
    """Compare every configured Tinkerforge controller with the enumeration.

    Raises bricklet_discovery_service.BrickdUnreachableError or
    BrickletLibraryMissingError when the enumeration cannot be read at all.
    """
    controllers = [
        controller
        for controller in controller_service.get_all_controllers()
        if controller.kind == TINKERFORGE_BRICKLET
    ]
    devices = bricklet_discovery_service.get_connected_bricklets()

    by_uid = {device["uid"]: device for device in devices if device.get("uid")}
    claimed_uids = {
        uid for uid in (_uid(controller) for controller in controllers) if uid
    }

    entries = [
        _controller_entry(controller, devices, by_uid, claimed_uids)
        for controller in controllers
    ]
    issues = [
        issue for issue in (_issue_for(entry) for entry in entries) if issue is not None
    ]
    issues.extend(_ssr_issues(entries, devices))

    return {
        "ok": not issues,
        "controllers": entries,
        "issues": issues,
        # No read-only API reports the relay's switched state or the supply
        # voltage of the motor bus, so motor power is unknown rather than
        # guessed.
        "motorPower": None,
    }


def _controller_entry(
    controller: Any,
    devices: List[Dict[str, Any]],
    by_uid: Dict[str, Dict[str, Any]],
    claimed_uids: set,
) -> Dict[str, Any]:
    expected_type = controller.device_type
    configured_uid = _uid(controller)
    connected = by_uid.get(configured_uid) if configured_uid else None
    candidates: List[Dict[str, Any]] = []

    if not configured_uid:
        state = STATE_MISSING_UID
        candidates = [
            device
            for device in devices
            if device.get("uid") not in claimed_uids
            and _type_matches(expected_type, device)
        ]
    elif connected is None:
        state = STATE_NOT_CONNECTED
    elif _type_matches(expected_type, connected):
        state = STATE_OK
    else:
        state = STATE_TYPE_MISMATCH

    return {
        "number": controller.number,
        "expectedType": expected_type,
        "configuredUid": configured_uid,
        "state": state,
        "connected": connected,
        "candidates": [_public_candidate(device) for device in candidates],
    }


def _issue_for(entry: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    state = entry["state"]
    if state == STATE_OK:
        return None

    number = entry["number"]
    expected = entry["expectedType"] or "unknown type"
    connected = entry["connected"] or {}
    detected = connected.get("name") or (
        f"device {connected.get('deviceIdentifier')}"
        if connected.get("deviceIdentifier") is not None
        else "an unnamed device"
    )

    if state == STATE_MISSING_UID:
        candidates = ", ".join(
            f"{candidate['uid']} ({candidate['name']})"
            for candidate in entry["candidates"]
        )
        message = f"Controller {number} ({expected}) has no UID configured" + (
            f"; connected candidates: {candidates}" if candidates else ""
        )
    elif state == STATE_NOT_CONNECTED:
        message = (
            f"Controller {number} ({expected}) is configured with UID "
            f"{entry['configuredUid']}, which brickd does not report"
        )
    else:
        message = (
            f"Controller {number} is configured as {expected}, but UID "
            f"{entry['configuredUid']} is {detected}"
        )

    return {"code": state, "controller": number, "message": message}


def _ssr_issues(
    entries: List[Dict[str, Any]], devices: List[Dict[str, Any]]
) -> List[Dict[str, Any]]:
    """A separate relay issue: without it the motors never get power."""
    ssr_entries = [
        entry
        for entry in entries
        if entry["expectedType"] == SOLID_STATE_RELAY_BRICKLET
    ]
    connected_ssr = [
        device
        for device in devices
        if _type_matches(SOLID_STATE_RELAY_BRICKLET, device)
    ]

    if not ssr_entries:
        return [
            {
                "code": "missing_ssr",
                "controller": None,
                "message": (
                    f"No controller is configured as {SOLID_STATE_RELAY_BRICKLET}; "
                    "motor power cannot be switched"
                ),
            }
        ]

    if any(entry["state"] == STATE_OK for entry in ssr_entries):
        return []

    numbers = ", ".join(str(entry["number"]) for entry in ssr_entries)
    configured = ", ".join(
        f"{entry['number']} ({entry['configuredUid'] or 'no UID'})"
        for entry in ssr_entries
    )
    if not connected_ssr:
        message = (
            f"No {SOLID_STATE_RELAY_BRICKLET} is connected; motor power cannot "
            f"be switched (configured on controller {configured})"
        )
    else:
        connected = ", ".join(
            f"{device['uid']} on port {device['port'] or '-'}"
            for device in connected_ssr
        )
        message = (
            f"Controller {numbers} does not point at the connected "
            f"{SOLID_STATE_RELAY_BRICKLET} ({connected}); motor power cannot be "
            "switched"
        )
    return [
        {
            "code": "ssr_not_connected",
            "controller": ssr_entries[0]["number"],
            "message": message,
        }
    ]


def _type_matches(configured_type: Optional[str], device: Dict[str, Any]) -> bool:
    """Whether the connected device is the type the controller is configured as.

    An unconfigured type cannot mismatch: the UID alone identifies the device.
    """
    if not configured_type:
        return True
    name = str(device.get("name") or "").strip()
    if name:
        return name.startswith(configured_type)
    expected = DEVICE_IDENTIFIERS.get(configured_type)
    try:
        identifier = int(device.get("deviceIdentifier"))
    except (TypeError, ValueError):
        return True
    return expected is None or identifier == expected


def _public_candidate(device: Dict[str, Any]) -> Dict[str, Any]:
    return {
        "name": device.get("name"),
        "uid": device.get("uid"),
        "port": device.get("port"),
    }


def _uid(controller: Any) -> str:
    return str(controller.address or "").strip()

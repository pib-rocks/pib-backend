"""Transition aliases for the controller API used by the existing UI."""

from flask import Blueprint, jsonify, request

from model.controller_model import TINKERFORGE_BRICKLET
from service import (
    bricklet_discovery_service,
    bricklet_preflight_service,
    controller_service,
    hardware_config_service,
)

bp = Blueprint("bricklet_controller", __name__)


@bp.route("", methods=["GET"])
def get_all_bricklets():
    controllers = controller_service.get_all_controllers()
    return jsonify(
        {
            "bricklets": [
                {
                    "brickletNumber": controller.number,
                    "uid": controller.address or "",
                    "type": _legacy_type(controller.number, controller.device_type),
                }
                for controller in controllers
                if controller.kind == TINKERFORGE_BRICKLET
            ]
        }
    )


@bp.route("/connected", methods=["GET"])
def get_connected_bricklets():
    """Bricklets physically attached right now, from a Tinkerforge enumeration.

    Registered as a static path so it is not captured by the bricklet-number
    converter below. An unreachable daemon is 503; an empty attachment is 200.
    """
    try:
        bricklets = bricklet_discovery_service.get_connected_bricklets()
    except bricklet_discovery_service.BrickdUnreachableError as error:
        return jsonify({"error": str(error)}), 503
    return jsonify({"bricklets": bricklets})


@bp.route("/preflight", methods=["GET"])
def get_preflight():
    """Read-only wiring report for the configured bricklets, SSR and motor power.

    Registered as a static path for the same reason as ``/connected``. The
    report never writes a controller row and never moves a motor. A daemon or
    library failure is a 503 and never an ``ok: true`` body.
    """
    try:
        report = bricklet_preflight_service.build_preflight_report()
    except bricklet_preflight_service.DISCOVERY_ERRORS as error:
        return jsonify({"ok": False, "error": str(error)}), 503
    return jsonify(report)


@bp.route("/<string:bricklet_number>", methods=["GET"])
def get_bricklet(bricklet_number: str):
    controller = controller_service.get_controller(int(bricklet_number))
    return {"uid": controller.address or ""}


@bp.route("/<string:bricklet_number>", methods=["PUT"])
def update_bricklet(bricklet_number: str):
    uid = (request.get_json() or {}).get("uid")
    try:
        uid = hardware_config_service.validate_uid(uid, "Bricklet UID")
    except ValueError as error:
        return {"error": str(error)}, 400
    controller = controller_service.set_controller_address(int(bricklet_number), uid)
    return {
        "brickletNumber": controller.number,
        "uid": controller.address or "",
        "type": _legacy_type(controller.number, controller.device_type),
    }


def _legacy_type(number: int, device_type: str | None = None) -> str:
    if device_type is not None:
        return device_type

    # Legacy fallback for controller rows created before device_type was stored.
    if number == 4:
        return "Solid State Relay Bricklet"
    if number in (5, 6, 7):
        return "RGB LED Button Bricklet"
    return "Servo Bricklet"

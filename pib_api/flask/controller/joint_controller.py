"""The joint API: what this robot's 26 joints accept, in radians.

Cerebra and the SDK work in joint space. This endpoint is the only place that says
which joints exist on the active hardware variant and how far each may travel, in
joint radians and from the joint's own zero. Motor centidegrees are not published
here; the motor routes keep them.

Two routes let a caller record that a joint was measured and ask the same question the
driver asks before it moves one. Neither publishes a command: the driver keeps that
gate, and this only answers what it would say.
"""

from flask import Blueprint, jsonify, request

from service import joint_api_service

bp = Blueprint("joint_controller", __name__)


def _body() -> object:
    """The request body, whatever it is; the service names what is wrong with it."""
    return request.get_json(silent=True)


def _answer(call, *args):
    """Run a joint call and serve its answer, keeping a gate refusal's own payload.

    A refused command gate is not a plain message: it names the joint and, for a range,
    the limits it broke, so the caller can tell an unmeasured joint from a bad target.
    Every other refusal keeps the shared error handler's ``{"error": ...}`` answer.
    """
    try:
        return jsonify(call(*args))
    except joint_api_service.JointGateError as error:
        return jsonify(error.as_payload()), error.status_code


@bp.route("", methods=["GET"])
def get_joints():
    return jsonify(joint_api_service.joint_payload())


@bp.route("/validate", methods=["POST"])
def validate_joint_values():
    """The backend gate: would the driver accept these joint values, and why not.

    Answers 200 when every named joint is verified and inside its accepted range, 409
    naming the first unverified joint, 422 naming the first out-of-range one with its
    limits, and 400 for a body that is not a set of joint keys and radians.
    """
    return _answer(joint_api_service.validate_joint_values, _body())


@bp.route("/<string:key>/verify", methods=["POST"])
def verify_joint(key: str):
    """Record that this robot's joint was measured and every check passed."""
    return _answer(joint_api_service.verify_joint, key, _body())


@bp.route("/<string:key>/verify", methods=["DELETE"])
def revoke_joint_verification(key: str):
    """Withdraw a joint's verification, so the driver refuses to command it again."""
    return _answer(joint_api_service.revoke_joint_verification, key)

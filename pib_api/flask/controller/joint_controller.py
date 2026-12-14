"""The joint API: what this robot's 26 joints accept, in radians.

Cerebra and the SDK work in joint space. This endpoint is the only place that says
which joints exist on the active hardware variant and how far each may travel, in
joint radians and from the joint's own zero. Motor centidegrees are not published
here; the motor routes keep them.
"""

from flask import Blueprint, jsonify

from service import joint_api_service

bp = Blueprint("joint_controller", __name__)


@bp.route("", methods=["GET"])
def get_joints():
    return jsonify(joint_api_service.joint_payload())

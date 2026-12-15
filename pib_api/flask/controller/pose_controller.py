from service import joint_api_service, pose_service
from schema.pose_schema import (
    poses_schema,
    pose_schema,
    pose_schema_motor_positions_only,
    create_pose_schema,
    pose_schema_name_only,
    pose_schema_without_motor_positions,
)
from flask import jsonify, request, Blueprint

bp = Blueprint("pose_controller", __name__)


@bp.route("", methods=["POST"])
def create_pose():
    pose_dto = create_pose_schema.load(request.json)
    pose = pose_service.create_pose(pose_dto)
    return pose_schema.dump(pose), 201


@bp.route("/joints", methods=["POST"])
def create_pose_from_joints():
    """Store a pose from its 26 joint positions in radians.

    Joint space is what Cerebra and the SDK send, so the conversion to the motor
    centidegrees a stored pose keeps happens here and not in the caller. A request
    that names an unknown joint or a position outside the accepted range is refused
    before anything is written.
    """
    body = request.get_json(silent=True)
    if not isinstance(body, dict):
        raise joint_api_service.JointRequestError(
            "the request body must be an object with 'name' and 'joints'"
        )
    pose = joint_api_service.create_pose_from_joints(
        body.get("name"), body.get("joints")
    )
    return jsonify(pose), 201


@bp.route("/<string:pose_id>/joints", methods=["PATCH"])
def update_pose_from_joints(pose_id: str):
    """Replace a stored pose from its 26 current joint positions in radians."""
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or "joints" not in body:
        raise joint_api_service.JointRequestError(
            "the request body must be an object with 'joints'"
        )
    pose = joint_api_service.update_pose_from_joints(pose_id, body["joints"])
    return jsonify(pose), 200


@bp.route("", methods=["GET"])
def get_all_poses():
    poses = pose_service.get_all_poses()
    return jsonify({"poses": poses_schema.dump(poses)})


@bp.route("/by-name/<path:name>/joints", methods=["GET"])
def get_joints_of_pose_by_name(name: str):
    """The named pose in joint radians, symmetric to GET /pose/<pose_id>/joints.

    Registered before the plain name route so a name that carries a slash still
    reaches its joints instead of being read as a longer pose name.
    """
    return jsonify(joint_api_service.pose_joints_by_name(name))


@bp.route("/by-name/<path:name>", methods=["GET"])
def get_pose_by_name(name: str):
    pose = pose_service.get_pose_by_name(name)
    return pose_schema.dump(pose)


@bp.route("/<string:pose_id>/motor-positions", methods=["GET"])
def get_motor_positions_of_pose(pose_id: str):
    pose = pose_service.get_pose(pose_id)
    return pose_schema_motor_positions_only.dump(pose)


@bp.route("/<string:pose_id>/joints", methods=["GET"])
def get_joints_of_pose(pose_id: str):
    """The pose in joint radians, so a caller need not know motor centidegrees.

    The stored pose keeps centidegrees; this reads them back through the joint table
    of the active variant. The motor route above stays for the stored form.
    """
    return jsonify(joint_api_service.pose_joints(pose_id))


@bp.route("/<string:pose_id>", methods=["DELETE"])
def delete_pose(pose_id: str):
    pose_service.delete_pose(pose_id)
    return "", 204


@bp.route("/<string:pose_id>", methods=["PATCH"])
def rename_pose(pose_id: str):
    pose_dto = pose_schema_name_only.load(request.json)
    pose = pose_service.rename_pose(pose_id, pose_dto)
    return pose_schema_without_motor_positions.dump(pose)


@bp.route("/<string:pose_id>/motor-positions", methods=["PATCH"])
def update_motor_positions_of_pose(pose_id: str):
    pose_dto = pose_schema_motor_positions_only.load(request.json)
    pose = pose_service.update_motor_positions_of_pose(pose_id, pose_dto)
    return pose_schema_motor_positions_only.dump(pose)

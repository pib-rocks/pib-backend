"""The joint API: 26 joints in radians, and the joint form of a pose.

The numbers these tests assert are the acceptance values of the release: a shoulder
turns 0..180 degrees, an elbow 0..135, the tilt -20..45, a wrist +-30 and a finger
0..90, all expressed in joint radians. They come out of the seeded definition and
binding rows through the same transform the motors node uses, so a change to either
side that moves them shows up here.
"""

from __future__ import annotations

import math

import pytest

from app.app import db
from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from model.pose_model import Pose
from service import joint_api_service
from service.system_property_service import HARDWARE_VARIANT_KEY, set_property

#: What the release accepts for each joint, in degrees, on pib5advanced.
ACCEPTED_DEGREES = {
    "elbow_left": (0.0, 135.0),
    "elbow_right": (0.0, 135.0),
    "index_left_stretch": (0.0, 90.0),
    "index_right_stretch": (0.0, 90.0),
    "lower_arm_left_rotation": (-90.0, 90.0),
    "lower_arm_right_rotation": (-90.0, 90.0),
    "middle_left_stretch": (0.0, 90.0),
    "middle_right_stretch": (0.0, 90.0),
    "pinky_left_stretch": (0.0, 90.0),
    "pinky_right_stretch": (0.0, 90.0),
    "ring_left_stretch": (0.0, 90.0),
    "ring_right_stretch": (0.0, 90.0),
    "shoulder_horizontal_left": (0.0, 180.0),
    "shoulder_horizontal_right": (0.0, 180.0),
    "shoulder_vertical_left": (0.0, 180.0),
    "shoulder_vertical_right": (0.0, 180.0),
    "thumb_left_opposition": (0.0, 120.0),
    "thumb_left_stretch": (0.0, 90.0),
    "thumb_right_opposition": (0.0, 120.0),
    "thumb_right_stretch": (0.0, 90.0),
    "tilt_forward_motor": (-20.0, 45.0),
    "turn_head_motor": (-90.0, 90.0),
    "upper_arm_left_rotation": (-90.0, 90.0),
    "upper_arm_right_rotation": (-90.0, 90.0),
    "wrist_left": (-30.0, 30.0),
    "wrist_right": (-30.0, 30.0),
}

#: Every field the joint response carries; a motor centidegree field is not one.
JOINT_FIELDS = {
    "key",
    "urdfJoint",
    "minRad",
    "maxRad",
    "zeroRad",
    "mechanicalMinRad",
    "mechanicalMaxRad",
    "verified",
    "source",
    "variant",
}


@pytest.fixture()
def advanced(app):
    """The robot set to pib5advanced, which is the variant the release numbers fit."""
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5advanced", "command")
        db.session.commit()
    return app


def _joints_by_key(client, path: str = "/joints") -> dict[str, dict]:
    response = client.get(path)
    assert response.status_code == 200, response.get_data(as_text=True)
    body = response.get_json()
    assert body["variant"]
    return {joint["key"]: joint for joint in body["joints"]}


def _pose_names(app) -> set[str]:
    with app.app_context():
        return {name for (name,) in db.session.query(Pose.name)}


def _joint_values() -> dict[str, float]:
    return {key: 0.0 for key in ACCEPTED_DEGREES}


# --- GET /joints ----------------------------------------------------------


def test_joints_lists_the_26_release_joints_in_radians(advanced):
    with advanced.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 200
    body = response.get_json()
    assert body["variant"] == "pib5advanced"
    assert len(body["joints"]) == 26
    keys = [joint["key"] for joint in body["joints"]]
    assert len(set(keys)) == 26
    assert set(keys) == set(ACCEPTED_DEGREES)
    for joint in body["joints"]:
        # The wire name of a joint inside the model is dof_<key>.
        assert joint["urdfJoint"] == f"dof_{joint['key']}"
        # Radians, not centidegrees: a full shoulder turn is about pi, not 18000.
        assert abs(joint["minRad"]) <= math.pi + 1e-6
        assert abs(joint["maxRad"]) <= math.pi + 1e-6


def test_every_joint_carries_exactly_the_joint_fields(advanced):
    with advanced.test_client() as client:
        joints = _joints_by_key(client)

    for joint in joints.values():
        assert set(joint) == JOINT_FIELDS, joint
        assert isinstance(joint["verified"], bool)
        assert joint["variant"] == "pib5advanced"


def test_the_accepted_ranges_are_the_operational_intersection(advanced):
    with advanced.test_client() as client:
        joints = _joints_by_key(client)

    for key, (lower_deg, upper_deg) in ACCEPTED_DEGREES.items():
        joint = joints[key]
        # The catalogue carries five decimals of a radian, so a degree-scale value
        # is exact only to about 1e-5 rad.
        assert joint["minRad"] == pytest.approx(math.radians(lower_deg), abs=1e-5), key
        assert joint["maxRad"] == pytest.approx(math.radians(upper_deg), abs=1e-5), key
        # The accepted range never leaves the released geometry.
        assert joint["mechanicalMinRad"] <= joint["minRad"]
        assert joint["mechanicalMaxRad"] >= joint["maxRad"]
        assert joint["source"] == "cad+servo"


def test_the_nominal_zero_offsets_put_the_servo_centre_mid_travel(advanced):
    with advanced.test_client() as client:
        joints = _joints_by_key(client)

    for key in ("shoulder_vertical_left", "shoulder_horizontal_right"):
        assert joints[key]["zeroRad"] == pytest.approx(math.pi / 2)
    for key in ("elbow_left", "elbow_right"):
        assert joints[key]["zeroRad"] == pytest.approx(math.pi / 4)
    for key in ("tilt_forward_motor", "wrist_left", "index_right_stretch"):
        assert joints[key]["zeroRad"] == 0.0


def test_an_unverified_joint_is_still_served_with_its_range(advanced):
    """A nominal calibration is reported as unverified, not withheld."""
    with advanced.test_client() as client:
        joints = _joints_by_key(client)

    assert joints["tilt_forward_motor"]["verified"] is False
    # The range is answered all the same, so a caller can show the joint.
    assert joints["tilt_forward_motor"]["minRad"] == pytest.approx(math.radians(-20))
    assert joints["tilt_forward_motor"]["maxRad"] == pytest.approx(math.radians(45))


def test_a_verified_calibration_reaches_the_joint(advanced):
    with advanced.app_context():
        calibration = db.session.get(JointCalibration, "wrist_left")
        calibration.verified = True
        db.session.commit()

    with advanced.test_client() as client:
        assert _joints_by_key(client)["wrist_left"]["verified"] is True


def test_the_joint_api_is_also_served_under_api_v1(advanced):
    with advanced.test_client() as client:
        served = _joints_by_key(client, "/api/v1/joints")

    assert set(served) == set(ACCEPTED_DEGREES)


def test_the_accepted_range_follows_the_active_variant(app):
    """pib5edu narrows the tilt to its own servo, and the joint answer follows."""
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5edu", "command")
        db.session.commit()

    with app.test_client() as client:
        joints = _joints_by_key(client)

    assert joints["tilt_forward_motor"]["variant"] == "pib5edu"
    assert joints["tilt_forward_motor"]["minRad"] == pytest.approx(math.radians(-45))
    assert joints["tilt_forward_motor"]["maxRad"] == pytest.approx(math.radians(45))
    # The servo is the narrow side on this variant, so it is the accepted range.
    assert joints["tilt_forward_motor"]["mechanicalMinRad"] == pytest.approx(
        math.radians(-45)
    )


def test_a_missing_binding_is_a_named_error(advanced):
    with advanced.app_context():
        binding = VariantBinding.query.filter_by(
            variant="pib5advanced", joint_key="wrist_right"
        ).one()
        db.session.delete(binding)
        db.session.commit()

    with advanced.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 500
    message = response.get_json()["error"]
    assert "wrist_right" in message
    assert "variant_binding" in message


def test_a_missing_calibration_is_a_named_error(advanced):
    with advanced.app_context():
        calibration = db.session.get(JointCalibration, "shoulder_vertical_left")
        db.session.delete(calibration)
        db.session.commit()

    with advanced.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 500
    message = response.get_json()["error"]
    assert "shoulder_vertical_left" in message
    assert "joint_calibration" in message


def test_a_missing_definition_is_a_named_error(advanced):
    with advanced.app_context():
        db.session.query(VariantBinding).filter_by(
            variant="pib5advanced", joint_key="index_left_stretch"
        ).delete()
        db.session.query(JointDefinition).filter_by(key="index_left_stretch").delete()
        db.session.delete(db.session.get(JointCalibration, "index_left_stretch"))
        db.session.commit()

    with advanced.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 500
    assert "index_left_stretch" in response.get_json()["error"]


def test_an_unseeded_joint_table_is_a_named_error(app):
    with app.app_context():
        JointCalibration.query.delete()
        VariantBinding.query.delete()
        JointDefinition.query.delete()
        db.session.commit()

    with app.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 500
    assert "not been seeded" in response.get_json()["error"]


def test_a_variant_without_bindings_is_a_named_error(app):
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5museum", "command")
        db.session.commit()

    with app.test_client() as client:
        response = client.get("/joints")

    assert response.status_code == 500
    message = response.get_json()["error"]
    assert "pib5museum" in message
    assert "variant binding" in message


def test_the_service_transform_inverts_itself(app):
    """The pose endpoints rely on the two directions being exact inverses."""
    with app.app_context():
        for joint in joint_api_service.list_joints("pib5advanced"):
            for joint_rad in (joint.min_rad, joint.zero_rad, joint.max_rad):
                motor_rad = joint_api_service.joint_to_motor_rad(
                    joint_rad, joint.definition, joint.calibration
                )
                back = joint_api_service.motor_to_joint_rad(
                    motor_rad, joint.definition, joint.calibration
                )
                assert back == pytest.approx(joint_rad, abs=1e-12), joint.key


# --- GET /pose/<pose_id>/joints -------------------------------------------


def test_a_stored_pose_reads_back_in_joint_radians(app):
    """The stored centidegrees convert through the joint table, not a copy of them."""
    with app.app_context():
        pose = Pose.query.filter(Pose.name == "Calibration").one()
        pose_id = pose.pose_id
        stored = {
            position.motor_name: position.position for position in pose.motor_positions
        }

    with app.test_client() as client:
        response = client.get(f"/pose/{pose_id}/joints")

    assert response.status_code == 200, response.get_data(as_text=True)
    body = response.get_json()
    assert body["poseId"] == pose_id
    assert body["name"] == "Calibration"
    assert len(body["joints"]) == 26
    for joint in body["joints"]:
        assert set(joint) == {"key", "urdfJoint", "rad"}
        assert joint["urdfJoint"] == f"dof_{joint['key']}"
        assert math.isfinite(joint["rad"])
    by_key = {joint["key"]: joint["rad"] for joint in body["joints"]}
    # The app fixture seeds pib5edu, where these motors sit at 0 centidegrees.
    assert stored["shoulder_vertical_left"] == 0
    assert stored["elbow_left"] == 0
    assert stored["wrist_left"] == 0
    # A joint at its motor's centre reads back as the joint's own zero.
    assert by_key["shoulder_vertical_left"] == pytest.approx(math.pi / 2)
    assert by_key["elbow_left"] == pytest.approx(math.pi / 4)
    assert by_key["wrist_left"] == pytest.approx(0.0)
    assert by_key["tilt_forward_motor"] == pytest.approx(0.0)


def test_a_pose_of_a_non_zero_position_converts_with_the_transform(app):
    """A known centidegree value: turn_head_motor at 1000 is 10 degrees of joint."""
    with app.app_context():
        pose = Pose.query.filter(Pose.name == "Calibration").one()
        pose_id = pose.pose_id
        position = next(
            mp for mp in pose.motor_positions if mp.motor_name == "turn_head_motor"
        )
        position.position = 1000
        db.session.commit()

    with app.test_client() as client:
        body = client.get(f"/pose/{pose_id}/joints").get_json()

    by_key = {joint["key"]: joint["rad"] for joint in body["joints"]}
    assert by_key["turn_head_motor"] == pytest.approx(math.radians(10.0))


def test_an_unknown_pose_is_not_found(app):
    with app.test_client() as client:
        response = client.get("/pose/no-such-pose/joints")

    assert response.status_code == 404


def test_a_pose_with_an_unknown_motor_is_a_named_error(app):
    with app.app_context():
        from model.motor_position_model import MotorPosition

        pose = Pose.query.filter(Pose.name == "Calibration").one()
        pose_id = pose.pose_id
        position = next(
            mp for mp in pose.motor_positions if mp.motor_name == "turn_head_motor"
        )
        position.motor_name = "turn_head_motor_legacy"
        db.session.commit()
        assert (
            MotorPosition.query.filter_by(motor_name="turn_head_motor_legacy").count()
            == 1
        )

    with app.test_client() as client:
        response = client.get(f"/pose/{pose_id}/joints")

    assert response.status_code == 500
    assert "turn_head_motor_legacy" in response.get_json()["error"]


# --- POST /pose/joints ----------------------------------------------------


def test_a_joint_pose_is_stored_and_reads_back(app):
    values = _joint_values()
    values["shoulder_vertical_left"] = 1.0
    values["shoulder_horizontal_right"] = 2.0
    values["elbow_left"] = 0.5
    values["tilt_forward_motor"] = 0.2
    values["wrist_left"] = -0.1
    values["index_right_stretch"] = 0.4
    values["turn_head_motor"] = -0.75

    with app.test_client() as client:
        created = client.post(
            "/pose/joints", json={"name": "Joint Pose", "joints": values}
        )
        assert created.status_code == 201, created.get_data(as_text=True)
        body = created.get_json()
        pose_id = body["poseId"]
        assert body["name"] == "Joint Pose"
        assert len(body["joints"]) == 26

        read_back = client.get(f"/pose/{pose_id}/joints")

    assert read_back.status_code == 200
    stored = {joint["key"]: joint["rad"] for joint in read_back.get_json()["joints"]}
    for key, value in values.items():
        # A pose stores motor centidegrees, so the round trip is good to one
        # centidegree (about 1.7e-4 rad).
        assert stored[key] == pytest.approx(value, abs=2e-4), key


def test_a_joint_pose_is_stored_as_motor_centidegrees(app):
    """The joint API converts at the boundary; the stored pose keeps centidegrees."""
    values = _joint_values()
    values["shoulder_vertical_left"] = 0.0
    values["elbow_left"] = math.radians(45.0)
    values["turn_head_motor"] = math.radians(10.0)

    with app.test_client() as client:
        pose_id = client.post(
            "/pose/joints", json={"name": "Centidegree Pose", "joints": values}
        ).get_json()["poseId"]

    with app.app_context():
        pose = Pose.query.filter(Pose.pose_id == pose_id).one()
        stored = {
            position.motor_name: position.position for position in pose.motor_positions
        }

    assert len(stored) == 26
    assert stored["shoulder_vertical_left"] == -9000
    assert stored["elbow_left"] == 0
    assert stored["turn_head_motor"] == 1000


def test_an_unknown_joint_key_writes_nothing(app):
    before = _pose_names(app)
    values = _joint_values()
    values["elbow_extra"] = 0.0

    with app.test_client() as client:
        response = client.post(
            "/pose/joints", json={"name": "Unknown Joint", "joints": values}
        )

    assert response.status_code == 400
    assert "elbow_extra" in response.get_json()["error"]
    assert _pose_names(app) == before


def test_a_missing_joint_key_writes_nothing(app):
    before = _pose_names(app)
    values = _joint_values()
    values.pop("wrist_right")

    with app.test_client() as client:
        response = client.post(
            "/pose/joints", json={"name": "Partial Joints", "joints": values}
        )

    assert response.status_code == 400
    assert "wrist_right" in response.get_json()["error"]
    assert _pose_names(app) == before


def test_an_out_of_range_joint_writes_nothing(app):
    before = _pose_names(app)
    values = _joint_values()
    # pib5edu accepts +-30 degrees of wrist travel; this is 60.
    values["wrist_left"] = math.radians(60.0)

    with app.test_client() as client:
        response = client.post(
            "/pose/joints", json={"name": "Out Of Range", "joints": values}
        )

    assert response.status_code == 400
    message = response.get_json()["error"]
    assert "wrist_left" in message
    assert "accepted range" in message
    assert _pose_names(app) == before


def test_a_non_numeric_joint_writes_nothing(app):
    before = _pose_names(app)
    values = _joint_values()
    values["elbow_left"] = "0.5"

    with app.test_client() as client:
        response = client.post(
            "/pose/joints", json={"name": "String Joint", "joints": values}
        )

    assert response.status_code == 400
    assert "elbow_left" in response.get_json()["error"]
    assert _pose_names(app) == before


def test_a_pose_without_a_name_is_refused(app):
    with app.test_client() as client:
        response = client.post("/pose/joints", json={"joints": _joint_values()})

    assert response.status_code == 400
    assert "name" in response.get_json()["error"]


def test_a_pose_body_that_is_not_an_object_is_refused(app):
    with app.test_client() as client:
        response = client.post("/pose/joints", json=[_joint_values()])

    assert response.status_code == 400


def test_the_joint_pose_route_leaves_the_motor_route_alone(app):
    """The motor route keeps serving centidegrees for the same stored pose."""
    values = _joint_values()
    values["turn_head_motor"] = math.radians(10.0)

    with app.test_client() as client:
        pose_id = client.post(
            "/pose/joints", json={"name": "Motor Route Pose", "joints": values}
        ).get_json()["poseId"]
        motor_response = client.get(f"/pose/{pose_id}/motor-positions")

    assert motor_response.status_code == 200
    positions = {
        entry["motorName"]: entry["position"]
        for entry in motor_response.get_json()["motorPositions"]
    }
    assert positions["turn_head_motor"] == 1000

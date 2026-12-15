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
    for key in ("index_right_stretch", "thumb_left_stretch"):
        assert joints[key]["zeroRad"] == pytest.approx(math.pi / 4)
    for key in ("thumb_left_opposition", "thumb_right_opposition"):
        assert joints[key]["zeroRad"] == pytest.approx(math.pi / 3)
    for key in ("tilt_forward_motor", "wrist_left"):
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


# --- GET /pose/by-name/<name>/joints --------------------------------------


def _rad_by_key(response) -> dict[str, float]:
    return {joint["key"]: joint["rad"] for joint in response.get_json()["joints"]}


def test_a_named_pose_reads_back_in_joint_radians(app):
    """The name route answers the same joints as the id route, keyed by name."""
    with app.app_context():
        pose_id = Pose.query.filter(Pose.name == "Calibration").one().pose_id

    with app.test_client() as client:
        response = client.get("/pose/by-name/Calibration/joints")
        by_id = client.get(f"/pose/{pose_id}/joints")

    assert response.status_code == 200, response.get_data(as_text=True)
    body = response.get_json()
    assert body["poseId"] == pose_id
    assert body["name"] == "Calibration"
    assert len(body["joints"]) == 26
    for joint in body["joints"]:
        assert set(joint) == {"key", "urdfJoint", "rad"}
        assert joint["urdfJoint"] == f"dof_{joint['key']}"
    assert _rad_by_key(response) == _rad_by_key(by_id)


@pytest.mark.parametrize(
    "path",
    [
        # A seeded system pose whose name carries a slash, plain and encoded.
        "/pose/by-name/Startup/Resting/joints",
        "/pose/by-name/Startup%2FResting/joints",
    ],
)
def test_a_named_pose_with_a_slash_in_its_name_keeps_its_name(app, path):
    with app.app_context():
        pose_id = Pose.query.filter(Pose.name == "Startup/Resting").one().pose_id

    with app.test_client() as client:
        response = client.get(path)
        by_id = client.get(f"/pose/{pose_id}/joints")

    assert response.status_code == 200, response.get_data(as_text=True)
    body = response.get_json()
    assert body["name"] == "Startup/Resting"
    assert body["poseId"] == pose_id
    assert len(body["joints"]) == 26
    assert _rad_by_key(response) == _rad_by_key(by_id)


def test_a_joints_request_for_an_unknown_pose_name_is_not_found(app):
    with app.test_client() as client:
        response = client.get("/pose/by-name/no-such-pose/joints")

    assert response.status_code == 404


def test_the_joints_route_leaves_the_stored_by_name_route_alone(app):
    """The by-name route keeps serving the stored centidegrees of the same pose."""
    with app.test_client() as client:
        stored = client.get("/pose/by-name/Calibration")
        joints = client.get("/pose/by-name/Calibration/joints")

    assert stored.status_code == 200, stored.get_data(as_text=True)
    body = stored.get_json()
    assert body["name"] == "Calibration"
    assert len(body["motorPositions"]) == 26
    assert "joints" not in body
    assert joints.status_code == 200, joints.get_data(as_text=True)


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


def test_a_joint_pose_is_replaced_from_joints(app):
    initial = _joint_values()
    initial["shoulder_vertical_left"] = 1.0
    initial["elbow_left"] = 0.5
    initial["turn_head_motor"] = -0.75
    replacement = dict(initial)
    replacement["shoulder_vertical_left"] = 1.2
    replacement["elbow_left"] = 0.9
    replacement["turn_head_motor"] = 0.4

    with app.test_client() as client:
        created = client.post(
            "/pose/joints", json={"name": "Joint Pose To Update", "joints": initial}
        )
        pose_id = created.get_json()["poseId"]
        before = {joint["key"]: joint["rad"] for joint in created.get_json()["joints"]}

        updated = client.patch(f"/pose/{pose_id}/joints", json={"joints": replacement})
        assert updated.status_code == 200, updated.get_data(as_text=True)
        body = updated.get_json()
        read_back = client.get(f"/pose/{pose_id}/joints")

    assert body["poseId"] == pose_id
    assert body["name"] == "Joint Pose To Update"
    stored = {joint["key"]: joint["rad"] for joint in read_back.get_json()["joints"]}
    for key, value in replacement.items():
        assert stored[key] == pytest.approx(value, abs=2e-4), key
    assert stored["shoulder_vertical_left"] != pytest.approx(
        before["shoulder_vertical_left"], abs=2e-4
    )


def test_a_joint_pose_update_refuses_a_protected_calibration_pose(app):
    values = _joint_values()
    with app.app_context():
        calibration = Pose.query.filter_by(name="Calibration").one()
        pose_id = calibration.pose_id

    with app.test_client() as client:
        response = client.patch(f"/pose/{pose_id}/joints", json={"joints": values})

    assert response.status_code == 409


def test_a_joint_pose_update_needs_every_joint(app):
    values = _joint_values()
    with app.test_client() as client:
        pose_id = client.post(
            "/pose/joints", json={"name": "Partial Update Pose", "joints": values}
        ).get_json()["poseId"]
        partial = dict(values)
        partial.pop("wrist_right")
        response = client.patch(f"/pose/{pose_id}/joints", json={"joints": partial})

    assert response.status_code == 400
    assert "wrist_right" in response.get_json()["error"]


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


# --- POST /joints/<key>/verify -------------------------------------------

#: The twelve joints that move a finger or a thumb, so a hand check is due for each.
HAND_JOINT_KEYS = {
    "index_left_stretch",
    "index_right_stretch",
    "middle_left_stretch",
    "middle_right_stretch",
    "pinky_left_stretch",
    "pinky_right_stretch",
    "ring_left_stretch",
    "ring_right_stretch",
    "thumb_left_opposition",
    "thumb_left_stretch",
    "thumb_right_opposition",
    "thumb_right_stretch",
}

ALL_CHECKS = {"step": True, "zero": True, "min": True, "max": True, "hands": True}


def _calibration(app, key: str) -> JointCalibration:
    with app.app_context():
        calibration = db.session.get(JointCalibration, key)
        db.session.expunge(calibration)
        return calibration


def _verify(client, key: str, body: dict | None = None):
    return client.post(f"/joints/{key}/verify", json=body or {"checks": ALL_CHECKS})


def test_the_twelve_hand_joints_are_the_finger_and_thumb_keys():
    """The set the gate asks for a hand check on, held to the release's own keys."""
    assert {
        key for key in ACCEPTED_DEGREES if key.endswith(("_stretch", "_opposition"))
    } == HAND_JOINT_KEYS
    for key in ACCEPTED_DEGREES:
        assert joint_api_service.is_hand_joint(key) is (key in HAND_JOINT_KEYS)


def test_verify_records_the_verdict_and_its_shape(advanced):
    with advanced.test_client() as client:
        response = _verify(
            client,
            "wrist_left",
            {
                "checks": ALL_CHECKS,
                "operator": "Ada",
                "note": "measured on the bench",
            },
        )

    assert response.status_code == 200, response.get_data(as_text=True)
    body = response.get_json()
    assert set(body) == {"key", "verified", "verifiedAt"}
    assert body["key"] == "wrist_left"
    assert body["verified"] is True
    assert body["verifiedAt"].endswith("+00:00")

    calibration = _calibration(advanced, "wrist_left")
    assert calibration.verified is True
    assert calibration.verified_at is not None
    assert calibration.verified_at == calibration.updated_at
    # The verdict is what was written; the measurement is left alone.
    assert calibration.offset_rad == 0.0
    assert calibration.direction == 1
    assert calibration.curve is None


def test_verify_keeps_the_measurement_it_confirms(advanced):
    """A verification marks the row verified; it does not re-measure the joint."""
    with advanced.app_context():
        calibration = db.session.get(JointCalibration, "elbow_left")
        calibration.offset_rad = 0.0123
        calibration.direction = -1
        calibration.active_cable_length_mm = 141.0
        db.session.commit()

    with advanced.test_client() as client:
        assert _verify(client, "elbow_left").status_code == 200

    kept = _calibration(advanced, "elbow_left")
    assert kept.offset_rad == 0.0123
    assert kept.direction == -1
    assert kept.active_cable_length_mm == 141.0
    assert kept.verified is True


def test_a_verified_joint_is_served_as_verified(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "tilt_forward_motor").status_code == 200
        joints = _joints_by_key(client)

    assert joints["tilt_forward_motor"]["verified"] is True


@pytest.mark.parametrize("check", ["step", "zero", "min", "max"])
def test_verify_refuses_a_false_core_check(advanced, check):
    checks = dict(ALL_CHECKS, **{check: False})
    with advanced.test_client() as client:
        response = _verify(client, "elbow_right", {"checks": checks})

    assert response.status_code == 422
    assert check in response.get_json()["error"]
    assert _calibration(advanced, "elbow_right").verified is False


@pytest.mark.parametrize("check", ["step", "zero", "min", "max"])
def test_verify_refuses_a_missing_core_check(advanced, check):
    checks = {name: True for name in ALL_CHECKS if name != check}
    with advanced.test_client() as client:
        response = _verify(client, "shoulder_vertical_left", {"checks": checks})

    assert response.status_code == 422
    assert check in response.get_json()["error"]
    assert _calibration(advanced, "shoulder_vertical_left").verified is False


def test_verify_refuses_a_false_hand_check_on_a_hand_joint(advanced):
    checks = dict(ALL_CHECKS, hands=False)
    with advanced.test_client() as client:
        response = _verify(client, "index_left_stretch", {"checks": checks})

    assert response.status_code == 422
    assert "hands" in response.get_json()["error"]
    assert _calibration(advanced, "index_left_stretch").verified is False


def test_verify_refuses_a_missing_hand_check_on_a_hand_joint(advanced):
    checks = {name: True for name in ALL_CHECKS if name != "hands"}
    with advanced.test_client() as client:
        response = _verify(client, "thumb_right_opposition", {"checks": checks})

    assert response.status_code == 422
    assert "hands" in response.get_json()["error"]
    assert _calibration(advanced, "thumb_right_opposition").verified is False


def test_a_non_hand_joint_needs_no_hand_check(advanced):
    checks = {name: True for name in ALL_CHECKS if name != "hands"}
    with advanced.test_client() as client:
        response = _verify(client, "turn_head_motor", {"checks": checks})

    assert response.status_code == 200, response.get_data(as_text=True)
    assert _calibration(advanced, "turn_head_motor").verified is True


def test_a_reported_false_check_is_refused_even_when_optional(advanced):
    """A joint's verification is the operator's verdict; a failed check is not a pass."""
    checks = {name: True for name in ALL_CHECKS if name != "hands"} | {"hands": False}
    with advanced.test_client() as client:
        response = _verify(client, "tilt_forward_motor", {"checks": checks})

    assert response.status_code == 422
    assert "hands" in response.get_json()["error"]
    assert _calibration(advanced, "tilt_forward_motor").verified is False


def test_verify_refuses_a_body_without_a_checks_object(advanced):
    for body in ({}, {"checks": None}, {"checks": True}, {"checks": []}, {"note": "x"}):
        with advanced.test_client() as client:
            response = client.post("/joints/elbow_left/verify", json=body)

        assert response.status_code == 422, body
        assert "checks" in response.get_json()["error"]
    assert _calibration(advanced, "elbow_left").verified is False


def test_verify_refuses_a_body_that_is_not_an_object(advanced):
    with advanced.test_client() as client:
        response = client.post(
            "/joints/elbow_left/verify", json=[{"checks": ALL_CHECKS}]
        )

    assert response.status_code == 400
    assert "error" in response.get_json()
    assert _calibration(advanced, "elbow_left").verified is False


def test_a_refused_verification_leaves_an_earlier_verdict_alone(advanced):
    """A joint already measured stays verified when a later attempt is refused."""
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        first = _calibration(advanced, "wrist_left").verified_at
        refused = _verify(client, "wrist_left", {"checks": dict(ALL_CHECKS, min=False)})

    assert refused.status_code == 422
    kept = _calibration(advanced, "wrist_left")
    assert kept.verified is True
    assert kept.verified_at == first


def test_verify_an_unknown_joint_is_not_found(advanced):
    with advanced.test_client() as client:
        response = _verify(client, "elbow_extra")

    assert response.status_code == 404
    assert "elbow_extra" in response.get_json()["error"]


def test_the_verify_route_is_also_served_under_api_v1(advanced):
    with advanced.test_client() as client:
        response = client.post(
            "/api/v1/joints/wrist_right/verify", json={"checks": ALL_CHECKS}
        )

    assert response.status_code == 200, response.get_data(as_text=True)
    assert _calibration(advanced, "wrist_right").verified is True


# --- DELETE /joints/<key>/verify -----------------------------------------


def test_revoke_withdraws_the_verdict_and_keeps_the_measurement(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_right").status_code == 200
        response = client.delete("/joints/wrist_right/verify")

    assert response.status_code == 200, response.get_data(as_text=True)
    assert response.get_json() == {"key": "wrist_right", "verified": False}

    calibration = _calibration(advanced, "wrist_right")
    assert calibration.verified is False
    assert calibration.verified_at is None
    assert calibration.offset_rad == 0.0


def test_a_revoked_joint_is_served_as_unverified(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "elbow_left").status_code == 200
        assert client.delete("/joints/elbow_left/verify").status_code == 200
        joints = _joints_by_key(client)

    assert joints["elbow_left"]["verified"] is False


def test_revoke_an_unknown_joint_is_not_found(advanced):
    with advanced.test_client() as client:
        response = client.delete("/joints/elbow_extra/verify")

    assert response.status_code == 404
    assert "elbow_extra" in response.get_json()["error"]


def test_a_reseed_keeps_the_verification(advanced):
    """A reinstall restores the release rows and leaves what was measured, verdict too."""
    from service.joint_service import seed_joint_data

    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200

    with advanced.app_context():
        seed_joint_data(db.session)
        db.session.commit()

    calibration = _calibration(advanced, "wrist_left")
    assert calibration.verified is True
    assert calibration.verified_at is not None


# --- POST /joints/validate -----------------------------------------------


def _validated(client, values: dict):
    return client.post("/joints/validate", json={"values": values})


def test_validate_accepts_a_verified_joint_inside_its_range(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        response = _validated(client, {"wrist_left": 0.0})

    assert response.status_code == 200, response.get_data(as_text=True)
    assert response.get_json() == {"ok": True}


def test_validate_accepts_many_verified_joints(advanced):
    with advanced.test_client() as client:
        for key in ("wrist_left", "elbow_left", "index_right_stretch"):
            assert _verify(client, key).status_code == 200
        response = _validated(
            client,
            {
                "wrist_left": math.radians(29.0),
                "elbow_left": math.radians(134.0),
                "index_right_stretch": 0.0,
            },
        )

    assert response.status_code == 200, response.get_data(as_text=True)
    assert response.get_json() == {"ok": True}


def test_validate_refuses_an_unverified_joint(advanced):
    with advanced.test_client() as client:
        response = _validated(client, {"turn_head_motor": 0.0})

    assert response.status_code == 409
    assert response.get_json() == {"error": "unverified", "joint": "turn_head_motor"}


def test_validate_refuses_out_of_range_with_the_limits(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        # pib5advanced accepts +-30 degrees of wrist travel; this is 60.
        response = _validated(client, {"wrist_left": math.radians(60.0)})

    assert response.status_code == 422
    body = response.get_json()
    assert body["error"] == "out_of_range"
    assert body["joint"] == "wrist_left"
    assert body["min"] == pytest.approx(math.radians(-30.0), abs=1e-5)
    assert body["max"] == pytest.approx(math.radians(30.0), abs=1e-5)


@pytest.mark.parametrize("value", [math.radians(-30.0002), math.radians(30.0002)])
def test_validate_refuses_either_side_of_the_range(advanced, value):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_right").status_code == 200
        response = _validated(client, {"wrist_right": value})

    assert response.status_code == 422
    assert response.get_json()["joint"] == "wrist_right"


def test_validate_reports_the_first_failing_joint_in_request_order(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        response = _validated(
            client,
            {"wrist_left": 0.0, "elbow_left": 0.0, "wrist_right": 0.0},
        )

    assert response.status_code == 409
    assert response.get_json() == {"error": "unverified", "joint": "elbow_left"}


def test_validate_refuses_an_unknown_joint(advanced):
    with advanced.test_client() as client:
        response = _validated(client, {"elbow_extra": 0.0})

    assert response.status_code == 400
    assert "elbow_extra" in response.get_json()["error"]


@pytest.mark.parametrize("value", ["0.0", None, True, [0.0], {"rad": 0.0}])
def test_validate_refuses_a_non_numeric_value(advanced, value):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        response = _validated(client, {"wrist_left": value})

    assert response.status_code == 400
    assert "wrist_left" in response.get_json()["error"]


@pytest.mark.parametrize(
    "body",
    [
        {},
        {"values": None},
        {"values": {}},
        {"values": []},
        {"values": "wrist_left"},
        [],
        None,
    ],
)
def test_validate_refuses_a_malformed_body(advanced, body):
    with advanced.test_client() as client:
        response = client.post("/joints/validate", json=body)

    assert response.status_code == 400, body
    assert "error" in response.get_json()


def test_validate_changes_no_row(advanced):
    """The gate answers a question; it does not verify, revoke or move anything."""
    with advanced.app_context():
        before = {
            calibration.joint_key: (
                calibration.verified,
                calibration.verified_at,
                calibration.updated_at,
                calibration.offset_rad,
            )
            for calibration in JointCalibration.query.all()
        }

    with advanced.test_client() as client:
        assert _validated(client, {"turn_head_motor": 0.0}).status_code == 409

    with advanced.app_context():
        after = {
            calibration.joint_key: (
                calibration.verified,
                calibration.verified_at,
                calibration.updated_at,
                calibration.offset_rad,
            )
            for calibration in JointCalibration.query.all()
        }

    assert after == before


def test_the_validate_route_is_also_served_under_api_v1(advanced):
    with advanced.test_client() as client:
        assert _verify(client, "wrist_left").status_code == 200
        response = client.post(
            "/api/v1/joints/validate", json={"values": {"wrist_left": 0.0}}
        )

    assert response.status_code == 200
    assert response.get_json() == {"ok": True}

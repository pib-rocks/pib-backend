"""Device-free checks of the wrist linkage, Flask and the motor table."""

import math
import sys
from pathlib import Path

import pytest

from app.app import db
from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from model.pose_model import Pose
from pib_joint_curve import CurveError, JointCurve
from service.system_property_service import HARDWARE_VARIANT_KEY, set_property
from tools.wrist_preview import (
    BEND,
    ROD,
    TRAVEL,
    WRIST_X,
    WRIST_Y,
    cad_points,
    crank_phase,
    turning_points,
    wrist_bend,
    wrist_points,
)

sys.path.insert(
    0, str(Path(__file__).resolve().parents[2] / "ros_packages/motors/pib_motors")
)
from pib_motors.joint_table import JointTableError, load_joint_table  # noqa: E402

# Artificial calibration for exercising the nominal slider end stops.
SYNTHETIC = (-TRAVEL, 0.0, TRAVEL)


@pytest.mark.parametrize(
    "motor_deg,pin,lever,measured_deg",
    [
        (0.0, (0.06890340, 5.99961592), (0.00001224, 12.00008863), 0.0),
        (45.0, (4.29108000, 4.19365592), (4.25333144, 11.22089566), -20.75934954),
    ],
)
def test_left_edu_matches_independent_onshape_exports(
    motor_deg, pin, lever, measured_deg
):
    # Left Edu neutral and +45° URDFs. Determine the bend from the palm pin
    # independently of the joint limits and the sampled inverse.
    curve = JointCurve.parse("wrist_left", cad_points("left"))
    phase = math.atan2(pin[1], pin[0])
    measured = math.radians(measured_deg)
    palm_pin = WRIST_X + lever[0], WRIST_Y + lever[1]
    assert math.dist(pin, palm_pin) == pytest.approx(ROD, abs=0.001)
    assert math.degrees(crank_phase(0) - phase) == pytest.approx(motor_deg, abs=0.001)
    assert math.degrees(math.atan2(-lever[0], lever[1])) == pytest.approx(
        measured_deg, abs=0.001
    )
    assert math.degrees(curve.joint_at(math.radians(motor_deg))) == pytest.approx(
        measured_deg, abs=0.001
    )
    assert math.degrees(curve.motor_at(measured)) == pytest.approx(motor_deg, abs=0.001)


def test_reindexing_the_exported_advanced_crank_matches_edu():
    # Positions from the pre-correction left Advanced exports. Compare the
    # physical crank at equal motor readings, not equal distance from straight.
    for motor, x, y, old_bend in [
        (-3.30854479, 0.27743797, -5.99358204, 0),
        (41.69138855, -4.04192258, -4.43428031, 20.394003),
    ]:
        old_phase = math.atan2(y, x)
        assert math.degrees(wrist_bend(old_phase)) == pytest.approx(old_bend, abs=0.001)
        corrected_neutral = old_phase + math.pi + math.radians(motor)
        assert math.degrees(corrected_neutral - crank_phase(0)) == pytest.approx(
            0, abs=0.001
        )
        assert math.degrees(wrist_bend(corrected_neutral)) == pytest.approx(
            0, abs=0.001
        )
        assert math.degrees(
            wrist_bend(corrected_neutral - math.pi / 4)
        ) == pytest.approx(-20.75935, abs=0.001)


@pytest.mark.parametrize("side,sign", [("left", -1), ("right", 1)])
def test_cad_arc_is_invertible_and_rounds_inwards(side, sign):
    curve = JointCurve.parse("wrist_" + side, cad_points(side))
    low, high = turning_points()
    assert tuple(map(math.degrees, (low, high))) == pytest.approx(
        (-89.15655, 90.86391), abs=0.00001
    )
    neutral = crank_phase(0)
    # The same wrist target can occur twice. The return arc is never accepted.
    assert wrist_bend(neutral + low) < wrist_bend(neutral + low - 0.001)
    assert wrist_bend(neutral + high) > wrist_bend(neutral + high + 0.001)
    for invalid in (-88.90, -89.16, -90, 90.01, 360, math.nan, math.inf):
        with pytest.raises(CurveError):
            curve.joint_at(sign * math.radians(invalid))
    for invalid in (-BEND, BEND):
        with pytest.raises(CurveError):
            curve.motor_at(invalid)
    assert math.degrees(curve.points[0][1]) == pytest.approx(-88.89 * sign)
    assert math.degrees(curve.points[-1][1]) == pytest.approx(90 * sign)
    start, end = curve.points[0][0], curve.points[-1][0]
    assert -BEND <= start < math.radians(-29.999)
    assert math.radians(29.996) < end <= BEND
    for i in range(6001):
        target = start + (end - start) * i / 6000 if i < 6000 else end
        motor = curve.motor_at(target)
        exact = sign * (crank_phase(target) - neutral)
        assert abs(math.degrees(motor - exact)) < 0.0014
        rounded = math.radians(round(math.degrees(motor) * 100) / 100)
        assert abs(math.degrees(curve.joint_at(rounded) - target)) < 0.003
        assert abs(math.degrees(wrist_bend(neutral + sign * rounded) - target)) < 0.003
    for tick in range(-8889, 9001):
        crank = math.radians(tick / 100)
        assert (
            abs(
                math.degrees(curve.joint_at(sign * crank) - wrist_bend(neutral + crank))
            )
            < 0.0004
        )


def _check_saved_wrists(app, client, table, values):
    created = client.post("/pose/joints", json={"name": "Wrist test", "joints": values})
    assert created.status_code == 201, created.get_data(as_text=True)
    pose_id = created.get_json()["poseId"]
    read = client.get(f"/pose/{pose_id}/joints").get_json()
    feedback = {j["key"]: j["rad"] for j in read["joints"]}
    with app.app_context():
        pose = Pose.query.filter_by(pose_id=pose_id).one()
        stored = {p.motor_name: p.position for p in pose.motor_positions}
    for key in ("wrist_left", "wrist_right"):
        assert stored[key] == table.joint_to_motor_centideg(key, values[key])
        assert feedback[key] == pytest.approx(
            table.motor_to_joint_rad(key, stored[key])
        )
        assert feedback[key] == pytest.approx(values[key], abs=math.radians(0.003))
    return stored["wrist_left"], stored["wrist_right"]


@pytest.mark.parametrize("variant", ["pib5edu", "pib5advanced"])
def test_onshape_references_through_slider_and_driver(app, variant):
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, variant, "command")
        for side in ("left", "right"):
            name = "wrist_" + side
            calibration = db.session.get(JointCalibration, name)
            assert not db.session.get(JointDefinition, name).curve
            assert not calibration.curve
            calibration.curve = cad_points(side)
        db.session.commit()
        table = load_joint_table(db.engine.url.database, variant)
    with app.test_client() as client:
        limits = {j["key"]: j for j in client.get("/joints").get_json()["joints"]}
        for side, sign in (("left", -1), ("right", 1)):
            name = "wrist_" + side
            for value, expected in [
                (limits[name]["minRad"], -8889 * sign),
                (0, 0),
                (math.radians(-20.75935), -4500 * sign),
                (limits[name]["maxRad"], 9000 * sign),
            ]:
                assert (
                    client.post(
                        "/joints/validate", json={"values": {name: value}}
                    ).status_code
                    == 200
                )
                assert table.joint_to_motor_centideg("dof_" + name, value) == expected
                assert table.motor_to_joint_rad(name, expected) == pytest.approx(
                    value, abs=math.radians(0.001)
                )
            for value in (-BEND, BEND):
                assert (
                    client.post(
                        "/joints/validate", json={"values": {name: value}}
                    ).status_code
                    == 422
                )
                with pytest.raises(JointTableError):
                    table.joint_to_motor_centideg(name, value)
            with pytest.raises(JointTableError):
                table.motor_to_joint_rad(name, -9000 * sign)
        values = {key: 0.0 for key in limits}
        values.update(
            wrist_left=math.radians(-20.75935), wrist_right=math.radians(-20.75935)
        )
        assert _check_saved_wrists(app, client, table, values) == (4500, -4500)


@pytest.mark.parametrize(
    "crank, expected",
    [(-90, -29.9965738), (-45, -20.75940), (0, 0), (45, 20.65945), (90, 29.9964747)],
)
def test_unscaled_crank_matches_earlier_linkage_preview(crank, expected):
    phase = crank_phase(0) + math.radians(crank)
    assert math.degrees(wrist_bend(phase)) == pytest.approx(expected, abs=1e-5)


@pytest.mark.parametrize(
    "crank_pin, lever_pin",
    [
        ((0.0689034, 5.9996000), (-0.0000441, 12.0000000)),
        ((0.7962049, 5.9469314), (0.7283240, 11.9779027)),
    ],
)
def test_left_and_right_cad_pivots(crank_pin, lever_pin):
    # Projected pivot offsets in mm from pib-3d 6df75d9, before normalisation.
    # These are two poses in the original URDF, independent of the sampled curve.
    phase = math.atan2(crank_pin[1], crank_pin[0])
    bend = math.atan2(-lever_pin[0], lever_pin[1])
    assert wrist_bend(phase) == pytest.approx(bend, abs=math.radians(0.001))
    assert crank_phase(bend) == pytest.approx(phase, abs=math.radians(0.001))


def test_inverse_uses_only_the_branch_through_neutral():
    zero = crank_phase(0)
    # The other -30° solution is beyond the turning point near -89.16°.
    assert math.degrees(crank_phase(-BEND) - zero) == pytest.approx(-88.89847)
    assert math.degrees(crank_phase(BEND) - zero) == pytest.approx(90.78083)
    curve = JointCurve.parse("wrist_left", wrist_points(SYNTHETIC))
    assert curve.motor_at(-BEND) == -TRAVEL
    assert curve.motor_at(0) == 0
    assert curve.motor_at(BEND) == TRAVEL
    previous = -math.inf
    for i in range(-3000, 3001):
        joint = math.radians(i / 100)
        arc = crank_phase(math.copysign(BEND, joint)) - zero
        expected = (crank_phase(joint) - zero) * TRAVEL / abs(arc)
        motor = curve.motor_at(joint)
        assert motor > previous
        previous = motor
        assert motor == pytest.approx(expected, abs=math.radians(0.005))
        assert curve.joint_at(motor) == pytest.approx(joint, abs=1e-12)
        rounded = math.radians(round(math.degrees(motor) * 100) / 100)
        assert abs(curve.joint_at(rounded) - joint) < math.radians(0.003)


@pytest.mark.parametrize("value", [-math.inf, math.inf, math.nan, -1.001, 1.001])
def test_outside_the_arc_is_never_wrapped_or_extrapolated(value):
    curve = JointCurve.parse("wrist_right", wrist_points(SYNTHETIC))
    with pytest.raises(ValueError):
        crank_phase(BEND * value)
    with pytest.raises(CurveError):
        curve.motor_at(BEND * value)
    with pytest.raises(CurveError):
        curve.joint_at(TRAVEL * value)


@pytest.mark.parametrize(
    "anchors",
    [(-91, 0, 90), (-90, 10, 5), (10, 10, 10), (0, math.nan, 1), (-90, 0, 87.135)],
)
def test_invalid_anchors_are_refused(anchors):
    with pytest.raises(ValueError):
        wrist_points(tuple(map(math.radians, anchors)))


@pytest.mark.parametrize(
    "bad",
    [
        [[0, 1], [1, 1]],
        [[0, 2], [1, 1], [2, 1]],
        [[0, 0], [1, 1], [2, 0]],
        [[0, 0], [0, 1]],
        [[0, 0], [1, math.nan]],
        [[0, 0], [1, True]],
        {"invalid": []},
    ],
)
def test_invalid_curve_is_a_named_failure(bad):
    with pytest.raises(CurveError, match="wrist_left"):
        JointCurve.parse("wrist_left", bad)


@pytest.mark.parametrize("variant", ["pib5edu", "pib5advanced"])
def test_slider_driver_feedback_and_stored_poses_agree(app, variant):
    keys = ("wrist_left", "wrist_right")
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, variant, "command")
        for key in keys:
            row = db.session.get(JointCalibration, key)
            assert row.curve is None  # The release does not install a prototype.
            row.curve = wrist_points(SYNTHETIC)
        db.session.commit()
        table = load_joint_table(db.engine.url.database, variant)

    with app.test_client() as client:
        body = client.get("/joints").get_json()
        assert body["variant"] == variant
        joints = {joint["key"]: joint for joint in body["joints"]}
        assert len(joints) == 26
        for key in keys:
            assert joints[key]["minRad"] == -BEND
            assert joints[key]["maxRad"] == BEND
            motor = table.joint(key).binding
            assert motor.motor_soft_min_rad == pytest.approx(-TRAVEL)
            assert motor.motor_soft_max_rad == pytest.approx(TRAVEL)
            for bend, expected in [
                (-30, -9000),
                (-15, -3149),
                (0, 0),
                (15, 3095),
                (30, 9000),
            ]:
                command = table.joint_to_motor_centideg(
                    "dof_" + key, math.radians(bend)
                )
                assert command == expected
                assert math.degrees(
                    table.motor_to_joint_rad(key, command)
                ) == pytest.approx(bend, abs=0.003)
            with pytest.raises(JointTableError):
                table.motor_to_joint_rad(key, 9001)
            with pytest.raises(JointTableError):
                table.joint_to_motor_centideg(key, BEND + 1e-7)
        assert (
            client.post(
                "/joints/validate", json={"values": {"wrist_left": BEND}}
            ).status_code
            == 200
        )
        assert (
            client.post(
                "/joints/validate", json={"values": {"wrist_left": BEND + 1e-7}}
            ).status_code
            == 422
        )
        values = {key: 0.0 for key in joints}
        values.update(wrist_left=math.radians(15), wrist_right=-BEND)
        assert _check_saved_wrists(app, client, table, values) == (3095, -9000)


def test_reversed_wrist_with_offset_and_narrower_servo_limits(app):
    key = "wrist_left"
    with app.app_context():
        definition = db.session.get(JointDefinition, key)
        definition.curve = wrist_points(SYNTHETIC)
        calibration = db.session.get(JointCalibration, key)
        calibration.curve = wrist_points(tuple(map(math.radians, (86, 2, -88))))
        # A stored curve already contains the sign and zero. Never apply them twice.
        calibration.direction = -1
        calibration.offset_rad = math.radians(2)
        binding = db.session.get(VariantBinding, ("pib5edu", key))
        binding.motor_soft_min_rad = math.radians(-60)
        db.session.commit()
        table = load_joint_table(db.engine.url.database, "pib5edu")
    with app.test_client() as client:
        joints = client.get("/joints").get_json()["joints"]
        wrist = next(j for j in joints if j["key"] == key)
        assert wrist["minRad"] == -BEND
        assert 0 < wrist["maxRad"] < BEND
        assert wrist["maxRad"] == pytest.approx(table.motor_to_joint_rad(key, -6000))
        assert table.joint_to_motor_centideg(key, -BEND) == 8600
        assert table.joint_to_motor_centideg(key, 0) == 200
        assert table.motor_to_joint_rad(key, 200) == pytest.approx(0)
        assert table.joint_to_motor_centideg(key, wrist["maxRad"]) == -6000
        assert (
            client.post("/joints/validate", json={"values": {key: BEND}}).status_code
            == 422
        )


def test_pose_round_trip_at_a_fractional_motor_stop(app):
    with app.app_context():
        db.session.get(JointCalibration, "wrist_left").curve = wrist_points(
            tuple(map(math.radians, (-84, -1, 83.5)))
        )
        db.session.commit()
        values = {row.key: 0.0 for row in JointDefinition.query.all()}
        values["wrist_left"] = BEND
    with app.test_client() as client:
        response = client.post(
            "/pose/joints", json={"name": "At the stop", "joints": values}
        )
        assert response.status_code == 201
        angles = {row["key"]: row["rad"] for row in response.get_json()["joints"]}
        assert angles["wrist_left"] == BEND


def test_bad_calibration_fails_closed_in_api_and_driver(app):
    with app.app_context():
        db.session.get(JointCalibration, "wrist_right").curve = [[0, 1], [1, 1]]
        db.session.commit()
        with pytest.raises(JointTableError, match="wrist_right"):
            load_joint_table(db.engine.url.database, "pib5edu")
    with app.test_client() as client:
        response = client.get("/joints")
        assert response.status_code == 500
        assert "wrist_right" in response.get_json()["error"]


def test_reloading_replaces_the_curve_and_preserves_a_valid_table_on_error(app):
    key = "wrist_left"
    with app.app_context():
        calibration = db.session.get(JointCalibration, key)
        calibration.curve = wrist_points(SYNTHETIC)
        db.session.commit()
        table = load_joint_table(db.engine.url.database, "pib5edu")
        assert table.joint_to_motor_centideg(key, BEND) == 9000
        curve = table.joint(key).curve
        table.reload()
        assert table.joint(key).curve is curve
        calibration.curve = wrist_points((TRAVEL, 0, -TRAVEL))
        db.session.commit()
        table.reload()
        assert table.joint_to_motor_centideg(key, BEND) == -9000
        calibration.curve = [[0, 0], [1, 0]]
        db.session.commit()
        with pytest.raises(JointTableError, match=key):
            table.reload()
        assert table.joint_to_motor_centideg(key, BEND) == -9000

"""Exercise the hand curves in isolation and through the real API and driver table."""

import json
import math
import sys
from pathlib import Path

import pytest
from click.testing import CliRunner

from app.app import db
from commands import seed_db
from model.joint_model import JointCalibration, VariantBinding
from model.pose_model import Pose
from pib_joint_curve import CurveError
from tools.finger_preview import (
    DRIVES,
    main,
    nominal_curve,
    read_calibration,
    spool_radius_mm,
)

sys.path.insert(
    0, str(Path(__file__).resolve().parents[2] / "ros_packages/motors/pib_motors")
)
from pib_motors.feetech_actuator import (
    centideg_to_ticks,
    ticks_to_centideg,
)  # noqa: E402
from pib_motors.joint_table import JointTableError, load_joint_table  # noqa: E402

EDU, ADV = "pib5edu", "pib5advanced"
FLEX, OPPOSE = "thumb_left_stretch", "thumb_left_opposition"


@pytest.mark.parametrize("variant,travel", [(EDU, 180), (ADV, 360)])
@pytest.mark.parametrize("key", DRIVES)
def test_nominal_round_trip_for_each_hand_drive(variant, travel, key):
    curve = nominal_curve(variant, key)
    span = 120 if key.endswith("opposition") else 90
    # Off-grid targets exercise centidegree rounding for both nominal ranges.
    steps = 10007
    for i in range(steps + 1):
        joint = math.radians(span * i / steps)
        motor = math.degrees(curve.motor_at(joint))
        assert abs(motor - (i / steps - 0.5) * travel) < 1e-10
        feedback = curve.joint_at(math.radians(round(motor * 100) / 100))
        assert abs(math.degrees(feedback - joint)) <= 0.005 * span / travel
    for invalid in (-0.01, span + 0.01, math.nan, math.inf):
        with pytest.raises(CurveError):
            curve.motor_at(math.radians(invalid))
    for invalid in (-travel / 2 - 0.01, travel / 2 + 0.01, 360, math.nan):
        with pytest.raises(CurveError):
            curve.joint_at(math.radians(invalid))


def test_spool_take_up_at_the_cable_centreline():
    for key in DRIVES:
        expected = 63.460
        if key.endswith("opposition"):
            expected = 32.987
        elif key.startswith("thumb"):
            expected = 43.354
        assert math.pi * spool_radius_mm(EDU, key) == pytest.approx(
            expected, abs=0.0005
        )
        assert math.tau * spool_radius_mm(ADV, key) == pytest.approx(63.460, abs=0.0005)
    assert spool_radius_mm(ADV, FLEX, 0.6) == pytest.approx(10)
    with pytest.raises(ValueError):
        spool_radius_mm(ADV, FLEX, -1)


def _profile(tmp_path, drives):
    path = tmp_path / "hand.json"
    path.write_text(json.dumps({"variant": ADV, "drives_deg": drives}))
    return path


def test_preview_does_not_wrap_or_reapply_offsets(tmp_path, monkeypatch, capsys):
    path = _profile(tmp_path, {OPPOSE: [[0, 78], [120, -42]]})
    args = ["preview", ADV, OPPOSE, "--calibration", str(path)]
    monkeypatch.setattr(sys, "argv", [*args, "--joint", "60"])
    main()
    assert capsys.readouterr().out.splitlines()[-1] == "60.00000,18.00,60.00000,10.577"
    monkeypatch.setattr(sys, "argv", [*args, "--motor", "18"])
    main()
    assert capsys.readouterr().out.splitlines()[-1] == "18.00000,60.00000,10.577"
    monkeypatch.setattr(sys, "argv", [*args, "--motor", "78.01"])
    with pytest.raises(SystemExit) as exc:
        main()
    assert exc.value.code == 2
    assert not capsys.readouterr().out
    monkeypatch.setattr(sys, "argv", ["preview", ADV, OPPOSE])
    main()
    captured = capsys.readouterr()
    assert "Nominal preview" in captured.err
    assert captured.out.splitlines()[1:] == [
        "0.00000,-180.00,0.00000,0.000",
        "60.00000,0.00,60.00000,31.730",
        "120.00000,180.00,120.00000,63.460",
    ]


@pytest.mark.parametrize(
    "pairs",
    [
        None,
        [],
        [[0, 0]],
        [[0, -181], [90, 0]],
        [[0, 0], [89, 80]],
        [[1, 0], [90, 90]],
        [[0, -75], [45, 80], [90, 70]],
        [[0, 60], [45, 60], [90, -60]],
        [[0, -90], [0, -80], [90, 90]],
        [[0, True], [90, 60]],
        [[0, -60], [90, math.inf]],
        [[0, 0], [90, 76.005]],
    ],
)
def test_refuse_bad_measurements(tmp_path, pairs):
    with pytest.raises(ValueError, match=FLEX):
        read_calibration(_profile(tmp_path, {FLEX: pairs}), ADV)


def test_never_substitute_a_different_variant_or_drive(tmp_path, monkeypatch, capsys):
    path = _profile(tmp_path, {FLEX: [[0, -100], [90, 45]]})
    with pytest.raises(ValueError, match=EDU):
        read_calibration(path, EDU)
    monkeypatch.setattr(
        sys, "argv", ["preview", ADV, OPPOSE, "--calibration", str(path)]
    )
    with pytest.raises(SystemExit) as exc:
        main()
    assert exc.value.code == 2
    assert "missing measurement" in capsys.readouterr().err
    path.write_text(path.read_text().replace(ADV, EDU))
    with pytest.raises(ValueError, match="range"):
        read_calibration(path, EDU)
    path.write_text('{"variant":"pib5advanced","drives_deg":{"a":[],"a":[]}}')
    with pytest.raises(ValueError, match="duplicate"):
        read_calibration(path, ADV)
    with pytest.raises(ValueError):
        nominal_curve(ADV, "wrist_left")
    with pytest.raises(ValueError):
        nominal_curve("unknown", FLEX)


def _test_table(app, monkeypatch, variant, curves):
    # The app fixture creates a temporary Edu DB. A real Advanced seed is
    # essential here since saving a pose also checks the Motor table.
    with app.app_context():
        if variant == ADV:
            db.drop_all()
            db.create_all()
            monkeypatch.setenv("PIB_HARDWARE_VARIANT", ADV)
            monkeypatch.setattr(
                "commands._create_chat_data_and_assistant", lambda: None
            )
            result = CliRunner().invoke(seed_db)
            assert result.exit_code == 0, result.output
        for key, curve in curves.items():
            row = db.session.get(JointCalibration, key)
            assert row.curve is None
            row.curve = list(curve.points)
        db.session.commit()
        return load_joint_table(db.engine.url.database, variant)


@pytest.mark.parametrize("variant,stop", [(EDU, 9000), (ADV, 18000)])
def test_all_drives_through_joint_api_pose_storage_and_driver(
    app, monkeypatch, variant, stop
):
    curves = {key: nominal_curve(variant, key) for key in DRIVES}
    table = _test_table(app, monkeypatch, variant, curves)
    assert len(DRIVES) == 12
    assert set(DRIVES) == {
        k for k in table.stable_keys() if k.endswith(("_stretch", "_opposition"))
    }
    with app.test_client() as client:
        body = client.get("/joints").get_json()
        assert body["variant"] == variant
        limits = {row["key"]: row for row in body["joints"]}
        assert len(limits) == 26
        for key, span in DRIVES.items():
            assert limits[key]["minRad"] == 0
            assert limits[key]["maxRad"] == pytest.approx(math.radians(span))
            for fraction, expected in [
                (0, -stop),
                (0.125, -3 * stop // 4),
                (0.5, 0),
                (1, stop),
            ]:
                target = math.radians(span * fraction)
                assert table.joint_to_motor_centideg("dof_" + key, target) == expected
                assert table.motor_to_joint_rad(key, expected) == pytest.approx(target)
                if variant == ADV:
                    sign = table.joint(key).binding.polarity
                    tick = centideg_to_ticks(sign * expected, -stop, stop)
                    reading = sign * ticks_to_centideg(tick)
                    assert table.motor_to_joint_rad(key, reading) == pytest.approx(
                        target, abs=math.radians(0.031)
                    )
            with pytest.raises(JointTableError):
                table.motor_to_joint_rad(key, stop + 1)
        for fraction in (0, 0.5, 1):
            joints = dict.fromkeys(limits, 0.0)
            joints.update(
                {key: math.radians(span * fraction) for key, span in DRIVES.items()}
            )
            saved = client.post(
                "/pose/joints", json={"name": f"Hand {fraction}", "joints": joints}
            )
            assert saved.status_code == 201, saved.get_data(as_text=True)
            pose_id = saved.get_json()["poseId"]
            read = client.get(f"/pose/{pose_id}/joints").get_json()
            restored = {j["key"]: j["rad"] for j in read["joints"]}
            with app.app_context():
                pose = Pose.query.filter_by(pose_id=pose_id).one()
                positions = {p.motor_name: p.position for p in pose.motor_positions}
            for key in DRIVES:
                assert restored[key] == pytest.approx(joints[key])
                assert positions[key] == (2 * fraction - 1) * stop


def test_short_independent_thumb_ranges_and_tighter_limit(app, monkeypatch, tmp_path):
    # Synthetic endpoints with offset, reversal and an intermediate reading.
    path = _profile(
        tmp_path,
        {
            FLEX: [[0, -65], [45, -7.5], [90, 75]],
            OPPOSE: [[0, 78], [120, -42]],
        },
    )
    curves = read_calibration(path, ADV)
    table = _test_table(app, monkeypatch, ADV, curves)
    assert table.joint_to_motor_centideg(FLEX, math.radians(45)) == -750
    assert table.joint_to_motor_centideg(FLEX, math.radians(67.5)) == 3375
    assert table.joint_to_motor_centideg(OPPOSE, math.radians(60)) == 1800
    assert table.motor_to_joint_rad(OPPOSE, -4200) == pytest.approx(math.radians(120))
    assert table.joint("thumb_right_stretch").curve is None
    with app.app_context():
        db.session.get(VariantBinding, (ADV, OPPOSE)).motor_soft_min_rad = math.radians(
            -22
        )
        db.session.commit()
    table.reload()
    with app.test_client() as client:
        limits = {j["key"]: j for j in client.get("/joints").get_json()["joints"]}
        assert math.degrees(limits[OPPOSE]["maxRad"]) == pytest.approx(100)
        assert math.degrees(limits[FLEX]["maxRad"]) == pytest.approx(90)
        assert table.joint_to_motor_centideg(OPPOSE, limits[OPPOSE]["maxRad"]) == -2200
        assert (
            client.post(
                "/joints/validate", json={"values": {OPPOSE: math.radians(101)}}
            ).status_code
            == 422
        )

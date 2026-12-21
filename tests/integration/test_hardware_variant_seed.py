"""Fresh-database seed coverage for the implemented hardware variants."""

import json

import pytest
from click.testing import CliRunner

from app.app import db
from commands import (
    CEREBRA_FULLSCREEN_PROGRAM_NUMBER,
    LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER,
    seed_db,
)
from model.button_program_model import ButtonProgram
from model.controller_model import Controller
from model.motor_model import Motor
from model.motor_position_model import MotorPosition
from model.pose_model import Pose
from model.program_model import Program
from model.system_property_model import SystemProperty
from seed_profiles import get_profile
from service.system_property_service import (
    HARDWARE_VARIANT_KEY,
    MICROPHONE_DESIRED_STATE_KEY,
    set_property,
)
from default_pose_constants import CALIBRATION_POSE_NAME, STARTUP_POSE_NAME


@pytest.mark.parametrize(
    ("variant", "controller_count", "relocated_motors"),
    [
        (
            "pib4edu",
            7,
            {
                "shoulder_vertical_right": (2, 1),
                "shoulder_vertical_left": (2, 9),
                "elbow_left": (3, 8),
                "elbow_right": (1, 8),
            },
        ),
        (
            "pib5edu",
            8,
            {
                "shoulder_vertical_right": (4, 0),
                "shoulder_vertical_left": (4, 1),
                "elbow_left": (4, 2),
                "elbow_right": (4, 3),
            },
        ),
    ],
)
def test_seed_db_uses_selected_hardware_profile(
    app,
    monkeypatch: pytest.MonkeyPatch,
    variant: str,
    controller_count: int,
    relocated_motors: dict[str, tuple[int, int]],
):
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", variant)

    with app.app_context():
        db.session.remove()
        db.drop_all()
        db.create_all()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        assert variant in result.output
        assert Controller.query.count() == controller_count
        assert Motor.query.count() == 26
        stored_variant = db.session.get(SystemProperty, HARDWARE_VARIANT_KEY)
        assert (stored_variant.value, stored_variant.source) == (
            variant,
            "environment",
        )
        desired_state = db.session.get(SystemProperty, MICROPHONE_DESIRED_STATE_KEY)
        desired_document = json.loads(desired_state.value)
        assert desired_document["parameters"] == dict(
            get_profile(variant).microphone_tuning
        )
        assert desired_document["revision"] == 1
        for motor_name, expected_location in relocated_motors.items():
            motor = Motor.query.filter_by(name=motor_name).one()
            assert (motor.controller.number, motor.channel) == expected_location
        # a fresh seed binds the cerebra_fullscreen program to the first LED button
        assert ButtonProgram.query.count() == 3
        buttons = ButtonProgram.query.order_by(ButtonProgram.id).all()
        cerebra_prog = Program.query.filter_by(
            program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER
        ).one()
        assert buttons[0].program_id == cerebra_prog.id
        assert buttons[1].program_id is None
        assert buttons[2].program_id is None
        assert (
            Program.query.filter_by(
                program_number=LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER
            ).first()
            is None
        )


def test_seed_db_unbinds_button_from_legacy_cerebra_toggle_program(app):
    """An already seeded database keeps its rows, but the dead binding goes."""
    with app.app_context():
        legacy = Program(
            name="legacy cerebra toggle",
            code_visual='<xml xmlns="https://developers.google.com/blockly/xml"></xml>',
            program_number=LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER,
        )
        db.session.add(legacy)
        db.session.flush()
        buttons = ButtonProgram.query.order_by(ButtonProgram.id).all()
        assert len(buttons) == 3
        buttons[2].program_id = legacy.id
        db.session.commit()
        programs_before = Program.query.count()
        controllers_before = Controller.query.count()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        assert "already contains data" in result.output
        assert "Unbound 1 button(s)" in result.output
        buttons_after = ButtonProgram.query.order_by(ButtonProgram.id).all()
        cerebra_prog = Program.query.filter_by(
            program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER
        ).one()
        assert buttons_after[0].program_id == cerebra_prog.id
        assert buttons_after[1].program_id is None
        assert buttons_after[2].program_id is None
        assert ButtonProgram.query.count() == 3
        # the program row and everything else is left alone
        assert Program.query.count() == programs_before
        assert Controller.query.count() == controllers_before
        assert (
            Program.query.filter_by(program_number=LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER)
            .one()
            .name
            == "legacy cerebra toggle"
        )


def test_seed_db_on_seeded_database_without_legacy_program_is_quiet(app):
    with app.app_context():
        bindings_before = {
            item.controller_id: item.program_id for item in ButtonProgram.query.all()
        }

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        assert "Unbound" not in result.output
        assert {
            item.controller_id: item.program_id for item in ButtonProgram.query.all()
        } == bindings_before


def test_seed_db_fails_for_variant_without_profile(
    app,
    monkeypatch: pytest.MonkeyPatch,
):
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", "pib3unknown")

    with app.app_context():
        db.session.remove()
        db.drop_all()
        db.create_all()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code != 0
        assert "pib3unknown" in str(result.exception)
        assert "pib4edu" in str(result.exception)
        assert "pib5edu" in str(result.exception)
        assert Controller.query.count() == 0
        assert Motor.query.count() == 0


def _pose_positions(pose_name: str) -> dict[str, int]:
    pose = Pose.query.filter_by(name=pose_name).one()
    return {
        row.motor_name: row.position
        for row in MotorPosition.query.filter_by(pose_id=pose.id)
    }


def test_seed_db_writes_the_measured_pib5edu_startup_pose(app):
    """A fresh pib5edu database seeds the rest pose measured on the robot."""
    with app.app_context():
        db.session.remove()
        db.drop_all()
        db.create_all()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        startup = _pose_positions(STARTUP_POSE_NAME)
        assert startup["elbow_left"] == 1500
        assert startup["elbow_right"] == 1500
        assert startup["shoulder_vertical_left"] == -7000
        assert startup["shoulder_vertical_right"] == -7000
        assert startup["shoulder_horizontal_left"] == -8000
        assert startup["shoulder_horizontal_right"] == -8000
        for motor_name in (
            "thumb_right_opposition",
            "thumb_right_stretch",
            "index_right_stretch",
            "middle_right_stretch",
            "ring_right_stretch",
            "pinky_right_stretch",
            "thumb_left_opposition",
            "thumb_left_stretch",
            "index_left_stretch",
            "middle_left_stretch",
            "ring_left_stretch",
            "pinky_left_stretch",
        ):
            assert startup[motor_name] == -9000, motor_name
        assert startup["turn_head_motor"] == 0
        assert startup["tilt_forward_motor"] == 0
        assert startup["wrist_left"] == 0
        assert startup["wrist_right"] == 0
        assert set(_pose_positions(CALIBRATION_POSE_NAME).values()) == {0}


@pytest.mark.parametrize("variant", ["pib4edu", "pib5advanced", "pib5museum"])
def test_seed_db_keeps_the_neutral_startup_pose_for_the_other_variants(
    app,
    monkeypatch: pytest.MonkeyPatch,
    variant: str,
):
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", variant)

    with app.app_context():
        db.session.remove()
        db.drop_all()
        db.create_all()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        startup = _pose_positions(STARTUP_POSE_NAME)
        assert startup
        assert set(startup.values()) == {0}


def test_the_legacy_startup_migration_only_touches_the_shoulder_motors(app):
    """The pib5advanced shoulder migration must not zero a finger rest position."""
    with app.app_context():
        set_property(HARDWARE_VARIANT_KEY, "pib5advanced", "command")
        pose = Pose.query.filter_by(name=STARTUP_POSE_NAME).one()
        rows = {
            row.motor_name: row
            for row in MotorPosition.query.filter_by(pose_id=pose.id)
        }
        rows["shoulder_vertical_left"].position = -7000
        rows["shoulder_horizontal_right"].position = -9000
        rows["index_left_stretch"].position = -9000
        rows["pinky_right_stretch"].position = 8900
        db.session.commit()

        result = CliRunner().invoke(seed_db, [])

        assert result.exit_code == 0, result.output
        assert "already contains data" in result.output
        startup = _pose_positions(STARTUP_POSE_NAME)
        assert startup["shoulder_vertical_left"] == 0
        assert startup["shoulder_horizontal_right"] == 0
        assert startup["index_left_stretch"] == -9000
        assert startup["pinky_right_stretch"] == 8900

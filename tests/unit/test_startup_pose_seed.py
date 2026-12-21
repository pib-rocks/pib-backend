"""Contract tests for the seeded Startup/Resting motor positions."""

import pytest

from default_pose_constants import (
    CALIBRATION_POSITIONS,
    PIB5EDU_STARTUP_POSITIONS,
    STARTUP_POSITIONS_BY_VARIANT,
    startup_positions_for,
)
from seed_profiles import PROFILES

FINGER_MOTORS = (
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
)

#: The measured rest pose of a pib5edu robot, motor centidegrees. Every finger
#: motor sits on the natural open end of its travel, the arms rest slightly
#: raised.
MEASURED_PIB5EDU_STARTUP_POSITIONS = {
    "elbow_left": 1500,
    "elbow_right": 1500,
    "shoulder_vertical_left": -7000,
    "shoulder_vertical_right": -7000,
    "shoulder_horizontal_left": -8000,
    "shoulder_horizontal_right": -8000,
    **{motor: -9000 for motor in FINGER_MOTORS},
}


def test_pib5edu_seeds_the_measured_rest_pose():
    assert startup_positions_for("pib5edu") == PIB5EDU_STARTUP_POSITIONS
    for motor_name, position in MEASURED_PIB5EDU_STARTUP_POSITIONS.items():
        assert PIB5EDU_STARTUP_POSITIONS[motor_name] == position


def test_the_pib5edu_rest_pose_keeps_the_remaining_motors_on_zero():
    untouched = {
        motor_name: position
        for motor_name, position in PIB5EDU_STARTUP_POSITIONS.items()
        if motor_name not in MEASURED_PIB5EDU_STARTUP_POSITIONS
    }

    assert untouched
    assert set(untouched.values()) == {0}


def test_the_pib5edu_rest_pose_names_only_motors_of_the_variant():
    assert set(PIB5EDU_STARTUP_POSITIONS) == set(CALIBRATION_POSITIONS)
    for motor_name in PIB5EDU_STARTUP_POSITIONS:
        assert motor_name in PROFILES["pib5edu"].motor_mapping


def test_the_calibration_pose_stays_on_the_zero_of_every_motor():
    assert set(CALIBRATION_POSITIONS.values()) == {0}


@pytest.mark.parametrize("variant", sorted(set(PROFILES) - {"pib5edu"}))
def test_every_other_variant_seeds_the_neutral_rest_pose(variant: str):
    positions = startup_positions_for(variant)

    assert positions == CALIBRATION_POSITIONS
    for motor_name, position in MEASURED_PIB5EDU_STARTUP_POSITIONS.items():
        assert positions.get(motor_name, 0) != position


def test_an_unknown_or_missing_variant_falls_back_to_the_neutral_rest_pose():
    assert list(STARTUP_POSITIONS_BY_VARIANT) == ["pib5edu"]
    for variant in ("pib3unknown", "", None):
        assert startup_positions_for(variant) == CALIBRATION_POSITIONS

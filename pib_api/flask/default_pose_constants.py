# default_pose_constants.py
# Defines default motor positions for Startup/Resting and Calibration poses.

STARTUP_POSE_NAME = "Startup/Resting"
CALIBRATION_POSE_NAME = "Calibration"

CALIBRATION_POSITIONS = {
    "turn_head_motor": 0,
    "tilt_forward_motor": 0,
    "upper_arm_left_rotation": 0,
    "elbow_left": 0,
    "lower_arm_left_rotation": 0,
    "shoulder_vertical_left": 0,
    "shoulder_horizontal_left": 0,
    "upper_arm_right_rotation": 0,
    "elbow_right": 0,
    "lower_arm_right_rotation": 0,
    "shoulder_vertical_right": 0,
    "shoulder_horizontal_right": 0,
    "thumb_right_opposition": 0,
    "thumb_right_stretch": 0,
    "index_right_stretch": 0,
    "middle_right_stretch": 0,
    "ring_right_stretch": 0,
    "pinky_right_stretch": 0,
    "thumb_left_opposition": 0,
    "thumb_left_stretch": 0,
    "index_left_stretch": 0,
    "middle_left_stretch": 0,
    "ring_left_stretch": 0,
    "pinky_left_stretch": 0,
    "wrist_left": 0,
    "wrist_right": 0,
}

# Startup/Resting for every variant whose rest pose was never measured: the motors
# sit on the calibration zero, so the startup pose is the calibration pose.
STARTUP_POSITIONS = dict(CALIBRATION_POSITIONS)

# Measured rest pose of a pib5edu robot, in motor centidegrees. The arms rest
# slightly raised (shoulders -70/-80 degrees, elbows +15 degrees) and every finger
# motor sits on -9000, the natural open end of its travel (0.0 joint radians, the
# 0 degree position of the UI slider). The head, the upper and lower arm rotations
# and the wrists stay on zero.
PIB5EDU_STARTUP_POSITIONS = {
    **STARTUP_POSITIONS,
    "elbow_left": 1500,
    "elbow_right": 1500,
    "shoulder_vertical_left": -7000,
    "shoulder_vertical_right": -7000,
    "shoulder_horizontal_left": -8000,
    "shoulder_horizontal_right": -8000,
    "thumb_right_opposition": -9000,
    "thumb_right_stretch": -9000,
    "index_right_stretch": -9000,
    "middle_right_stretch": -9000,
    "ring_right_stretch": -9000,
    "pinky_right_stretch": -9000,
    "thumb_left_opposition": -9000,
    "thumb_left_stretch": -9000,
    "index_left_stretch": -9000,
    "middle_left_stretch": -9000,
    "ring_left_stretch": -9000,
    "pinky_left_stretch": -9000,
}

# Startup/Resting per hardware variant. pib5advanced and pib4advanced drive the
# fingers through cables over +/-180 degrees, where -9000 is mid-travel instead of
# an end stop and the arm motors sit on other controllers, so they keep the neutral
# seed until their own rest pose is measured.
STARTUP_POSITIONS_BY_VARIANT = {"pib5edu": PIB5EDU_STARTUP_POSITIONS}


def startup_positions_for(variant: str | None) -> dict[str, int]:
    """The Startup/Resting motor positions seeded for ``variant``."""
    if not variant:
        return STARTUP_POSITIONS
    return STARTUP_POSITIONS_BY_VARIANT.get(variant, STARTUP_POSITIONS)

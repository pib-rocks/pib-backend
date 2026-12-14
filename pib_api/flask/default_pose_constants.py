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

STARTUP_POSITIONS = dict(CALIBRATION_POSITIONS)

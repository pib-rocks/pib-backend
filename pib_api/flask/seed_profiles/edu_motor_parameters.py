"""Motor parameter data shared by all educational hardware profiles."""

MOTOR_PARAMETER_DEFAULTS = {
    "pulse_width_min": 700,
    "pulse_width_max": 2500,
    "rotation_range_min": -9000,
    "rotation_range_max": 9000,
    "velocity": 16000,
    "acceleration": 10000,
    "deceleration": 5000,
    "period": 19500,
    "turned_on": True,
    "visible": True,
    "upper_endpoint": "max",
}

FINGER_MOTOR_PARAMETERS = {
    "pulse_width_min": 750,
    "velocity": 100000,
    "acceleration": 50000,
    "deceleration": 50000,
}

MOTOR_PARAMETER_DEVIATIONS = {
    "tilt_forward_motor": {
        "rotation_range_min": -4500,
        "rotation_range_max": 4500,
    },
    # The left arm drives its two rotation joints and its shoulder and elbow the other
    # way round: measured on a pib5edu robot (192.168.1.186) whose arm orientation
    # matches the digital twin. The pib4edu shell is the same - the variants differ
    # only in the number of Servo Bricklets - so both educational variants carry these.
    # The velocity of that measured robot stays out of the seed.
    "upper_arm_left_rotation": {"velocity": 10000, "upper_endpoint": "min"},
    "upper_arm_right_rotation": {"velocity": 10000},
    "lower_arm_left_rotation": {"upper_endpoint": "min"},
    "shoulder_vertical_left": {"upper_endpoint": "min"},
    "shoulder_horizontal_left": {"upper_endpoint": "min"},
    "elbow_left": {"upper_endpoint": "min"},
    "thumb_right_opposition": FINGER_MOTOR_PARAMETERS,
    "thumb_right_stretch": FINGER_MOTOR_PARAMETERS,
    "index_right_stretch": FINGER_MOTOR_PARAMETERS,
    "middle_right_stretch": FINGER_MOTOR_PARAMETERS,
    "ring_right_stretch": FINGER_MOTOR_PARAMETERS,
    "pinky_right_stretch": FINGER_MOTOR_PARAMETERS,
    "thumb_left_opposition": FINGER_MOTOR_PARAMETERS,
    "thumb_left_stretch": FINGER_MOTOR_PARAMETERS,
    "index_left_stretch": FINGER_MOTOR_PARAMETERS,
    "middle_left_stretch": FINGER_MOTOR_PARAMETERS,
    "ring_left_stretch": FINGER_MOTOR_PARAMETERS,
    "pinky_left_stretch": FINGER_MOTOR_PARAMETERS,
}

# Six finger motors map upper to min on pib5edu. This is a separate dict: writing
# upper_endpoint into FINGER_MOTOR_PARAMETERS would also flip the six fingers
# that stay on max, because those twelve motors share that one object.
INVERTED_FINGER_MOTOR_PARAMETERS = {**FINGER_MOTOR_PARAMETERS, "upper_endpoint": "min"}

#: pib5edu keeps the shared deviations and only inverts six finger motors; the arm
#: directions are the shared ones since the pib4edu arm drives the same way.
PIB5EDU_MOTOR_PARAMETER_DEVIATIONS = {
    **MOTOR_PARAMETER_DEVIATIONS,
    "index_right_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
    "ring_right_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
    "pinky_right_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
    "index_left_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
    "ring_left_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
    "pinky_left_stretch": INVERTED_FINGER_MOTOR_PARAMETERS,
}

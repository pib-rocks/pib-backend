"""Contract tests for educational hardware seed profiles."""

from pathlib import Path

import pytest

import seed_profiles
from seed_profiles import (
    PROFILES,
    UnknownHardwareVariantError,
    get_profile,
    resolve_variant_and_source,
    resolve_variant_from_environment,
)
from seed_profiles.edu_motor_parameters import (
    FINGER_MOTOR_PARAMETERS,
    INVERTED_FINGER_MOTOR_PARAMETERS,
    MOTOR_PARAMETER_DEVIATIONS,
)

TINKERFORGE = "tinkerforge_bricklet"
SERVO = "Servo Bricklet"
SSR = "Solid State Relay Bricklet"
RGB_BUTTON = "RGB LED Button Bricklet"


@pytest.mark.parametrize(
    ("variant", "expected_controllers"),
    [
        (
            "pib4edu",
            (
                (1, TINKERFORGE, SERVO, 7.5),
                (2, TINKERFORGE, SERVO, 7.5),
                (3, TINKERFORGE, SERVO, 7.5),
                (4, TINKERFORGE, SSR, None),
                (5, TINKERFORGE, RGB_BUTTON, None),
                (6, TINKERFORGE, RGB_BUTTON, None),
                (7, TINKERFORGE, RGB_BUTTON, None),
            ),
        ),
        (
            "pib5edu",
            (
                (1, TINKERFORGE, SERVO, 7.5),
                (2, TINKERFORGE, SERVO, 7.5),
                (3, TINKERFORGE, SERVO, 7.5),
                (4, TINKERFORGE, SERVO, 12.0),
                (5, TINKERFORGE, SSR, None),
                (6, TINKERFORGE, RGB_BUTTON, None),
                (7, TINKERFORGE, RGB_BUTTON, None),
                (8, TINKERFORGE, RGB_BUTTON, None),
            ),
        ),
    ],
)
def test_profile_controller_data(variant: str, expected_controllers: tuple):
    profile = get_profile(variant)

    actual = tuple(
        (
            controller.number,
            controller.kind,
            controller.device_type,
            controller.supply_voltage,
        )
        for controller in profile.controllers
    )
    assert actual == expected_controllers
    assert all(controller.address is None for controller in profile.controllers)


@pytest.mark.parametrize("variant", ["pib4edu", "pib5edu"])
def test_motor_mapping_has_26_unique_motors_on_existing_controllers(variant: str):
    profile = get_profile(variant)
    controller_numbers = {controller.number for controller in profile.controllers}

    assert len(profile.motor_mapping) == 26
    assert len(set(profile.motor_mapping)) == 26
    assert {
        controller_number
        for controller_number, _channel in profile.motor_mapping.values()
    } <= controller_numbers


def test_pib5edu_mapping_differs_by_exactly_four_relocated_motors():
    pib4_mapping = get_profile("pib4edu").motor_mapping
    pib5_mapping = get_profile("pib5edu").motor_mapping

    differences = {
        name: (pib4_mapping[name], pib5_mapping[name])
        for name in pib4_mapping
        if pib4_mapping[name] != pib5_mapping[name]
    }
    assert differences == {
        "shoulder_vertical_right": ((2, 1), (4, 0)),
        "shoulder_vertical_left": ((2, 9), (4, 1)),
        "elbow_left": ((3, 8), (4, 2)),
        "elbow_right": ((1, 8), (4, 3)),
    }


def test_rgb_button_controller_ids_are_variant_specific():
    assert get_profile("pib4edu").rgb_button_controller_ids == (5, 6, 7)
    assert get_profile("pib5edu").rgb_button_controller_ids == (6, 7, 8)


def test_edu_profiles_share_motor_parameters():
    """Defaults stay one shared object. Deviations sharing was narrowed on purpose.

    pib5edu extends the shared deviations. Six of the eight inverted finger motors
    already have a finger entry there, so those entries are replaced;
    elbow_left, shoulder_vertical_left, shoulder_horizontal_left and
    lower_arm_left_rotation are the new keys. upper_arm_left_rotation already has a
    shared velocity entry that pib5edu extends with the measured endpoint. The motors
    whose deviation object differs are exactly the eleven inverted ones.
    """
    pib4_profile = get_profile("pib4edu")
    pib5_profile = get_profile("pib5edu")

    assert (
        pib4_profile.motor_parameter_defaults is pib5_profile.motor_parameter_defaults
    )

    shared_deviations = pib4_profile.motor_parameter_deviations
    pib5_deviations = pib5_profile.motor_parameter_deviations
    inverted_finger_motors = {
        "index_right_stretch",
        "ring_right_stretch",
        "pinky_right_stretch",
        "index_left_stretch",
        "ring_left_stretch",
        "pinky_left_stretch",
    }
    inverted_motors = {
        "elbow_left",
        "shoulder_vertical_left",
        "shoulder_horizontal_left",
        "upper_arm_left_rotation",
        "lower_arm_left_rotation",
    } | inverted_finger_motors
    non_inverted_fingers = {
        "thumb_right_opposition",
        "thumb_right_stretch",
        "middle_right_stretch",
        "thumb_left_opposition",
        "thumb_left_stretch",
        "middle_left_stretch",
    }

    assert shared_deviations is MOTOR_PARAMETER_DEVIATIONS
    assert pib5_deviations is not shared_deviations
    assert set(shared_deviations) < set(pib5_deviations)

    extra_keys = set(pib5_deviations) - set(shared_deviations)
    replaced_keys = {
        name
        for name in shared_deviations
        if pib5_deviations[name] is not shared_deviations[name]
    }
    assert extra_keys == {
        "elbow_left",
        "shoulder_vertical_left",
        "shoulder_horizontal_left",
        "lower_arm_left_rotation",
    }
    assert replaced_keys == inverted_finger_motors | {"upper_arm_left_rotation"}
    assert extra_keys | replaced_keys == inverted_motors

    for name in extra_keys:
        assert pib5_deviations[name] == {"upper_endpoint": "min"}
    for name in inverted_finger_motors:
        assert pib5_deviations[name] is INVERTED_FINGER_MOTOR_PARAMETERS
        assert shared_deviations[name] is FINGER_MOTOR_PARAMETERS
        for key, value in FINGER_MOTOR_PARAMETERS.items():
            assert pib5_deviations[name][key] == value
    assert pib5_deviations["upper_arm_left_rotation"] == {
        **shared_deviations["upper_arm_left_rotation"],
        "upper_endpoint": "min",
    }
    # the 99194 velocity of the measured robot stays out of the seed
    assert pib5_deviations["upper_arm_left_rotation"]["velocity"] == 10000
    for name in non_inverted_fingers:
        assert shared_deviations[name] is FINGER_MOTOR_PARAMETERS
        assert pib5_deviations[name] is FINGER_MOTOR_PARAMETERS
        assert "upper_endpoint" not in pib5_deviations[name]
    for name, deviation in shared_deviations.items():
        if name in replaced_keys:
            assert "upper_endpoint" not in deviation
            continue
        assert pib5_deviations[name] is deviation


def test_seed_profiles_use_upper_endpoint_not_invert():
    valid_endpoints = {"min", "max"}
    for variant in PROFILES:
        profile = get_profile(variant)
        defaults = profile.motor_parameter_defaults
        assert "invert" not in defaults
        assert defaults["upper_endpoint"] in valid_endpoints
        for deviation in profile.motor_parameter_deviations.values():
            assert "invert" not in deviation
            if "upper_endpoint" in deviation:
                assert deviation["upper_endpoint"] in valid_endpoints


#: Direction of the eleven motors that drive their positive end towards the
#: rotation-range minimum on pib5edu, measured on 192.168.1.186 (2026-12-21 via
#: GET /motor and the motor table). A fresh install has to drive the same way, so
#: the seed and this list must not drift apart: change one only together with a new
#: measurement on the hardware.
PIB5EDU_MEASURED_MIN_ENDPOINTS = {
    "elbow_left",
    "shoulder_vertical_left",
    "shoulder_horizontal_left",
    "upper_arm_left_rotation",
    "lower_arm_left_rotation",
    "index_right_stretch",
    "ring_right_stretch",
    "pinky_right_stretch",
    "index_left_stretch",
    "ring_left_stretch",
    "pinky_left_stretch",
}


def test_pib5edu_seed_matches_the_measured_drive_directions():
    from seed_profiles import pib5edu

    profile = get_profile("pib5edu")
    defaults = profile.motor_parameter_defaults
    resolved = {
        name: profile.motor_parameter_deviations.get(name, defaults).get(
            "upper_endpoint", defaults["upper_endpoint"]
        )
        for name in pib5edu.MOTOR_MAPPING
    }
    assert len(resolved) == 26
    driven_to_min = {name for name, value in resolved.items() if value == "min"}
    assert driven_to_min == PIB5EDU_MEASURED_MIN_ENDPOINTS


#: Direction of the twelve motors that drive their positive end towards the
#: rotation-range minimum, measured on the reference pib5advanced robot
#: (192.168.10.217, 2026-10-23 via GET /motor). A fresh install has to drive the
#: same way, so the seed and this list must not drift apart: change one only
#: together with a new measurement on the hardware.
PIB5ADVANCED_MEASURED_MIN_ENDPOINTS = {
    "lower_arm_left_rotation",
    "middle_left_stretch",
    "middle_right_stretch",
    "ring_right_stretch",
    "shoulder_horizontal_left",
    "shoulder_vertical_right",
    "thumb_left_opposition",
    "thumb_right_stretch",
    "tilt_forward_motor",
    "upper_arm_left_rotation",
    "wrist_left",
    "elbow_right",
}


def test_pib5advanced_seed_matches_the_measured_drive_directions():
    from seed_profiles import pib5advanced

    profile = get_profile("pib5advanced")
    defaults = profile.motor_parameter_defaults
    resolved = {
        name: profile.motor_parameter_deviations.get(name, defaults).get(
            "upper_endpoint", defaults["upper_endpoint"]
        )
        for name in pib5advanced.MOTOR_MAPPING
    }
    assert len(resolved) == 26
    driven_to_min = {name for name, value in resolved.items() if value == "min"}
    assert driven_to_min == PIB5ADVANCED_MEASURED_MIN_ENDPOINTS


def test_unimplemented_variant_error_lists_implemented_profiles():
    variant = "pib3unknown"
    with pytest.raises(UnknownHardwareVariantError) as error:
        get_profile(variant)

    assert variant in str(error.value)
    assert all(profile_name in str(error.value) for profile_name in PROFILES)


def test_variant_resolution_prefers_nonempty_environment(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
):
    variant_file = tmp_path / "pib_hardware_variant"
    variant_file.write_text("pib4edu\n", encoding="utf-8")
    monkeypatch.setattr(seed_profiles, "HARDWARE_VARIANT_FILE", variant_file)
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", "  pib5edu ")

    assert resolve_variant_from_environment() == "pib5edu"
    assert resolve_variant_and_source() == ("pib5edu", "environment")


def test_variant_resolution_uses_file_for_empty_environment(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
):
    variant_file = tmp_path / "pib_hardware_variant"
    variant_file.write_text(" pib4edu\n", encoding="utf-8")
    monkeypatch.setattr(seed_profiles, "HARDWARE_VARIANT_FILE", variant_file)
    monkeypatch.setenv("PIB_HARDWARE_VARIANT", " \t")

    assert resolve_variant_from_environment() == "pib4edu"
    assert resolve_variant_and_source() == ("pib4edu", "file")


def test_variant_resolution_defaults_without_environment_or_file(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
):
    monkeypatch.setattr(
        seed_profiles, "HARDWARE_VARIANT_FILE", tmp_path / "missing-variant-file"
    )
    monkeypatch.delenv("PIB_HARDWARE_VARIANT", raising=False)

    assert resolve_variant_from_environment() == "pib5edu"
    assert resolve_variant_and_source() == ("pib5edu", "default")


def test_profile_literals_match_the_controller_model(app):
    """the profiles keep their own literals to stay importable without the Flask app; guard the drift"""
    from model.controller_model import (
        RGB_LED_BUTTON_BRICKLET,
        SERVO_BRICKLET,
        SOLID_STATE_RELAY_BRICKLET,
        TINKERFORGE_BRICKLET,
    )

    from model.controller_model import (
        FEETECH_ST_SERIAL,
        SUPPORTED_CONTROLLER_KINDS,
        TINKERFORGE_DEVICE_TYPES,
    )

    assert FEETECH_ST_SERIAL in SUPPORTED_CONTROLLER_KINDS

    for variant in PROFILES:
        profile = get_profile(variant)
        # Every literal a profile carries has to be one the model accepts.
        assert {controller.kind for controller in profile.controllers} <= (
            SUPPORTED_CONTROLLER_KINDS
        )
        for controller in profile.controllers:
            if controller.kind == TINKERFORGE_BRICKLET:
                assert controller.device_type in (
                    SERVO_BRICKLET,
                    SOLID_STATE_RELAY_BRICKLET,
                    RGB_LED_BUTTON_BRICKLET,
                ), (variant, controller.number)
                assert controller.device_type in TINKERFORGE_DEVICE_TYPES
            else:
                # A serial or CAN controller carries no bricklet type.
                assert controller.device_type is None, (variant, controller.number)

    # The educational profiles are still Tinkerforge only.
    for variant in ("pib4edu", "pib5edu"):
        profile = get_profile(variant)
        assert {controller.kind for controller in profile.controllers} == {
            TINKERFORGE_BRICKLET
        }

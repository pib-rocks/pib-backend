"""The 26 driven joints in radians, and the joint form of a pose.

A caller that works in joint space (Cerebra, the SDK) needs three things this module
gives it: the accepted range of every joint, the range expressed in the joint's own
radians rather than in motor centidegrees, and a way to read and write a stored pose
without leaving radians.

The accepted range is the operational intersection: what the released model geometry
allows and what the servo that drives the joint can actually reach, converted from the
motor's own radians into joint radians with the transform the driver uses
(``ros_packages/motors/pib_motors/pib_motors/joint_table.py``)::

    joint_rad = (motor_rad - offset_rad) / (direction * ratio) + zero_rad

When a curve is present, its absolute angle pairs replace the linear transform
in both directions. The API and driver share the same interpolation.

Everything here is joint radians. Motor centidegrees appear only where a stored pose
keeps them, at the boundary, so no joint response carries a motor field.

A joint, binding or calibration row this release expects and does not find is a named
error, never a shorter list: a partly described robot would be read as a robot that
moved.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from model.pose_model import Pose
from pib_joint_curve import CurveError, JointCurve
from service import joint_service, pose_service, system_property_service


class JointApiError(Exception):
    """The joint API cannot answer, and the message says why."""

    status_code = 500


class JointDataError(JointApiError):
    """This robot's joint data cannot describe the release's joints.

    A missing row or an unexpected variant state. Named so a half-seeded database
    reads as "the joint data is incomplete" instead of an empty joint list.
    """

    status_code = 500


class JointRequestError(JointApiError):
    """The request is not a valid joint-space request, and the message names the part."""

    status_code = 400


class JointNotFoundError(JointApiError):
    """The request names a joint this release does not drive."""

    status_code = 404


class JointGateError(JointApiError):
    """The command gate refuses a value, and the response carries the joint details.

    ``GET /joints`` stays answerable for every joint; it is the *command* gate
    that refuses out-of-range values and names the joint and limits it broke.
    """

    def as_payload(self) -> dict[str, Any]:
        return {"error": str(self)}


class JointValueOutOfRangeError(JointGateError):
    """A value the joint cannot reach on this variant."""

    status_code = 422

    def __init__(self, joint: "JointRange", value_rad: float) -> None:
        self.key = joint.key
        self.value_rad = value_rad
        self.min_rad = joint.min_rad
        self.max_rad = joint.max_rad
        super().__init__(
            f"joint {joint.key!r} got {value_rad:.6f} rad, outside its accepted range "
            f"{joint.min_rad:.6f}..{joint.max_rad:.6f} rad on variant "
            f"{joint.variant!r}"
        )

    def as_payload(self) -> dict[str, Any]:
        return {
            "error": "out_of_range",
            "joint": self.key,
            "min": self.min_rad,
            "max": self.max_rad,
        }


def _centidegrees_to_radians(value: float) -> float:
    # Match pib_motors.units even at a calibrated endpoint, where one extra
    # floating-point step can put an otherwise valid reading outside the table.
    return math.radians(float(value) / 100.0)


def _radians_to_centidegrees(value: float) -> int:
    return int(round(math.degrees(value) * 100.0))


@dataclass(frozen=True)
class JointRange:
    """One joint with the motor that drives it and the range it accepts."""

    key: str
    urdf_joint: str
    min_rad: float
    max_rad: float
    zero_rad: float
    mechanical_min_rad: float
    mechanical_max_rad: float
    source: str
    variant: str
    motor_name: str
    definition: JointDefinition
    calibration: JointCalibration

    def as_dict(self) -> dict[str, Any]:
        return {
            "key": self.key,
            "urdfJoint": self.urdf_joint,
            "minRad": self.min_rad,
            "maxRad": self.max_rad,
            "zeroRad": self.zero_rad,
            "mechanicalMinRad": self.mechanical_min_rad,
            "mechanicalMaxRad": self.mechanical_max_rad,
            "source": self.source,
            "variant": self.variant,
        }


def joint_to_motor_rad(
    joint_rad: float, definition: JointDefinition, calibration: JointCalibration
) -> float:
    """The motor angle, in motor radians, that holds the joint at ``joint_rad``."""
    curve = _curve(definition, calibration)
    if curve:
        try:
            return curve.motor_at(joint_rad)
        except CurveError as error:
            raise JointDataError(str(error)) from error
    scale = _scale(definition, calibration)
    return scale * (joint_rad - definition.zero_rad) + calibration.offset_rad


def motor_to_joint_rad(
    motor_rad: float, definition: JointDefinition, calibration: JointCalibration
) -> float:
    """The joint angle, in joint radians, a motor angle stands for."""
    curve = _curve(definition, calibration)
    if curve:
        try:
            return curve.joint_at(motor_rad)
        except CurveError as error:
            raise JointDataError(str(error)) from error
    scale = _scale(definition, calibration)
    return (motor_rad - calibration.offset_rad) / scale + definition.zero_rad


def _scale(definition: JointDefinition, calibration: JointCalibration) -> float:
    """``direction * ratio``, refusing a pair that cannot be inverted."""
    scale = calibration.direction * definition.ratio
    if not math.isfinite(scale) or scale == 0:
        raise JointDataError(
            f"joint {definition.key!r} has direction {calibration.direction!r} and "
            f"ratio {definition.ratio!r}, so its angles cannot be converted"
        )
    return scale


def _curve(
    definition: JointDefinition, calibration: JointCalibration
) -> JointCurve | None:
    """Validate both rows and prefer this robot's calibration, like the driver."""
    try:
        released = JointCurve.parse(definition.key, definition.curve)
        measured = JointCurve.parse(definition.key, calibration.curve)
        return measured or released
    except CurveError as error:
        raise JointDataError(str(error)) from error


def _release_keys() -> list[str]:
    """The joint keys the release drives, in catalogue order.

    The catalogue ships with the backend, so the expected set is known before any
    row is read: that is what lets a missing joint be named instead of only counted.
    """
    try:
        return [str(entry["key"]) for entry in joint_service.load_catalogue()]
    except joint_service.JointCatalogueError as error:
        raise JointDataError(
            f"the release joint catalogue cannot be read, so the joint API has "
            f"nothing to serve against: {error}"
        ) from error


def _rows(variant: str, release_keys: list[str]) -> tuple[
    dict[str, JointDefinition],
    dict[str, VariantBinding],
    dict[str, JointCalibration],
]:
    """Every joint row this variant needs, or a named error naming the gaps."""
    definitions = {joint.key: joint for joint in JointDefinition.query.all()}
    if not definitions:
        raise JointDataError(
            "the joint definition table is empty; this robot's joint data has not "
            "been seeded"
        )

    bindings = {
        binding.joint_key: binding
        for binding in VariantBinding.query.filter_by(variant=variant).all()
    }
    if not bindings:
        raise JointDataError(
            f"no variant binding row exists for hardware variant {variant!r}; it is "
            "not a variant that drives the release joints"
        )

    calibrations = {
        calibration.joint_key: calibration
        for calibration in JointCalibration.query.all()
    }

    missing: list[str] = []
    for key in release_keys:
        for table, rows in (
            ("joint_definition", definitions),
            ("variant_binding", bindings),
            ("joint_calibration", calibrations),
        ):
            if key not in rows:
                missing.append(f"joint {key!r} has no {table} row")
    unexpected = sorted(set(definitions) - set(release_keys))
    if unexpected:
        missing.append(
            "joint_definition carries joints the release does not drive: "
            + ", ".join(repr(key) for key in unexpected)
        )
    if missing:
        raise JointDataError(
            "this robot's joint data is incomplete: " + "; ".join(missing) + "."
        )
    return definitions, bindings, calibrations


def _joint_range(
    variant: str,
    key: str,
    definition: JointDefinition,
    binding: VariantBinding,
    calibration: JointCalibration,
) -> JointRange:
    """Intersect the model's operational range with the servo's reachable range."""
    lower = definition.operational_min_rad
    upper = definition.operational_max_rad
    source = "cad"

    curve = _curve(definition, calibration)
    if curve:
        # A soft stop can be wider than the measured arc. Intersect in motor
        # space first so neither endpoint requires extrapolation.
        start, end = curve.motor_limits
        if binding.enabled:
            source = "cad+servo"
            start = max(start, binding.motor_soft_min_rad)
            end = min(end, binding.motor_soft_max_rad)
        if start >= end:
            raise JointDataError(
                f"joint {key!r} has no usable motor range on variant {variant!r}"
            )
        a, b = curve.joint_at(start), curve.joint_at(end)
        lower = max(lower, min(a, b))
        upper = min(upper, max(a, b))
    elif binding.enabled:
        source = "cad+servo"
        servo_lower = motor_to_joint_rad(
            binding.motor_soft_min_rad, definition, calibration
        )
        servo_upper = motor_to_joint_rad(
            binding.motor_soft_max_rad, definition, calibration
        )
        # A binding whose positive end is the range minimum inverts the order.
        if servo_lower > servo_upper:
            servo_lower, servo_upper = servo_upper, servo_lower
        lower = max(lower, servo_lower)
        upper = min(upper, servo_upper)

    if lower > upper:
        raise JointDataError(
            f"joint {key!r} has no accepted range on variant {variant!r}: the model "
            f"allows {definition.operational_min_rad:.6f}.."
            f"{definition.operational_max_rad:.6f} rad and the servo reaches outside it"
        )

    return JointRange(
        key=key,
        urdf_joint=definition.urdf_joint,
        min_rad=lower,
        max_rad=upper,
        zero_rad=definition.zero_rad,
        mechanical_min_rad=definition.mechanical_min_rad,
        mechanical_max_rad=definition.mechanical_max_rad,
        source=source,
        variant=variant,
        motor_name=binding.motor_name,
        definition=definition,
        calibration=calibration,
    )


def active_variant() -> str:
    variant = system_property_service.get_variant()
    if not variant:
        raise JointDataError(
            "no hardware variant is stored for this robot, so its joints cannot be read"
        )
    return variant


def list_joints(variant: str | None = None) -> list[JointRange]:
    """The 26 driven joints of the active variant, in the release catalogue's order."""
    resolved = variant or active_variant()
    release_keys = _release_keys()
    definitions, bindings, calibrations = _rows(resolved, release_keys)
    return [
        _joint_range(
            resolved,
            key,
            definitions[key],
            bindings[key],
            calibrations[key],
        )
        for key in release_keys
    ]


def joint_payload(variant: str | None = None) -> dict[str, Any]:
    """``GET /joints``: the variant and its 26 joints in radians."""
    resolved = variant or active_variant()
    return {
        "variant": resolved,
        "joints": [joint.as_dict() for joint in list_joints(resolved)],
    }


# --- command gate ---------------------------------------------------------


def _requested_values(payload: Any) -> list[tuple[str, float]]:
    """The request's entries in request order, once the body itself holds up."""
    if not isinstance(payload, Mapping):
        raise JointRequestError(
            "'values' must be an object of joint key to radians, found "
            f"{type(payload).__name__}"
        )
    values = payload.get("values")
    if not isinstance(values, Mapping) or not values:
        raise JointRequestError(
            "'values' must be an object naming at least one joint key, found "
            f"{type(values).__name__}"
        )
    return [(str(key), value) for key, value in values.items()]


def validate_joint_values(payload: Any) -> dict[str, Any]:
    """``POST /joints/validate``: the gate a command has to pass before it is published.

    Answers the same verdict the driver would reach, in the same order: an unknown key
    or a value that is not a number is a bad request, and a value the joint cannot
    reach is unprocessable. The first failing key is the answer, so a caller is told
    one thing at a time and in its own order.

    Nothing here publishes a command or touches the motors: this is the check, not the
    move.
    """
    joints = list_joints()
    by_key = {joint.key: joint for joint in joints}
    requested = _requested_values(payload)

    for key, raw_value in requested:
        joint = by_key.get(key)
        if joint is None:
            raise JointRequestError(
                f"unknown joint {key!r}; the release drives "
                + ", ".join(repr(name) for name in by_key)
                + "."
            )
        if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
            raise JointRequestError(
                f"joint {key!r} got {raw_value!r}; a joint position is a number of "
                "radians"
            )
        value = float(raw_value)
        if not math.isfinite(value):
            raise JointRequestError(
                f"joint {key!r} got {raw_value!r}; a joint position must be finite"
            )
        if value < joint.min_rad or value > joint.max_rad:
            raise JointValueOutOfRangeError(joint, value)

    return {"ok": True}


def _pose(pose_id: str) -> Pose:
    return Pose.query.filter(Pose.pose_id == pose_id).one()


def _joint_view(pose: Pose, joints: list[JointRange]) -> dict[str, Any]:
    """A stored pose in joint radians, read back through the same transform."""
    by_motor = {joint.motor_name: joint for joint in joints}
    rad_by_key: dict[str, float] = {}
    for motor_position in pose.motor_positions:
        joint = by_motor.get(str(motor_position.motor_name))
        if joint is None:
            raise JointDataError(
                f"pose {pose.name!r} stores motor {motor_position.motor_name!r}, "
                "which drives no joint of this robot's variant"
            )
        rad_by_key[joint.key] = motor_to_joint_rad(
            _centidegrees_to_radians(motor_position.position),
            joint.definition,
            joint.calibration,
        )

    missing = [joint.key for joint in joints if joint.key not in rad_by_key]
    if missing:
        raise JointDataError(
            f"pose {pose.name!r} stores no position for "
            + ", ".join(repr(key) for key in missing)
            + "; it does not describe every joint of this variant"
        )

    return {
        "poseId": pose.pose_id,
        "name": pose.name,
        "joints": [
            {
                "key": joint.key,
                "urdfJoint": joint.urdf_joint,
                "rad": rad_by_key[joint.key],
            }
            for joint in joints
        ],
    }


def pose_joints(pose_id: str) -> dict[str, Any]:
    """``GET /pose/<pose_id>/joints``: a stored pose converted to joint radians."""
    pose = _pose(pose_id)
    return _joint_view(pose, list_joints())


def pose_joints_by_name(pose_name: str) -> dict[str, Any]:
    """``GET /pose/by-name/<name>/joints``: a named pose converted to joint radians."""
    pose = pose_service.get_pose_by_name(pose_name)
    return _joint_view(pose, list_joints())


def _validated_values(values: Any, joints: list[JointRange]) -> dict[str, float]:
    """The request's joint values, once every key and limit is known to hold."""
    if not isinstance(values, Mapping):
        raise JointRequestError(
            "'joints' must be an object of joint key to radians, found "
            f"{type(values).__name__}"
        )

    by_key = {joint.key: joint for joint in joints}
    unknown = sorted(str(key) for key in values if str(key) not in by_key)
    if unknown:
        raise JointRequestError(
            "unknown joint key(s) " + ", ".join(repr(key) for key in unknown) + "; the "
            f"release drives {len(by_key)} joints"
        )
    missing = sorted(key for key in by_key if key not in {str(k) for k in values})
    if missing:
        raise JointRequestError(
            "no position given for joint(s) "
            + ", ".join(repr(key) for key in missing)
            + f"; a pose describes all {len(by_key)} joints"
        )

    resolved: dict[str, float] = {}
    for raw_key, raw_value in values.items():
        key = str(raw_key)
        if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
            raise JointRequestError(
                f"joint {key!r} got {raw_value!r}; a joint position is a number of "
                "radians"
            )
        value = float(raw_value)
        if not math.isfinite(value):
            raise JointRequestError(
                f"joint {key!r} got {raw_value!r}; a joint position must be finite"
            )
        joint = by_key[key]
        if value < joint.min_rad or value > joint.max_rad:
            raise JointRequestError(
                f"joint {key!r} got {value:.6f} rad, outside its accepted range "
                f"{joint.min_rad:.6f}..{joint.max_rad:.6f} rad on variant "
                f"{joint.variant!r}"
            )
        resolved[key] = value
    return resolved


def _pose_motor_positions_from_joints(
    joints: list[JointRange], resolved: Mapping[str, float]
) -> list[dict[str, Any]]:
    return [
        {
            "motor_name": joint.motor_name,
            "position": _radians_to_centidegrees(
                joint_to_motor_rad(
                    resolved[joint.key], joint.definition, joint.calibration
                )
            ),
        }
        for joint in joints
    ]


def create_pose_from_joints(name: Any, values: Any) -> dict[str, Any]:
    """``POST /pose/joints``: store a pose given its 26 joint positions in radians.

    Every key and limit is checked before the first row is written, so a refused
    request leaves the stored poses as they were.
    """
    if not isinstance(name, str) or not name.strip():
        raise JointRequestError("'name' must be a non-empty pose name")

    joints = list_joints()
    resolved = _validated_values(values, joints)
    motor_positions = _pose_motor_positions_from_joints(joints, resolved)

    pose = pose_service.create_pose({"name": name, "motor_positions": motor_positions})
    return _joint_view(pose, joints)


def update_pose_from_joints(pose_id: str, values: Any) -> dict[str, Any]:
    """``PATCH /pose/<pose_id>/joints``: overwrite a pose from joint radians.

    The pose keeps its name, id and deletable flag; only its motor positions are
    replaced. The same validation as a new joint-space pose runs before any row is
    written, and the existing pose permission rule stays in ``pose_service``.
    """
    pose = _pose(pose_id)
    joints = list_joints()
    resolved = _validated_values(values, joints)
    motor_positions = _pose_motor_positions_from_joints(joints, resolved)
    updated = pose_service.update_motor_positions_of_pose(
        pose_id, {"motor_positions": motor_positions}
    )
    return _joint_view(updated, joints)

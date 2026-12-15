"""The driver's read-only view of the joint tables and the one joint-motor transform.

The backend owns the joint data: a release definition per driven joint, the motor
that drives it on each hardware variant, and what one robot measured. The driver
only reads it, straight from the backend database, so a calibration reaches the
motors without a copy that can go stale.

One polarity, not two. The actuator already applies ``direction_sign`` when it
turns motor centidegrees into hardware ticks and back (``feetech_actuator``,
``actuator``). Everything below works in joint/model sign and in motor
centidegrees, so it never applies that sign again; it only checks that the
binding stored for this variant agrees with the sign the actuator is using.

An unverified joint has no trustworthy zero, so it refuses to command and never
produces a value. Nothing here silently falls back to a one-to-one mapping: a
missing table, a missing row or a broken calibration is a named error.
"""

from __future__ import annotations

import json
import math
import os
import sqlite3
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Sequence

from pib_motors.units import centideg_to_rad, rad_to_centideg

#: Where the backend keeps its SQLite database inside the robot's data volume.
DEFAULT_DATABASE_PATH = Path("/data/pibdata.db")
#: Overrides the database the tables are read from.
DATABASE_PATH_ENV = "PIB_JOINT_DB_PATH"
#: Overrides the variant whose bindings are used.
HARDWARE_VARIANT_ENV = "PIB_HARDWARE_VARIANT"
#: The ``system_property`` key that names the variant this robot is set to. Same
#: key the backend stores (``system_property_service.HARDWARE_VARIANT_KEY``).
HARDWARE_VARIANT_PROPERTY_KEY = "hardware.variant"

#: The wire name of a joint inside the robot model is ``dof_<key>``.
URDF_JOINT_PREFIX = "dof_"

#: The release drives 26 joints; the seed refuses a catalogue that says otherwise.
EXPECTED_JOINT_COUNT = 26

#: The 26 driven joints, in the order the release catalogue lists them. The
#: table is read by key, so a missing definition, binding or calibration row can
#: be named instead of only counted.
EXPECTED_JOINT_KEYS = (
    "elbow_left",
    "elbow_right",
    "index_left_stretch",
    "index_right_stretch",
    "lower_arm_left_rotation",
    "lower_arm_right_rotation",
    "middle_left_stretch",
    "middle_right_stretch",
    "pinky_left_stretch",
    "pinky_right_stretch",
    "ring_left_stretch",
    "ring_right_stretch",
    "shoulder_horizontal_left",
    "shoulder_horizontal_right",
    "shoulder_vertical_left",
    "shoulder_vertical_right",
    "thumb_left_opposition",
    "thumb_left_stretch",
    "thumb_right_opposition",
    "thumb_right_stretch",
    "tilt_forward_motor",
    "turn_head_motor",
    "upper_arm_left_rotation",
    "upper_arm_right_rotation",
    "wrist_left",
    "wrist_right",
)

_REQUIRED_TABLES = ("joint_definition", "variant_binding", "joint_calibration")
_PROPERTY_TABLE = "system_property"


class JointTableError(ValueError):
    """The joint tables cannot be read, or do not describe this robot."""


class UnverifiedJointError(JointTableError):
    """Refusing to command a joint no calibration has verified."""


class OperationalLimitError(JointTableError):
    """A joint position outside the range this release allows the joint."""

    def __init__(
        self,
        joint_key: str,
        value_rad: float,
        min_rad: float,
        max_rad: float,
    ) -> None:
        self.joint_key = joint_key
        self.value_rad = value_rad
        self.min_rad = min_rad
        self.max_rad = max_rad
        super().__init__(
            f"joint {joint_key!r} got {value_rad:.6f} rad, outside its operational "
            f"limits {min_rad:.6f}..{max_rad:.6f} rad"
        )


@dataclass(frozen=True)
class JointDefinition:
    """The release geometry of one driven joint."""

    key: str
    urdf_joint: str
    zero_rad: float
    mechanical_min_rad: float
    mechanical_max_rad: float
    operational_min_rad: float
    operational_max_rad: float
    ratio: float
    #: Release curve, if the release ships one; a calibration overrides it.
    curve: tuple[tuple[float, float], ...] | None = None


@dataclass(frozen=True)
class VariantBinding:
    """The motor that drives one joint on one hardware variant."""

    variant: str
    joint_key: str
    controller_number: int
    motor_id: int
    motor_name: str
    #: +1 or -1. The actuator's own ``direction_sign``; never applied twice.
    polarity: int
    ticks_per_rad: float | None
    motor_soft_min_rad: float
    motor_soft_max_rad: float
    enabled: bool


@dataclass(frozen=True)
class JointCalibration:
    """What this robot measured for one joint."""

    joint_key: str
    direction: int
    offset_rad: float
    curve: tuple[tuple[float, float], ...] | None
    active_cable_length_mm: float | None
    verified: bool
    verified_at: Any = None
    updated_at: Any = None


@dataclass(frozen=True)
class Joint:
    """One joint with the motor that drives it and what was measured for it."""

    definition: JointDefinition
    binding: VariantBinding
    calibration: JointCalibration

    @property
    def key(self) -> str:
        return self.definition.key

    @property
    def urdf_joint(self) -> str:
        """The name this joint carries on the wire, e.g. ``dof_elbow_left``."""
        return self.definition.urdf_joint

    @property
    def motor_name(self) -> str:
        return self.binding.motor_name

    @property
    def curve(self) -> tuple[tuple[float, float], ...] | None:
        """The measured curve when there is one, else the release curve."""
        return self.calibration.curve or self.definition.curve


@dataclass
class JointTable:
    """The joint tables of one database for one hardware variant.

    Build it with :func:`load_joint_table`. ``reload`` re-reads the database in
    place, so a node that holds one table sees a re-calibration without a
    restart.
    """

    db_path: Path | str
    requested_variant: str | None = None
    variant: str = ""
    joints: dict[str, Joint] = field(default_factory=dict)
    #: Every accepted name (key, ``dof_`` name, motor name) to the joint key.
    names: dict[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.db_path = Path(self.db_path)
        self.reload()

    # --- reading ---------------------------------------------------------

    def reload(self) -> JointTable:
        """Re-read the tables; a changed row is visible without a restart."""
        variant = self.requested_variant or _stored_variant(self.db_path)
        joints, names = _read_joints(self.db_path, variant)
        self.variant = variant
        self.joints = joints
        self.names = names
        return self

    # --- lookup ----------------------------------------------------------

    def joint(self, name: str) -> Joint:
        """The joint behind a stable key, a ``dof_`` name or a motor name."""
        key = self.names.get(str(name))
        if key is None:
            raise JointTableError(
                f"unknown joint {name!r}: the joint table for variant "
                f"{self.variant!r} names {len(self.joints)} joints, none of them by "
                "that name"
            )
        return self.joints[key]

    def stable_keys(self) -> tuple[str, ...]:
        """The 26 stable keys, in release order."""
        return tuple(joint.key for joint in self._ordered())

    def published_joint_names(self) -> tuple[str, ...]:
        """The 26 ``dof_`` names the node publishes; followers never appear."""
        return tuple(joint.urdf_joint for joint in self._ordered())

    def _ordered(self) -> Iterable[Joint]:
        return (self.joints[key] for key in EXPECTED_JOINT_KEYS)

    def validate_actuator_sign(self, name: str, direction_sign: int) -> Joint:
        """Refuse a binding whose polarity disagrees with the actuator's sign.

        The actuator applies ``direction_sign`` to the hardware ticks; the
        binding says which way the motor drives the joint. If they disagree the
        robot and the model rotate opposite ways, so this is checked once at
        binding time instead of being compensated later.
        """
        joint = self.joint(name)
        if direction_sign not in (-1, 1):
            raise JointTableError(
                f"joint {joint.key!r} was given the actuator sign {direction_sign!r}; "
                "expected 1 or -1"
            )
        if joint.binding.polarity != direction_sign:
            raise JointTableError(
                f"joint {joint.key!r} is bound with polarity "
                f"{joint.binding.polarity:+d} on variant {self.variant!r}, but its "
                f"actuator drives with direction {direction_sign:+d}"
            )
        return joint

    # --- the transform ---------------------------------------------------

    def joint_to_motor_centideg(self, name: str, joint_rad: float) -> int:
        """The motor command, in centidegrees, for a joint position in radians.

        Refuses an unverified joint and a position outside the operational
        limits. The result is clamped to the motor's soft limits; the motor's
        hard rotation range stays the final clamp in ``Motor.set_position``.
        """
        joint = self.joint(name)
        if not joint.calibration.verified:
            raise UnverifiedJointError(
                f"joint {joint.key!r} is not verified; no command is derived from "
                "an uncalibrated joint"
            )

        value = float(joint_rad)
        if not math.isfinite(value):
            raise JointTableError(
                f"joint {joint.key!r} got {joint_rad!r}; a joint position must be finite"
            )

        definition = joint.definition
        if (
            value < definition.operational_min_rad
            or value > definition.operational_max_rad
        ):
            raise OperationalLimitError(
                joint.key,
                value,
                definition.operational_min_rad,
                definition.operational_max_rad,
            )

        curve = joint.curve
        if curve:
            motor_rad = _interpolate(curve, value, joint_key=joint.key)
        else:
            motor_rad = _linear_motor_rad(joint, value)
        return _clamp_to_soft_limits(joint, rad_to_centideg(motor_rad))

    def motor_to_joint_rad(self, name: str, motor_centideg: int | float) -> float:
        """The joint position in radians for a measured motor centidegree.

        The inverse of the same transform, for display. No verified gate: a
        measurement is shown, not commanded. The actuator's polarity is not
        applied here either - it already converted the hardware ticks.

        A measurement outside a calibrated curve is a named error and no value:
        the curve is the only thing that relates the two, so inventing one there
        would be a silent one-to-one fallback.
        """
        joint = self.joint(name)
        motor_rad = centideg_to_rad(float(motor_centideg))

        curve = joint.curve
        if curve:
            return _interpolate(curve, motor_rad, joint_key=joint.key, inverse=True)

        definition = joint.definition
        calibration = joint.calibration
        scale = calibration.direction * definition.ratio
        if scale == 0:  # pragma: no cover - direction and ratio are validated
            raise JointTableError(
                f"joint {joint.key!r} has direction {calibration.direction:+d} and "
                f"ratio {definition.ratio!r}, so its transform cannot be inverted"
            )
        return (motor_rad - calibration.offset_rad) / scale + definition.zero_rad


def load_joint_table(
    db_path: Path | str | None = None,
    variant: str | None = None,
) -> JointTable:
    """Read the joint tables for this robot.

    The database path comes from the argument, ``PIB_JOINT_DB_PATH`` or the
    robot's data volume, in that order. The variant comes from the argument,
    ``PIB_HARDWARE_VARIANT`` or the variant the backend stored as the active one.
    """
    path = _database_path(db_path)
    requested = _requested_variant(variant)
    return JointTable(db_path=path, requested_variant=requested)


# --- paths and the active variant -----------------------------------------


def _database_path(db_path: Path | str | None) -> Path:
    if db_path is not None:
        return Path(db_path)
    from_environment = os.environ.get(DATABASE_PATH_ENV, "").strip()
    return Path(from_environment or DEFAULT_DATABASE_PATH)


def _requested_variant(variant: str | None) -> str | None:
    if variant is not None and str(variant).strip():
        return str(variant).strip()
    from_environment = os.environ.get(HARDWARE_VARIANT_ENV, "").strip()
    return from_environment or None


def _connect(db_path: Path) -> sqlite3.Connection:
    """Open the backend database read-only; the driver never writes it."""
    if not db_path.is_file():
        raise JointTableError(
            f"joint table database {db_path} cannot be read: no such file. "
            "The joint data has not been installed on this robot."
        )
    try:
        connection = sqlite3.connect(f"{db_path.resolve().as_uri()}?mode=ro", uri=True)
    except sqlite3.Error as error:  # pragma: no cover - unreadable file only
        raise JointTableError(
            f"joint table database {db_path} cannot be read: {error}"
        ) from error
    connection.row_factory = sqlite3.Row
    return connection


def _table_names(connection: sqlite3.Connection) -> set[str]:
    rows = connection.execute(
        "SELECT name FROM sqlite_master WHERE type = 'table'"
    ).fetchall()
    return {str(row["name"]) for row in rows}


def _require_tables(connection: sqlite3.Connection, db_path: Path) -> set[str]:
    present = _table_names(connection)
    for table in _REQUIRED_TABLES:
        if table not in present:
            raise JointTableError(
                f"joint table database {db_path} has no table {table!r}; "
                "the joint data has not been seeded"
            )
    return present


def _stored_variant(db_path: Path) -> str:
    """The variant the backend stored as active, or a named error."""
    connection = _connect(db_path)
    try:
        if _PROPERTY_TABLE not in _table_names(connection):
            raise JointTableError(
                f"joint table database {db_path} has no table "
                f"{_PROPERTY_TABLE!r}, so the active hardware variant is unknown; "
                f"set {HARDWARE_VARIANT_ENV}"
            )
        row = connection.execute(
            f"SELECT value FROM {_PROPERTY_TABLE} WHERE key = ?",
            (HARDWARE_VARIANT_PROPERTY_KEY,),
        ).fetchone()
    except sqlite3.Error as error:
        # A database the backend is rewriting - a WAL whose ``-shm`` the read-only
        # mount cannot see, a file half-written during a restart - is a named error
        # like any other, never a raw sqlite3 exception the node would not catch.
        raise JointTableError(
            f"joint table database {db_path} cannot be read: {error}"
        ) from error
    finally:
        connection.close()

    if row is None or not str(row["value"]).strip():
        raise JointTableError(
            f"joint table database {db_path} stores no "
            f"{HARDWARE_VARIANT_PROPERTY_KEY!r} in {_PROPERTY_TABLE}, so the active "
            f"hardware variant is unknown; set {HARDWARE_VARIANT_ENV}"
        )
    return str(row["value"]).strip()


# --- reading the rows -----------------------------------------------------


def _read_joints(
    db_path: Path, variant: str
) -> tuple[dict[str, Joint], dict[str, str]]:
    connection = _connect(db_path)
    try:
        _require_tables(connection, db_path)
        definitions = {
            str(row["key"]): row
            for row in connection.execute("SELECT * FROM joint_definition")
        }
        bindings = {
            str(row["joint_key"]): row
            for row in connection.execute(
                "SELECT * FROM variant_binding WHERE variant = ?", (variant,)
            )
        }
        calibrations = {
            str(row["joint_key"]): row
            for row in connection.execute("SELECT * FROM joint_calibration")
        }
    except sqlite3.Error as error:
        raise JointTableError(
            f"joint table database {db_path} cannot be read: {error}"
        ) from error
    finally:
        connection.close()

    _require_variant(db_path, variant, bindings)
    _require_release_rows(db_path, definitions, bindings, calibrations)

    joints: dict[str, Joint] = {}
    for key in EXPECTED_JOINT_KEYS:
        joints[key] = _joint_from_rows(
            variant,
            definitions[key],
            bindings[key],
            calibrations[key],
        )
    return joints, _name_index(joints)


def _require_variant(
    db_path: Path, variant: str, bindings: dict[str, sqlite3.Row]
) -> None:
    if bindings:
        return
    raise JointTableError(
        f"joint table database {db_path} has no bindings for hardware variant "
        f"{variant!r}; it is not a variant that drives the release joints"
    )


def _require_release_rows(
    db_path: Path,
    definitions: dict[str, sqlite3.Row],
    bindings: dict[str, sqlite3.Row],
    calibrations: dict[str, sqlite3.Row],
) -> None:
    unexpected = sorted(set(definitions) - set(EXPECTED_JOINT_KEYS))
    if unexpected:
        raise JointTableError(
            f"joint table database {db_path} carries joints the release does not "
            f"drive ({EXPECTED_JOINT_COUNT} expected): "
            + ", ".join(repr(key) for key in unexpected)
        )

    missing: list[str] = []
    for key in EXPECTED_JOINT_KEYS:
        for table, rows in (
            ("joint_definition", definitions),
            ("variant_binding", bindings),
            ("joint_calibration", calibrations),
        ):
            if key not in rows:
                missing.append(f"joint {key!r} has no {table} row")
    if missing:
        raise JointTableError(
            f"joint table database {db_path} is incomplete: " + "; ".join(missing) + "."
        )


def _joint_from_rows(
    variant: str,
    definition_row: sqlite3.Row,
    binding_row: sqlite3.Row,
    calibration_row: sqlite3.Row,
) -> Joint:
    definition = JointDefinition(
        key=str(definition_row["key"]),
        urdf_joint=str(definition_row["urdf_joint"]),
        zero_rad=float(definition_row["zero_rad"]),
        mechanical_min_rad=float(definition_row["mechanical_min_rad"]),
        mechanical_max_rad=float(definition_row["mechanical_max_rad"]),
        operational_min_rad=float(definition_row["operational_min_rad"]),
        operational_max_rad=float(definition_row["operational_max_rad"]),
        ratio=float(definition_row["ratio"]),
        curve=_curve(definition_row["curve"], definition_row["key"]),
    )
    binding = VariantBinding(
        variant=str(binding_row["variant"]),
        joint_key=str(binding_row["joint_key"]),
        controller_number=int(binding_row["controller_number"]),
        motor_id=int(binding_row["motor_id"]),
        motor_name=str(binding_row["motor_name"]),
        polarity=int(binding_row["polarity"]),
        ticks_per_rad=_optional_float(binding_row["ticks_per_rad"]),
        motor_soft_min_rad=float(binding_row["motor_soft_min_rad"]),
        motor_soft_max_rad=float(binding_row["motor_soft_max_rad"]),
        enabled=bool(binding_row["enabled"]),
    )
    calibration = JointCalibration(
        joint_key=str(calibration_row["joint_key"]),
        direction=int(calibration_row["direction"]),
        offset_rad=float(calibration_row["offset_rad"]),
        curve=_curve(calibration_row["curve"], calibration_row["joint_key"]),
        active_cable_length_mm=_optional_float(
            calibration_row["active_cable_length_mm"]
        ),
        verified=bool(calibration_row["verified"]),
        verified_at=calibration_row["verified_at"],
        updated_at=calibration_row["updated_at"],
    )
    _validate(definition, binding, calibration, variant)
    return Joint(definition=definition, binding=binding, calibration=calibration)


def _optional_float(value: Any) -> float | None:
    return None if value is None else float(value)


# --- validation -----------------------------------------------------------


def _validate(
    definition: JointDefinition,
    binding: VariantBinding,
    calibration: JointCalibration,
    variant: str,
) -> None:
    key = definition.key

    if not definition.urdf_joint.startswith(URDF_JOINT_PREFIX):
        raise JointTableError(
            f"joint {key!r} is named {definition.urdf_joint!r} in the model; "
            f"joint states are published as {URDF_JOINT_PREFIX}<key>"
        )
    if definition.mechanical_min_rad > definition.mechanical_max_rad:
        raise JointTableError(
            f"joint {key!r} has mechanical limits "
            f"{definition.mechanical_min_rad!r} > {definition.mechanical_max_rad!r}"
        )
    if definition.operational_min_rad > definition.operational_max_rad:
        raise JointTableError(
            f"joint {key!r} has operational limits "
            f"{definition.operational_min_rad!r} > {definition.operational_max_rad!r}"
        )
    if (
        definition.operational_min_rad < definition.mechanical_min_rad
        or definition.operational_max_rad > definition.mechanical_max_rad
    ):
        raise JointTableError(
            f"joint {key!r} has operational limits "
            f"{definition.operational_min_rad!r}..{definition.operational_max_rad!r} "
            "outside its mechanical range "
            f"{definition.mechanical_min_rad!r}..{definition.mechanical_max_rad!r}"
        )
    if not math.isfinite(definition.ratio) or definition.ratio <= 0:
        raise JointTableError(
            f"joint {key!r} has ratio {definition.ratio!r}; expected a positive number"
        )
    if not math.isfinite(definition.zero_rad):
        raise JointTableError(f"joint {key!r} has a non-finite zero_rad")

    if binding.joint_key != key:
        raise JointTableError(
            f"joint {key!r} is bound as {binding.joint_key!r} on variant "
            f"{variant!r}"
        )
    if binding.polarity not in (-1, 1):
        raise JointTableError(
            f"joint {key!r} is bound with polarity {binding.polarity!r}; "
            "expected 1 or -1"
        )
    if binding.motor_soft_min_rad > binding.motor_soft_max_rad:
        raise JointTableError(
            f"joint {key!r} has motor soft limits "
            f"{binding.motor_soft_min_rad!r} > {binding.motor_soft_max_rad!r}"
        )

    if calibration.joint_key != key:
        raise JointTableError(
            f"joint {key!r} carries the calibration of {calibration.joint_key!r}"
        )
    if calibration.direction not in (-1, 1):
        raise JointTableError(
            f"joint {key!r} is calibrated with direction "
            f"{calibration.direction!r}; expected 1 or -1"
        )
    if not math.isfinite(calibration.offset_rad):
        raise JointTableError(f"joint {key!r} has a non-finite offset_rad")


def _curve(value: Any, joint_key: str) -> tuple[tuple[float, float], ...] | None:
    """Parse a stored curve: a list of ``[joint_rad, motor_rad]`` points."""
    if value is None:
        return None
    document = value
    if isinstance(value, (str, bytes)):
        try:
            document = json.loads(value)
        except json.JSONDecodeError as error:
            raise JointTableError(
                f"joint {joint_key!r} carries a curve that is not valid JSON: {error}"
            ) from error
    if not isinstance(document, list) or not document:
        return None

    points: list[tuple[float, float]] = []
    for index, point in enumerate(document):
        if (
            not isinstance(point, (list, tuple))
            or len(point) != 2
            or not all(isinstance(number, (int, float)) for number in point)
        ):
            raise JointTableError(
                f"joint {joint_key!r} carries curve point #{index} as {point!r}; "
                "expected [joint_rad, motor_rad]"
            )
        points.append((float(point[0]), float(point[1])))

    if len(points) < 2:
        raise JointTableError(
            f"joint {joint_key!r} carries a curve of {len(points)} point(s); "
            "interpolation needs at least two"
        )
    motor_increasing = points[1][1] > points[0][1]
    for index in range(1, len(points)):
        if points[index][0] <= points[index - 1][0]:
            raise JointTableError(
                f"joint {joint_key!r} carries a curve whose joint positions do not "
                f"increase at point #{index}"
            )
        if (points[index][1] > points[index - 1][1]) != motor_increasing:
            raise JointTableError(
                f"joint {joint_key!r} carries a curve whose motor positions are not "
                "monotonic"
            )
    return tuple(points)


# --- the transform itself -------------------------------------------------


def _linear_motor_rad(joint: Joint, joint_rad: float) -> float:
    definition = joint.definition
    calibration = joint.calibration
    return (
        calibration.direction * definition.ratio * (joint_rad - definition.zero_rad)
        + calibration.offset_rad
    )


def _interpolate(
    curve: Sequence[tuple[float, float]],
    value: float,
    *,
    joint_key: str,
    inverse: bool = False,
) -> float:
    """Read a curve in joint-to-motor order, or backwards when ``inverse``."""
    source = 1 if inverse else 0
    target = 0 if inverse else 1
    positions = [point[source] for point in curve]

    if value < positions[0] or value > positions[-1]:
        direction = "motor" if inverse else "joint"
        raise JointTableError(
            f"joint {joint_key!r} has a calibrated curve over "
            f"{positions[0]:.6f}..{positions[-1]:.6f} rad of {direction} position; "
            f"{value:.6f} rad is outside it"
        )

    for index in range(1, len(curve)):
        if value <= positions[index]:
            lower, upper = curve[index - 1], curve[index]
            span = positions[index] - positions[index - 1]
            if span == 0:  # pragma: no cover - the curve is validated to increase
                return lower[target]
            fraction = (value - positions[index - 1]) / span
            return lower[target] + fraction * (upper[target] - lower[target])
    return curve[-1][target]  # pragma: no cover - covered by the range check above


def _clamp_to_soft_limits(joint: Joint, motor_centideg: int) -> int:
    binding = joint.binding
    lower = rad_to_centideg(binding.motor_soft_min_rad)
    upper = rad_to_centideg(binding.motor_soft_max_rad)
    return max(lower, min(upper, motor_centideg))


def _name_index(joints: dict[str, Joint]) -> dict[str, str]:
    """Every name a joint answers to, checked for collisions."""
    names: dict[str, str] = {}
    for joint in joints.values():
        for name in (joint.key, joint.urdf_joint, joint.motor_name):
            known = names.get(name)
            if known is not None and known != joint.key:
                raise JointTableError(
                    f"the joint table maps {name!r} to both {known!r} and "
                    f"{joint.key!r}"
                )
            names[name] = joint.key
    return names

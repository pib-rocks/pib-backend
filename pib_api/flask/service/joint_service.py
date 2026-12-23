"""The joint data a release ships and the seed that writes it.

Three tables carry it: the release definition of every driven joint, the motor
that drives it on each hardware variant, and what one robot measured. The seed
restores the first two from the release and never rewrites the third, so a
calibration survives a re-seed.

Nothing here commits. The caller owns the transaction, which is what lets the
installer seed joints in the same transaction as the rest of the hardware.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

from model.joint_model import JointCalibration, JointDefinition, VariantBinding
from seed_profiles import UnknownHardwareVariantError, get_profile

#: The release catalogue ships beside this package, so it is found from the
#: module and not from the working directory.
CATALOGUE_PATH = Path(__file__).resolve().parents[1] / "joint_catalogue.json"

#: The release drives 26 joints; the seed refuses a catalogue that says otherwise.
EXPECTED_JOINT_COUNT = 26

#: The variants that drive all 26 joints. Every variant here gets its own binding
#: rows, so a robot whose variant is missing from this tuple cannot move its
#: joints at all: pib4edu was left out and its motors refused every command.
JOINT_DATA_VARIANTS = ("pib4edu", "pib5advanced", "pib5edu")

#: Rotation ranges in the hardware profiles are centidegrees.
_CENTIDEGREES_PER_DEGREE = 100.0

#: Nominal drive zero per joint family, in joint radians. ``zero_rad`` is added to the
#: motor angle, so a positive zero moves the motor's centre up the joint's range: a
#: shoulder servo that centres on the hanging arm covers 0..180 degrees, an elbow that
#: centres on the bent forearm 0..135. Nominal only - a per-robot calibration replaces
#: the measurement when re-calibrated.
NOMINAL_ZERO_RAD = {
    "shoulder_": math.pi / 2,
    "elbow_": math.pi / 4,
}

#: The finger linkages are not 1:1. The motors travel their full -90..+90 degree
#: range while a stretch finger moves 0..90 degrees and thumb opposition moves
#: 0..120 degrees. Their motor centre is therefore the middle of the joint range,
#: not the joint's zero: one motor radian is twice a stretch radian and 1.5 times
#: a thumb-opposition radian.
NOMINAL_FINGER_STRETCH_ZERO_RAD = math.pi / 4
NOMINAL_THUMB_OPPOSITION_ZERO_RAD = math.pi / 3
FINGER_STRETCH_RATIO = 2.0
THUMB_OPPOSITION_RATIO = 1.5


class JointCatalogueError(ValueError):
    """The joint catalogue cannot be used as shipped.

    Raised before the seed writes anything, so a broken release stops an install
    instead of half-populating the joint tables.
    """


def _utcnow() -> datetime:
    """Naive UTC, which is what the DateTime columns store."""
    return datetime.now(timezone.utc).replace(tzinfo=None)


def _centidegrees_to_radians(value: float) -> float:
    return math.radians(value / _CENTIDEGREES_PER_DEGREE)


def _catalogue_path(path: Path | str | None) -> Path:
    return Path(path) if path is not None else CATALOGUE_PATH


def _read_document(catalogue_path: Path) -> Mapping[str, Any]:
    try:
        text = catalogue_path.read_text(encoding="utf-8")
    except OSError as error:
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path} cannot be read: {error}. "
            "The release artifact is missing from this build."
        ) from error
    try:
        document = json.loads(text)
    except json.JSONDecodeError as error:
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path} is not valid JSON: {error}"
        ) from error
    if not isinstance(document, dict):
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path} must be a JSON object, "
            f"found {type(document).__name__}."
        )
    return document


def _entry_name(index: int, entry: Mapping[str, Any]) -> str:
    key = entry.get("key")
    return repr(key) if isinstance(key, str) and key else f"entry #{index}"


def _joint_entry(index: int, entry: Any, catalogue_path: Path) -> dict[str, Any]:
    """Validate one catalogue entry and return the fields the seed needs."""
    if not isinstance(entry, dict):
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path}: entry #{index} is "
            f"{type(entry).__name__}, expected an object."
        )

    for field in ("key", "urdfJoint"):
        value = entry.get(field)
        if not isinstance(value, str) or not value.strip():
            raise JointCatalogueError(
                f"Joint catalogue {catalogue_path}: {_entry_name(index, entry)} "
                f"has no {field}."
            )

    limits = entry.get("limitsRad")
    if (
        not isinstance(limits, list)
        or len(limits) != 2
        or not all(isinstance(value, (int, float)) for value in limits)
    ):
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path}: {_entry_name(index, entry)} needs "
            "limitsRad as two numbers."
        )
    lower, upper = float(limits[0]), float(limits[1])
    if lower > upper:
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path}: {_entry_name(index, entry)} has "
            f"limitsRad {lower} > {upper}."
        )

    return {
        "key": entry["key"],
        "urdf_joint": entry["urdfJoint"],
        "mechanical_min_rad": lower,
        "mechanical_max_rad": upper,
    }


def load_catalogue(
    path: Path | str | None = None,
    expected_keys: Iterable[str] | None = None,
) -> list[dict[str, Any]]:
    """Read and validate the release joint catalogue.

    ``expected_keys`` names the set the caller needs. Without it only the size
    and the uniqueness of the entries can be checked; a wrong count is still an
    error, it just cannot name the joint that is gone.
    """
    catalogue_path = _catalogue_path(path)
    document = _read_document(catalogue_path)

    joints = document.get("joints")
    if not isinstance(joints, list):
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path} has no 'joints' list."
        )

    entries = [
        _joint_entry(index, entry, catalogue_path) for index, entry in enumerate(joints)
    ]

    seen_keys: dict[str, int] = {}
    seen_urdf: dict[str, int] = {}
    for index, entry in enumerate(entries):
        for field, seen in (("key", seen_keys), ("urdf_joint", seen_urdf)):
            name = entry[field]
            if name in seen:
                raise JointCatalogueError(
                    f"Joint catalogue {catalogue_path} lists {field} {name!r} "
                    f"twice (entries #{seen[name]} and #{index})."
                )
            seen[name] = index

    if expected_keys is not None:
        expected = set(expected_keys)
        found = {entry["key"] for entry in entries}
        missing = sorted(expected - found)
        extra = sorted(found - expected)
        if missing or extra:
            details = []
            if missing:
                details.append("missing " + ", ".join(missing))
            if extra:
                details.append("unexpected " + ", ".join(extra))
            raise JointCatalogueError(
                f"Joint catalogue {catalogue_path} does not match the release: "
                + "; ".join(details)
                + "."
            )

    if len(entries) != EXPECTED_JOINT_COUNT:
        raise JointCatalogueError(
            f"Joint catalogue {catalogue_path} declares {len(entries)} driven "
            f"joints, the release has {EXPECTED_JOINT_COUNT}. It lists: "
            + ", ".join(entry["key"] for entry in entries)
            + "."
        )

    return entries


def _release_joint_keys() -> list[str]:
    """The joint keys the hardware profiles drive, sorted.

    The profiles are the other half of the contract: a catalogue entry without a
    motor or a motor without a catalogue entry is a broken release either way.
    """
    reference: list[str] | None = None
    for variant in JOINT_DATA_VARIANTS:
        try:
            profile = get_profile(variant)
        except UnknownHardwareVariantError as error:
            raise JointCatalogueError(
                f"Hardware variant {variant!r} has no seed profile to bind joints to."
            ) from error

        keys = sorted({str(name) for name in profile.motor_mapping})
        if len(keys) != EXPECTED_JOINT_COUNT:
            raise JointCatalogueError(
                f"Hardware variant {variant!r} maps {len(keys)} motors, the release "
                f"has {EXPECTED_JOINT_COUNT} driven joints: {', '.join(keys)}."
            )
        if reference is None:
            reference = keys
        elif keys != reference:
            only_here = sorted(set(keys) - set(reference))
            only_there = sorted(set(reference) - set(keys))
            details = []
            if only_here:
                details.append(f"only on {variant}: " + ", ".join(only_here))
            if only_there:
                details.append(
                    f"only on {JOINT_DATA_VARIANTS[0]}: " + ", ".join(only_there)
                )
            raise JointCatalogueError(
                f"Hardware variants {', '.join(JOINT_DATA_VARIANTS)} do not drive the "
                "same joints: " + "; ".join(details) + "."
            )

    return reference or []


def _nominal_zero_rad(key: str) -> float:
    for prefix, zero_rad in NOMINAL_ZERO_RAD.items():
        if key.startswith(prefix):
            return zero_rad
    if key.endswith("_stretch"):
        return NOMINAL_FINGER_STRETCH_ZERO_RAD
    if key.endswith("_opposition"):
        return NOMINAL_THUMB_OPPOSITION_ZERO_RAD
    return 0.0


def _nominal_ratio(key: str) -> float:
    if key.endswith("_stretch"):
        return FINGER_STRETCH_RATIO
    if key.endswith("_opposition"):
        return THUMB_OPPOSITION_RATIO
    return 1.0


def _definition_payloads(
    path: Path | str | None = None,
) -> list[dict[str, Any]]:
    """The rows a release definition seeds, before anything is written."""
    return [
        {
            **entry,
            "zero_rad": _nominal_zero_rad(entry["key"]),
            "operational_min_rad": entry["mechanical_min_rad"],
            "operational_max_rad": entry["mechanical_max_rad"],
            "ratio": _nominal_ratio(entry["key"]),
            "curve": None,
        }
        for entry in load_catalogue(path, expected_keys=_release_joint_keys())
    ]


def _effective_motor_settings(profile, joint_key: str) -> dict[str, Any]:
    settings = dict(profile.motor_parameter_defaults)
    settings.update(profile.motor_parameter_deviations.get(joint_key, {}))
    return settings


def _binding_payloads(
    definitions: Sequence[Mapping[str, Any]],
) -> dict[str, list[dict[str, Any]]]:
    """The binding rows per variant, validated before anything is written."""
    keys = [str(definition["key"]) for definition in definitions]
    payloads: dict[str, list[dict[str, Any]]] = {}

    for variant in JOINT_DATA_VARIANTS:
        try:
            profile = get_profile(variant)
        except UnknownHardwareVariantError as error:
            raise JointCatalogueError(
                f"Hardware variant {variant!r} has no seed profile to bind joints to."
            ) from error

        mapping = {str(name): value for name, value in profile.motor_mapping.items()}
        missing = sorted(set(keys) - set(mapping))
        extra = sorted(set(mapping) - set(keys))
        if missing or extra:
            details = []
            if missing:
                details.append("unmapped " + ", ".join(missing))
            if extra:
                details.append("not in the catalogue: " + ", ".join(extra))
            raise JointCatalogueError(
                f"Hardware variant {variant!r} does not drive the release joints: "
                + "; ".join(details)
                + "."
            )

        rows: list[dict[str, Any]] = []
        for key in keys:
            controller_number, motor_id = mapping[key]
            settings = _effective_motor_settings(profile, key)
            endpoint = settings.get("upper_endpoint")
            if endpoint not in ("min", "max"):
                raise JointCatalogueError(
                    f"Hardware variant {variant!r} gives joint {key!r} the drive "
                    f"endpoint {endpoint!r}; expected 'min' or 'max'."
                )
            try:
                rotation_min = float(settings["rotation_range_min"])
                rotation_max = float(settings["rotation_range_max"])
            except KeyError as error:
                raise JointCatalogueError(
                    f"Hardware variant {variant!r} gives joint {key!r} no "
                    f"{error.args[0]}; the binding needs the motor rotation range."
                ) from error

            rows.append(
                {
                    "variant": variant,
                    "joint_key": key,
                    "controller_number": int(controller_number),
                    "motor_id": int(motor_id),
                    "motor_name": key,
                    # A motor whose positive end is the range minimum drives the
                    # joint the other way round.
                    "polarity": -1 if endpoint == "min" else 1,
                    "ticks_per_rad": None,
                    "motor_soft_min_rad": _centidegrees_to_radians(rotation_min),
                    "motor_soft_max_rad": _centidegrees_to_radians(rotation_max),
                    "enabled": True,
                }
            )
        payloads[variant] = rows

    return payloads


def _upsert_definitions(
    session, payloads: Sequence[Mapping[str, Any]]
) -> dict[str, int]:
    stats = {"created": 0, "updated": 0}
    for payload in payloads:
        row = session.get(JointDefinition, payload["key"])
        if row is None:
            session.add(JointDefinition(**payload))
            stats["created"] += 1
            continue
        for field, value in payload.items():
            setattr(row, field, value)
        stats["updated"] += 1
    session.flush()
    return stats


def _upsert_bindings(
    session, payloads: Mapping[str, Sequence[Mapping[str, Any]]]
) -> dict[str, int]:
    stats = {"created": 0, "updated": 0}
    for rows in payloads.values():
        for payload in rows:
            row = session.get(
                VariantBinding, (payload["variant"], payload["joint_key"])
            )
            if row is None:
                session.add(VariantBinding(**payload))
                stats["created"] += 1
                continue
            for field, value in payload.items():
                setattr(row, field, value)
            stats["updated"] += 1
    session.flush()
    return stats


def _ensure_calibrations(session, joint_keys: Iterable[str]) -> dict[str, int]:
    """Create a nominal row per missing joint; never touch an existing one."""
    stats = {"created": 0, "preserved": 0}
    for joint_key in joint_keys:
        if session.get(JointCalibration, joint_key) is not None:
            stats["preserved"] += 1
            continue
        session.add(
            JointCalibration(
                joint_key=joint_key,
                direction=1,
                offset_rad=0.0,
                curve=None,
                active_cable_length_mm=None,
                updated_at=_utcnow(),
            )
        )
        stats["created"] += 1
    session.flush()
    return stats


def seed_joint_definitions(session, path: Path | str | None = None) -> dict[str, int]:
    """Write the release definition of all driven joints. A re-seed restores it."""
    return _upsert_definitions(session, _definition_payloads(path))


def seed_variant_bindings(session, path: Path | str | None = None) -> dict[str, int]:
    """Write the motor binding of every driven joint for every joint variant.

    The definitions are written too: a binding cannot exist without the joint it
    points at, and this keeps the call usable on its own.
    """
    definitions = _definition_payloads(path)
    _upsert_definitions(session, definitions)
    return _upsert_bindings(session, _binding_payloads(definitions))


def seed_joint_calibration(session, path: Path | str | None = None) -> dict[str, int]:
    """Add the nominal calibration rows that are missing; keep the measured ones."""
    definitions = _definition_payloads(path)
    _upsert_definitions(session, definitions)
    return _ensure_calibrations(session, [str(row["key"]) for row in definitions])


def seed_joint_data(
    session, path: Path | str | None = None
) -> dict[str, dict[str, int]]:
    """Seed definitions, bindings and calibrations in that order.

    Every payload is validated before the first row is written, so a broken
    catalogue leaves the joint tables as they were. The caller commits.
    """
    definitions = _definition_payloads(path)
    bindings = _binding_payloads(definitions)
    joint_keys = [str(row["key"]) for row in definitions]

    return {
        "definitions": _upsert_definitions(session, definitions),
        "bindings": _upsert_bindings(session, bindings),
        "calibrations": _ensure_calibrations(session, joint_keys),
    }

"""Offline hand calibration for pib 5. No database access or motor commands.

Run `python -m tools.finger_preview pib5advanced index_right_stretch --joint 45`.
The command line and measurement files use degrees. JointCurve uses radians.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from pib_joint_curve import JointCurve

# Reference half travel in motor degrees. A measured range can be much shorter.
HALF_TRAVEL = {"pib5edu": 90, "pib5advanced": 180}
DRIVES = {
    f"{finger}_{side}_stretch": 90
    for side in ("left", "right")
    for finger in ("index", "middle", "ring", "pinky", "thumb")
}
DRIVES.update({f"thumb_{side}_opposition": 120 for side in ("left", "right")})


def _validate_drive(variant: str, key: str) -> None:
    if variant not in HALF_TRAVEL:
        raise ValueError(f"unknown hand variant {variant!r}")
    if key not in DRIVES:
        raise ValueError(f"unknown hand drive {key!r}")


def nominal_curve(variant: str, key: str) -> JointCurve:
    """Linear offline reference. Minus and plus 180° are distinct stops."""
    _validate_drive(variant, key)
    stop = math.radians(HALF_TRAVEL[variant])
    return JointCurve(key, ((0.0, -stop), (math.radians(DRIVES[key]), stop)))


def _measured_curve(variant: str, key: str, pairs: object) -> JointCurve:
    """Read absolute joint and motor degrees in order of increasing joint angle."""
    _validate_drive(variant, key)
    if not isinstance(pairs, list) or len(pairs) < 2:
        raise ValueError(f"{key} needs at least the two measured stops")
    points = []
    for pair in pairs:
        if (
            not isinstance(pair, list)
            or len(pair) != 2
            or not all(type(v) in (float, int) and -180 <= v <= 180 for v in pair)
        ):
            raise ValueError(
                f"{key} needs finite [joint_deg, motor_deg] pairs within ±180°"
            )
        joint, motor = pair
        if abs(motor) > HALF_TRAVEL[variant]:
            raise ValueError(f"{key} motor reading exceeds the {variant} range")
        ticks = round(motor * 100)
        if abs(motor * 100 - ticks) > 1e-8:
            raise ValueError(f"{key} motor readings must be whole centidegrees")
        points.append([math.radians(joint), math.radians(ticks / 100)])
    if pairs[0][0] != 0 or pairs[-1][0] != DRIVES[key]:
        raise ValueError(f"{key} must cover joint angles 0 to {DRIVES[key]} degrees")
    return JointCurve.parse(key, points)


def _unique_keys(items):
    result = {}
    for name, value in items:
        if name in result:
            raise ValueError(f"duplicate calibration entry {name!r}")
        result[name] = value
    return result


def read_calibration(path: Path, variant: str) -> dict[str, JointCurve]:
    """Return only the measured drives for this robot. Never fill gaps from defaults."""
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique_keys)
    if not isinstance(data, dict) or data.get("variant") != variant:
        raise ValueError(f"expected a calibration for {variant}")
    rows = data.get("drives_deg")
    if not isinstance(rows, dict) or not rows:
        raise ValueError("drives_deg must contain at least one drive")
    return {key: _measured_curve(variant, key, pairs) for key, pairs in rows.items()}


def spool_radius_mm(variant: str, key: str, wire_mm: float = 0.8) -> float:
    """Radius at the centre of one cable layer. Used for reporting only."""
    _validate_drive(variant, key)
    if not math.isfinite(wire_mm) or wire_mm <= 0:
        raise ValueError("wire diameter must be finite and positive")
    if variant == "pib5advanced":
        groove = 19.4  # B62s on all twelve drives
    elif key.endswith("_opposition"):
        groove = 20.2  # B62
    elif key.startswith("thumb_"):
        groove = 26.8  # B63
    else:
        groove = 39.6  # B64 / B65
    return (groove + wire_mm) / 2


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("variant", choices=HALF_TRAVEL)
    parser.add_argument("key", choices=DRIVES, metavar="drive")
    parser.add_argument("--calibration", type=Path, help="per-robot JSON in degrees")
    parser.add_argument(
        "--wire-mm", type=float, default=0.8, help="diameter for take-up estimates"
    )
    query = parser.add_mutually_exclusive_group()
    query.add_argument("--joint", type=float, help="joint target in degrees")
    query.add_argument("--motor", type=float, help="motor feedback in degrees")
    args = parser.parse_args()
    try:
        if args.calibration is None:
            curve = nominal_curve(args.variant, args.key)
            print(
                "Nominal preview only. Calibrate each drive before hardware use.",
                file=sys.stderr,
            )
        else:
            measured = read_calibration(args.calibration, args.variant)
            if args.key not in measured:
                raise ValueError(f"missing measurement for {args.key}")
            curve = measured[args.key]

        radius = spool_radius_mm(args.variant, args.key, args.wire_mm)
        start = curve.points[0][1]
        if args.motor is not None:
            motor = math.radians(args.motor)
            joint = curve.joint_at(motor)
            print("motor_deg,joint_deg,take_up_mm")
            print(
                f"{args.motor:.5f},{math.degrees(joint):.5f},{abs(motor-start)*radius:.3f}"
            )
            return

        if args.joint is not None:
            targets = [math.radians(args.joint)]
        else:
            targets = sorted({q for q, _ in curve.points} | {curve.points[-1][0] / 2})
        rows = []
        for joint in targets:
            motor_deg = round(math.degrees(curve.motor_at(joint)) * 100) / 100
            motor = math.radians(motor_deg)
            feedback = curve.joint_at(motor)
            rows.append(
                f"{math.degrees(joint):.5f},{motor_deg:.2f},{math.degrees(feedback):.5f},"
                f"{abs(motor-start)*radius:.3f}"
            )
        print("joint_deg,motor_deg,feedback_deg,take_up_mm")
        print(*rows, sep="\n")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

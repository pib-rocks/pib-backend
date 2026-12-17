"""Offline pib 5 wrist model. No database access, ROS, or motor commands.

Run from the checkout with `python -m tools.wrist_preview --joint 15`.
All calculations use radians. Only CLI arguments and reports use degrees.
"""

from __future__ import annotations

import argparse
import math

from pib_joint_curve import JointCurve

# Reference dimensions (mm) from the older closed-chain Onshape assembly.
# A present-day URDF contains only the output joint, not the crank pivots.
WRIST_X, WRIST_Y = 114.9993, -10.0
CRANK, ROD, LEVER = 6.0, 115.0, 12.0
BEND = math.radians(30)
TRAVEL = math.radians(90)
NOMINAL = (-TRAVEL, 0.0, TRAVEL)


def crank_phase(bend: float) -> float:
    """Crank phase on the continuous branch through the neutral wrist.

    The wrist pin H is known. Intersect the crank circle with the rod circle
    about H. The plus root stays on the near side of both dead centres.
    """
    if not -BEND <= bend <= BEND:
        raise ValueError("wrist bend outside ±30 degrees")
    x = WRIST_X - LEVER * math.sin(bend)
    y = WRIST_Y + LEVER * math.cos(bend)
    d = math.hypot(x, y)
    cosine = (d * d + CRANK**2 - ROD**2) / (2 * CRANK * d)
    if not -1 < cosine < 1:
        raise ValueError("wrist target unreachable or at a dead centre")
    return math.atan2(y, x) + math.acos(cosine)


def wrist_bend(phase: float) -> float:
    """Close the linkage from a physical crank phase, independently of its inverse."""
    dx = CRANK * math.cos(phase) - WRIST_X
    dy = CRANK * math.sin(phase) - WRIST_Y
    d = math.hypot(dx, dy)
    cosine = (d * d + LEVER**2 - ROD**2) / (2 * LEVER * d)
    return math.atan2(dy, dx) - math.pi / 2 - math.acos(cosine)


def wrist_points(anchors: tuple[float, float, float] = NOMINAL) -> list[list[float]]:
    """Absolute [joint, motor] radians suitable for a temporary calibration.

    Anchors are the motor readings at -30°, neutral and +30° on ONE wrist.
    Scale each crank arc separately. This models a three-point calibration,
    not a claim that the shaft turns exactly 90° on each side of zero.
    """
    low, middle, high = anchors
    if not all(-TRAVEL <= v <= TRAVEL for v in anchors) or not (
        low < middle < high or low > middle > high
    ):
        raise ValueError("motor anchors must be strictly monotone within ±90 degrees")
    if any(
        abs(math.degrees(v) * 100 - round(math.degrees(v) * 100)) > 1e-8
        for v in anchors
    ):
        raise ValueError("motor anchors must be representable in whole centidegrees")

    neutral = crank_phase(0.0)
    points = []
    # Sample more densely at the ends, where a small bend spans many motor ticks.
    # Only table lookups are needed in the driver.
    steps = 180
    for sign, stop in ((-1, low), (1, high)):
        arc = crank_phase(sign * BEND) - neutral
        half = []
        for i in range(1, steps):
            fraction = 1 - (1 - i / steps) ** 2
            angle = wrist_bend(neutral + fraction * arc)
            half.append([angle, middle + fraction * (stop - middle)])
        half.append([sign * BEND, stop])
        if sign < 0:
            points.extend(reversed(half))
            points.append([0.0, middle])
        else:
            points.extend(half)
    return points


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--joint", type=float, help="slider target in degrees")
    group.add_argument("--motor", type=float, help="motor feedback in degrees")
    parser.add_argument(
        "--anchors",
        nargs=3,
        type=float,
        default=(-90, 0, 90),
        metavar=("LOW", "ZERO", "HIGH"),
        help="motor degrees at -30, 0 and +30 degrees of wrist bend",
    )
    args = parser.parse_args()
    try:
        anchors = tuple(map(math.radians, args.anchors))
        curve = JointCurve.parse("wrist", wrist_points(anchors))
        if args.motor is not None:
            bend = curve.joint_at(math.radians(args.motor))
            print(f"Estimated wrist angle: {math.degrees(bend):.5f} deg")
            return
        targets = [args.joint] if args.joint is not None else range(-30, 31, 5)
        print("wrist_deg,motor_deg,feedback_deg")
        for target in targets:
            motor = curve.motor_at(math.radians(target))
            command = round(math.degrees(motor) * 100) / 100
            feedback = curve.joint_at(math.radians(command))
            print(f"{target:.5f},{command:.2f},{math.degrees(feedback):.5f}")
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()

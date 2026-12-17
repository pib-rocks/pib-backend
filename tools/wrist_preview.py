"""Offline pib 5 wrist model. No database access, ROS, or motor commands.

Run from the checkout with `python -m tools.wrist_preview --joint 15`.
All calculations use radians. Only CLI arguments and reports use degrees.
"""

from __future__ import annotations

import argparse
import math

from pib_joint_curve import JointCurve

# Nominal pivot distances (mm) in the C19 shell plane (-Y, -Z). The two
# left Onshape test assemblies agree to 0.001 mm. The production URDF
# only needs the output joint.
WRIST_X, WRIST_Y = 114.9993, -10.0
CRANK, ROD, LEVER = 6.0, 115.0, 12.0
BEND = math.radians(30)
TRAVEL = math.radians(90)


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


def turning_points() -> tuple[float, float]:
    """Crank displacements from neutral when the rod and crank align."""
    neutral = crank_phase(0.0)
    span = math.hypot(WRIST_X, WRIST_Y)
    bearing = math.atan2(WRIST_Y, WRIST_X)

    def at_alignment(distance: float) -> float:
        # The lever pin is distance from the motor and LEVER from the wrist.
        cosine = (span**2 + distance**2 - LEVER**2) / (2 * span * distance)
        pin_angle = bearing + math.acos(cosine)
        phase = pin_angle if distance > ROD else pin_angle + math.pi
        return phase - neutral

    return at_alignment(ROD + CRANK), at_alignment(ROD - CRANK)


def _half_curve(arc: float, start: float, stop: float, end_bend: float):
    """Sample from neutral towards one stop, excluding neutral itself."""
    neutral = crank_phase(0.0)
    # Denser near the dead centres. Include the independent 45 degree check.
    fractions = {1 - (1 - i / 180) ** 2 for i in range(1, 180)}
    if abs(arc) > math.pi / 4:
        fractions.add((math.pi / 4) / abs(arc))
    for f in sorted(fractions):
        yield [wrist_bend(neutral + f * arc), start + f * (stop - start)]
    yield [end_bend, stop]


def cad_points(side: str) -> list[list[float]]:
    """Unscaled Onshape reference for the correctly indexed crank.

    Left uses the observed Edu mate sign. Right uses the mirrored axis of the
    earlier CAD assembly. Neither sign is a hardware polarity setting.
    """
    if side not in ("left", "right"):
        raise ValueError("specify left or right")
    sign = -1 if side == "left" else 1
    neutral = crank_phase(0.0)
    lower_turn, upper_turn = turning_points()

    def half(bend: float):
        # Select the first solution from neutral, intersect with motor travel,
        # then round *towards* neutral to keep feedback on the same arc.
        arc = crank_phase(bend) - neutral
        if not lower_turn < arc < upper_turn:
            raise ValueError("target crosses a crank turning point")
        ticks = math.floor(math.degrees(min(abs(arc), TRAVEL)) * 100)
        arc = math.copysign(math.radians(ticks / 100), arc)
        return list(_half_curve(arc, 0.0, sign * arc, wrist_bend(neutral + arc)))

    return [*reversed(half(-BEND)), [0.0, 0.0], *half(BEND)]


def wrist_points(anchors: tuple[float, float, float]) -> list[list[float]]:
    """Absolute [joint, motor] radians from explicit calibration readings.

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
    lower = _half_curve(crank_phase(-BEND) - neutral, middle, low, -BEND)
    upper = _half_curve(crank_phase(BEND) - neutral, middle, high, BEND)
    return [*reversed(list(lower)), [0.0, middle], *upper]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--joint", type=float, help="slider target in degrees")
    group.add_argument("--motor", type=float, help="motor feedback in degrees")
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--side",
        choices=("left", "right"),
        help="CAD reference (default left). Right uses the historical mirrored axis",
    )
    source.add_argument(
        "--anchors",
        nargs=3,
        type=float,
        metavar=("LOW", "ZERO", "HIGH"),
        help="explicit motor readings at -30, 0 and +30 degrees, including direction",
    )
    args = parser.parse_args()
    try:
        if args.anchors is None:
            side = args.side or "left"
            curve = JointCurve.parse(f"wrist_{side}", cad_points(side))
        else:
            curve = JointCurve.parse(
                "wrist", wrist_points(tuple(map(math.radians, args.anchors)))
            )
        if args.motor is not None:
            bend = curve.joint_at(math.radians(args.motor))
            print(f"Estimated wrist angle: {math.degrees(bend):.8f} deg")
            return
        targets = (
            [math.radians(args.joint)]
            if args.joint is not None
            else [
                curve.points[0][0],
                *map(math.radians, range(-25, 26, 5)),
                curve.points[-1][0],
            ]
        )
        print("wrist_deg,motor_deg,feedback_deg")
        for target in targets:
            motor = curve.motor_at(target)
            command = round(math.degrees(motor) * 100) / 100
            feedback = curve.joint_at(math.radians(command))
            print(
                f"{math.degrees(target):.8f},{command:.2f},{math.degrees(feedback):.8f}"
            )
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()

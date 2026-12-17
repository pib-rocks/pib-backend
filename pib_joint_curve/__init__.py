"""Invertible tables of absolute (joint, motor) radians, shared by Flask and ROS.

The motor coordinate already includes calibration. Actuator polarity is applied
at the hardware boundary. Neither is applied to an interpolated value again.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


class CurveError(ValueError):
    """A malformed table or a request beyond its calibrated span."""


@dataclass(frozen=True)
class JointCurve:
    key: str
    points: tuple[tuple[float, float], ...]

    @classmethod
    def parse(cls, key: str, data: object) -> JointCurve | None:
        """Validate once on load. Null and the legacy empty list mean linear."""
        if data is None or data == []:
            return None
        if not isinstance(data, list) or len(data) < 2:
            raise CurveError(f"joint {key!r} needs at least two curve points")
        points = []
        for i, point in enumerate(data):
            if (
                not isinstance(point, (list, tuple))
                or len(point) != 2
                or not all(type(v) in (float, int) and math.isfinite(v) for v in point)
            ):
                raise CurveError(
                    f"joint {key!r} needs a finite [joint_rad, motor_rad] "
                    f"pair at curve point {i}"
                )
            joint, motor = point
            if points:
                prev_joint, prev_motor = points[-1]
                if joint <= prev_joint:
                    raise CurveError(
                        f"joint {key!r} curve must increase in joint angle at point {i}"
                    )
                if motor == prev_motor or (
                    i > 1 and (motor > prev_motor) != (prev_motor > points[0][1])
                ):
                    raise CurveError(
                        f"joint {key!r} curve needs strictly monotonic motor angles "
                        f"at point {i}"
                    )
            points.append((float(joint), float(motor)))
        return cls(key, tuple(points))

    @property
    def motor_limits(self) -> tuple[float, float]:
        first, last = self.points[0][1], self.points[-1][1]
        return min(first, last), max(first, last)

    def motor_at(self, joint_rad: float) -> float:
        return self._lookup(joint_rad, 0)

    def joint_at(self, motor_rad: float) -> float:
        return self._lookup(motor_rad, 1)

    def _lookup(self, value: float, source: int) -> float:
        """Binary search in either direction without allocating a list per frame."""
        points = self.points
        first, last = points[0][source], points[-1][source]
        if not min(first, last) <= value <= max(first, last):
            name = "motor" if source else "joint"
            raise CurveError(
                f"joint {self.key!r} {name} angle {value!r} outside calibrated "
                f"curve {first:.6f}..{last:.6f} rad"
            )
        lo, hi = 0, len(points) - 1
        increasing = first < last
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if (value < points[mid][source]) == increasing:
                hi = mid
            else:
                lo = mid
        a, b = points[lo], points[hi]
        target = 1 - source
        if value == b[source]:
            return b[target]
        fraction = (value - a[source]) / (b[source] - a[source])
        return a[target] + fraction * (b[target] - a[target])

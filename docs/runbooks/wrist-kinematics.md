# Wrist kinematics in the offline preview (PR-2457)

The Cerebra slider and `dof_wrist_left` / `dof_wrist_right` stay in joint
radians. The viewer already rotates the palm through the requested angle.
Only the backend relates it to the motor. The examples below use degrees.

Run from the repository root with Python 3.12. These commands do not connect
to a robot, read a database or install a calibration.

```sh
python -m tools.wrist_preview
python -m tools.wrist_preview --joint 15
python -m tools.wrist_preview --motor 45
python -m tools.wrist_preview --anchors 86 2 -88 --joint 0
```

The default simulation maps −30°, 0° and +30° of wrist bend to −90°, 0° and
+90° of motor travel. The last example uses synthetic reversed readings with a
2° centre. Enter motor readings in order of increasing **joint** angle.

```mermaid
xychart-beta
    title "Nominal wrist bend versus motor travel"
    x-axis "Motor (degrees)" [-90, -75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75, 90]
    y-axis "Wrist (degrees)" -30 --> 30
    line [-30, -28.817, -25.532, -20.549, -14.340, -7.354, 0, 7.495, 14.574, 20.806, 25.729, 28.900, 30]
```

## Physical crank and calibrated motor coordinates

The [earlier Onshape assembly](https://github.com/pib-rocks/pib-3d/blob/6df75d9358dd3cd555fb9b206eeefaa304592dea/urdf/pib.urdf)
places the wrist axis at (114.9993, −10) mm relative to the crank axis in
the linkage plane. The eccentric radius is 6 mm, the rod length is 115 mm
and the palm lever is 12 mm. Two projected pin pairs in the tests come
from this assembly. The December 16 GLB files for both variants agree on
the 12 mm centre distance between the pivot and rod bores in both D01 palms.
They omit the crank and rod, so the remaining dimensions still need checking.

For each target, intersect the 6 mm crank circle with a 115 mm circle around
the moving palm pin. Follow the solution through neutral. Relative to neutral,
the estimated turning points are −89.157° and +90.864°. The first solutions
for −30° and +30° are −88.898° and +90.781°. These are **geometric crank
angles** before applying any calibration. A full-turn mechanism can reach
the same bend twice. The controller must stay on one continuous arc.

The preview scales each half of this arc to its two motor references.
It samples the linkage more densely near the stops and produces 361
`[joint_rad, motor_rad]` pairs. Both the driver and the API interpolate
this same table. A calibrated curve already includes direction and offset.
Actuator polarity stays at the hardware boundary. A measurement outside
the table is rejected. The slider range is the intersection of the model,
the calibrated range and the motor soft limits.

## Validation and release boundary

The tests use temporary databases and fake actuators. They exercise both
variants, both hands, stored poses, ROS feedback and a 6,001-position sweep.
The maximum slider round-trip error after rounding to motor centidegrees
was 0.00252° in the nominal simulation. This measures software precision.

```sh
python -m pytest -q tests/unit/test_wrist_curve.py tests/unit/test_motor_control_joint_space.py
```

The installer does not seed this estimate. A machine without a stored curve
keeps its existing linear conversion. Before hardware use, verify the crank
dimensions, direction, neutral and safe end stops for each side and variant.
Record the motor readings at the three references and check independent
intermediate positions. If a target is physically unreachable, narrow the
accepted range. Keep the existing motor limits. Recheck calibration on a
variant change because the calibration row is keyed by joint alone.

Review stored poses before enabling a new curve. They contain motor
centidegrees and may correspond to different joint angles after calibration.
The preview does not migrate or delete them.

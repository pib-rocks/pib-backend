# Wrist kinematics in the offline preview (PR-2457)

Cerebra and the URDF use the palm angle, nominally −30° to +30°. The
backend converts between joint radians and motor readings. The viewer needs
only `dof_wrist_left` and `dof_wrist_right`. No moving rod, eccentric or
closed chain is needed in the production export.

## Run without a robot

From the repository root, use Python 3.12. These commands use degrees at
the command line. They never open a database or send motor commands.

```sh
python -m tools.wrist_preview
python -m tools.wrist_preview --side left --joint 15
python -m tools.wrist_preview --side left --motor 45
python -m tools.wrist_preview --side right --joint -20.75935
```

With the indexed left crank, a +15° wrist target gives a −31.22° motor
command and +14.99926° feedback. A +45° motor reading gives −20.75940°.
The right example gives −45° using the historical right motor axis.

```mermaid
xychart-beta
    title "Left wrist bend over the usable crank arc (CAD samples)"
    x-axis "Left crank mate (degrees)" [-90, -75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75]
    y-axis "Wrist (degrees)" -30 --> 30
    line [29.99647, 28.80493, 25.58618, 20.65945, 14.45849, 7.43206, 0, -7.44367, -14.50479, -20.75940, -25.73867, -28.95499]
```

## Evidence by side and variant

Project into the forearm shell C19 plane (−Y, −Z) in millimetres. Use the
motor shaft as origin. The [earlier Onshape assembly](https://github.com/pib-rocks/pib-3d/blob/6df75d9358dd3cd555fb9b206eeefaa304592dea/urdf/pib.urdf)
puts both wrist pivots at (114.9993, −10). The separate left test exports
agree within 0.001 mm, with a 6 mm crank, 115 mm rod between pin centres
and 12 mm palm lever. The two full GLB exports confirm the 12 mm D01 lever,
the +X hinge axis in the local C19 frame and ±30° nominal limits on all
four wrists. They omit the drive links.

| Wrist | Independent reference | Assumption still to check |
| --- | --- | --- |
| Edu left | Onshape at 0° and +45° gives 0° and −20.75935° respectively. The crank axis is −X. | Physical zero, polarity and stops |
| Advanced left | Old exports gave 0° at −3.30854° and +20.39400° at +41.69139°. Rotating the eccentric by 180° in the reconstruction predicts the Edu positions within 0.001°. | Corrected installation and physical limits |
| Edu right | The historical right crank axis is +X. Its pin and lever at the exported pose close the linkage within 0.001 mm. | Current right crank index, direction and physical limits |
| Advanced right | Same hinge and lever as Edu right in the full model. | Uses the same historical right drive geometry pending a separate check |

The old left Advanced offset belongs to the reversed assembly. Do not
carry either −3.31° or a half turn into software. CAD mate signs describe
coordinates. Physical actuator polarity is checked at the hardware boundary.

## Invertible travel

For each wrist angle, intersect the 6 mm crank circle with the 115 mm circle
about the moving palm pin. Follow the first solution from neutral. The
geometric crank phase at neutral is 89.34230°. Crank displacement increases
opposite to the left motor mate and along the historical right mate.

A full revolution gives two possible motor positions for most wrist angles.
The rod and crank align at geometric displacements −89.15655° and +90.86391°.
The first solutions for wrist −30° and +30° occur at −88.89847° and
+90.78083°. The second exceeds the ±90° motor envelope. The preview
intersects the first arc with the two angle limits and rounds motor stops
towards neutral to whole centidegrees. It never wraps to a second solution.

| Wrist angle in the unscaled model | Left motor mate | Right motor mate |
| --- | ---: | ---: |
| −29.99997639° | +88.89° | −88.89° |
| 0° | 0° | 0° |
| +29.99647465° | −90.00° | +90.00° |

The displayed limits round to ±30°. The API uses the actual bounds of a
loaded table, intersected with the operational and motor soft limits.
An exact ±30° target lies outside this reference. For example, the left
preview rejects both `--joint 30` and `--motor 90`. Avoid extrapolating or
moving a stop to force a nominal endpoint.

## Calibration and checks

The preview samples 363 pairs of absolute `[joint_rad, motor_rad]` values,
more densely near the stops. The API and driver interpolate the same table
in both directions. Its motor values include direction and offset already.
The actuator still applies its own tick polarity. No linkage calculation
runs in the renderer.

Only use the optional three-point fit when the **same wrist** reaches
−30°, 0° and +30° safely. Supply motor readings in that joint order. The
following synthetic example has a reversed sign and a +2° centre.

```sh
python -m tools.wrist_preview --anchors 86 2 -88 --joint 0
python -m pytest -q tests/unit/test_wrist_curve.py tests/unit/test_motor_control_joint_space.py
```

The tests use temporary databases and simulated actuators. They check
both variants, both directions, stored poses, ROS feedback and refused
commands. Across 6,001 targets per side, the maximum error after rounding
the command to centidegrees was 0.00250° or less against table feedback
and 0.00261° or less against the geometric model. Across all 17,890
accepted centidegree readings per side the feedback interpolation error
was below 0.00036°. These numbers measure software precision only.

No installer seeds a CAD estimate. Without a curve the existing linear
mapping remains active. Before enabling a curve, verify neutral, direction,
safe stops and independent intermediate positions for each wrist on each
variant. If the stops differ, restrict the usable interval to measured
travel. Recheck calibration on a variant change because the calibration row
is keyed by joint alone. Stored poses contain motor centidegrees, so review
them before changing a calibration. The preview leaves them untouched.

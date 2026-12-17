# Finger and thumb calibration preview (PR-2459)

Run the preview from the repository root with Python 3.12. It uses the same
reversible angle table as [the wrist](wrist-kinematics.md). It works offline,
reads no robot database and sends no commands. It leaves the installed
defaults, existing calibrations, poses and viewer unchanged.

## Check the reference motion

```sh
python -m tools.finger_preview pib5edu index_right_stretch
python -m tools.finger_preview pib5advanced index_right_stretch --joint 67.5
python -m tools.finger_preview pib5advanced thumb_left_opposition --motor 90
```

The second command gives +90° at the motor. The third gives 90° of thumb
opposition. Only the command line, its CSV output and measurement files
use degrees. The API and driver share `[joint_rad, motor_rad]` pairs.
The motor angle includes the measured offset and direction. The actuator
applies its own tick polarity once.

| Joint | Joint start / middle / end | Edu motor | Advanced motor |
| --- | --- | --- | --- |
| Long finger flexion | 0° / 45° / 90° | −90° / 0° / +90° | −180° / 0° / +180° |
| Thumb flexion | 0° / 45° / 90° | −90° / 0° / +90° | −180° / 0° / +180° |
| Thumb opposition | 0° / 60° / 120° | −90° / 0° / +90° | −180° / 0° / +180° |

These are provisional, linear reference spans for all twelve hand drives.
The two Advanced endpoints represent distinct absolute positions on one
turn. Wrapping the angle would map open and closed to the same position.
The 18 passive finger joints remain coupled by the viewer.

**Measure each drive before hardware use.** Advanced thumb flexion and
opposition can require different strokes, potentially below 180° each.
A [previous camera test of the right index finger](https://github.com/pib-rocks/pib-3d/pull/19)
showed movement only between −90° and +90°. Confirm the fitted spool and
usable travel on the actual robot. Never use a full reference sweep to
discover an end stop.

## Interpret cable take-up

The GLB groove diameters give the following ideal take-up at full nominal
travel with one layer of 0.8 mm fluorocarbon.

| Drive | Edu groove | Edu, 180° | Advanced groove | Advanced, 360° |
| --- | ---: | ---: | ---: | ---: |
| Long fingers | 39.6 mm (B64/B65) | 63.46 mm | 19.4 mm (B62s) | 63.46 mm |
| Thumb flexion | 26.8 mm (B63) | 43.35 mm | 19.4 mm (B62s) | 63.46 mm |
| Thumb opposition | 20.2 mm (B62) | 32.99 mm | 19.4 mm (B62s) | 63.46 mm |

Advanced uses the same spool for all six drives per hand because a smaller
thumb spool would collide with adjacent parts. The preview computes spool
take-up as the absolute motor displacement from the start in radians times
half the sum of groove diameter and wire diameter. Use `--wire-mm` to change
the diameter for this estimate. It does not determine the motor limits.

The long finger simulation predicted approximately 49 mm of pull. The CAD
estimate was about 51 mm. The remaining travel allows for stretch of the
wire, compression of the PTFE tubes, slack and preload. The actual reserve
depends on load and assembly. A less elastic line such as Dyneema may need
shorter travel. Repeat the measurements after changing the cable, routing
or tension.

## Check recorded measurements

Use a separate file for each robot. Record the variant, hand and joint.
Use `index`, `middle`, `ring`, `pinky` or `thumb`, then `left` or `right`,
then `stretch`. The two independent opposition keys are
`thumb_left_opposition` and `thumb_right_opposition`.

1. Establish the safe usable interval for each drive independently. Record
   the motor reading at each observed joint position, including the two
   stops and an intermediate point. Check motion in both directions. If the
   joint cannot reach its nominal endpoints safely, leave it out and review
   the physical range instead of relabelling a partial movement.
2. Enter absolute `[joint_deg, motor_deg]` pairs in increasing joint order.
   Use motor readings in the driver's sign convention to 0.01°. Readings
   must strictly increase or strictly decrease. Repeat measurements if slack
   or hysteresis makes the inverse ambiguous.
3. Check extra positions between the supplied points in both directions.
   A missing drive, mismatched variant, duplicate entry, reversal within a
   curve or request outside a measured interval is rejected. A calibration
   file never fills missing drives with the nominal reference.

This **synthetic** example exercises 140° of flexion motor travel and 120°
of reversed opposition travel. Save as `example-hand.json` for offline use.

```json
{
  "variant": "pib5advanced",
  "drives_deg": {
    "thumb_left_stretch": [[0, -65], [45, -7.5], [90, 75]],
    "thumb_left_opposition": [[0, 78], [120, -42]]
  }
}
```

```sh
python -m tools.finger_preview pib5advanced thumb_left_stretch --calibration example-hand.json --joint 67.5
python -m tools.finger_preview pib5advanced thumb_left_opposition --calibration example-hand.json --motor 18
python -m pytest -q tests/unit/test_finger_preview.py
```

Expect +33.75° motor angle for flexion and 60° joint angle for opposition.
Tests use temporary Edu and Advanced databases. They verify the API limits,
pose storage in centidegrees, driver feedback and a narrower motor limit.
Each nominal curve was checked at 10,008 targets. The maximum joint error
from centidegree rounding was below 0.00334°. Including the Advanced
4096-tick conversion gave up to 0.030° error because +180° maps to tick
4095. These are numerical errors only. The physical response still needs
independent measurement.

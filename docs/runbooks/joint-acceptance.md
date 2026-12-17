# Per-joint hardware acceptance (stage S8)

Use this after a joint has been calibrated, after a mechanical repair on one arm,
or after a hardware-variant switch, and before a robot is handed to children.
It takes **one joint at a time**, measures it, moves it to the positions a
verification reports and writes down what it saw.

The tool is `tools/joint_acceptance.py`. It measures the joint, steps it in
`--mode step`, or checks `step`, `zero`, `min`, `max` (and `hands` on finger and
thumb joints) in `--mode full` and writes a JSON report.

Nothing moves without `--confirm-motion`, and nothing moves while the
`/bricklet/preflight` gate is red.

## Preconditions

- **Test area.** One robot, standing or lying so the joint under test can travel
  its full range without hitting anything. Nothing held, no child nearby.
- **E-stop within reach**, and known to work. The runner does not press it.
- **Motor power on** (the SSR is closed) and the motors node publishing:
  `ros2 topic echo /joint_states --once` answers non-zero positions. Right after
  an SSR power cycle the bus needs a few seconds to answer.
- **A green wiring preflight**:
  `python tools/bricklet_preflight.py --base-url http://localhost:5000` exits `0`.
  The runner asks the same endpoint and refuses to move anything if it is not
  `ok: true`.
- **The joint's calibration row exists** (the joint is listed by `GET /joints`).

## Where it runs

The runner needs `rclpy`, the `datatypes` services and `trajectory_msgs`, so it
runs **inside the ros-motors image**, next to the node that owns the bus. A host
Python has no ROS, and the tool says so (`ros_unavailable`) instead of pretending.

The image is built from the release and does not ship this file, so mount the
checkout read-only and run it with the container's Python. A one-off container on
the same DDS domain as `ros-motors` sees `/joint_states` and
`/apply_joint_trajectory` without any extra setup:

```bash
docker run --rm -it --network pib-network \
  --device-cgroup-rule 'c 166:* rmw' --device-cgroup-rule 'c 188:* rmw' \
  -v /home/pib/app/data:/data:ro \
  -v "$PWD":/repo:ro \
  -e FLASK_API_BASE_URL=http://flask-app:5000 \
  -e TINKERFORGE_HOST=host.docker.internal \
  -e ROS_DOMAIN_ID=0 \
  ghcr.io/pib-rocks/pib-backend-ros-motors:develop \
  bash -lc 'source /opt/ros/jazzy/setup.bash &&
    source /app/ros2_ws/install/setup.bash &&
    python3 /repo/tools/joint_acceptance.py --joint elbow_left \
      --report /tmp/joint-acceptance-elbow_left.json'
```

Set `ROS_DOMAIN_ID` to whatever `ros-motors` uses. `/data` is mounted because the
image's driver reads its joint tables from the backend database there; the runner
itself only needs the API and the two ROS names.

The report lands in the container's `/tmp`, so mount a host directory when it has
to be kept:

```bash
  -v /home/pib/app/acceptance:/reports \
  ... python3 /repo/tools/joint_acceptance.py --report /reports/elbow_left.json
```

## Report-only first

Without `--confirm-motion` the runner moves nothing. It asks the preflight, reads
`GET /joints`, reads `/joint_states` and prints the moves it *would* make:

```bash
python3 /repo/tools/joint_acceptance.py --joint elbow_left
```

Exit `0` when every read worked and every joint has a start position, `1` when a
check failed, `2` when the run was refused before it started (red preflight,
unknown joint, malformed payload) and `3` when the tool itself broke.

A short summary goes to stdout. With `--report <path>` the JSON is written there
(atomically, so a half-written file never looks like a result); without it the
JSON follows the summary on stdout, which is what makes a report-only run show the
whole plan it would follow.

## Step mode

```bash
python3 /repo/tools/joint_acceptance.py --joint elbow_left --confirm-motion
```

For each joint: read the start, command `+5°`, wait for it to settle inside
`--tolerance-deg` (default `2°`), then command the start again and measure. A
joint already at its upper limit steps down instead, and a joint with less travel
than the tolerance is refused (`no_step_room`) rather than passing without
moving.

Step mode only proves the joint moves, in the right direction,
and settles, without sweeping zero, min and max.

## Full mode

```bash
python3 /repo/tools/joint_acceptance.py --joint elbow_left \
  --mode full --confirm-motion
```

Full mode checks the full travel positions:

| check | target | for a hand joint |
| --- | --- | --- |
| `step` | `+5°` from the measured start (and `-5°` for a hand joint) | yes |
| `zero` | the joint's `zeroRad` from `GET /joints` | - |
| `min` | the joint's `minRad` | plus `hands` |
| `max` | the joint's `maxRad` | plus `hands` |

Every target is clamped into `[minRad, maxRad]`; the report says `clamped: true`
when it had to be. The joint is then commanded back to where the run found it.

A check is true only when its own measurement settled inside the tolerance, so a
check nobody measured is `false`. Any failed check exits non-zero.

One joint failing stops the run: the following joints are recorded as not
attempted and nothing else is commanded.

## What the report contains

`--report <path>` writes JSON (atomically) instead of only printing:

```json
{
  "schemaVersion": 1,
  "tool": "joint_acceptance",
  "timestamp": "2026-12-14T16:00:00+00:00",
  "api": "http://flask-app:5000",
  "mode": "full",
  "motionRequested": true,
  "motionPerformed": true,
  "operator": null,
  "note": null,
  "variant": "pib5edu",
  "preflight": {"ok": true, "issues": []},
  "warnings": [],
  "joints": [
    {
      "key": "elbow_left",
      "urdfJoint": "dof_elbow_left",
      "handJoint": false,
      "limitsRad": {"min": 0.0, "zero": 0.7854, "max": 2.35619},
      "requiredChecks": ["step", "zero", "min", "max"],
      "startRad": 0.9,
      "mode": "full",
      "plannedTargets": [{"name": "step_positive", "targetRad": 0.9873,
                          "checks": ["step"], "clamped": false}],
      "steps": [{"name": "step_positive", "targetRad": 0.9873,
                 "measuredRad": 0.9861, "errorRad": -0.0012,
                 "settled": true, "directionOk": true, "passed": true,
                 "error": null}],
      "checks": {"step": true, "zero": true, "min": true, "max": true},
      "endRad": 0.9,
      "returnedToStart": true,
      "crossCheck": {"performed": false},
      "pass": true,
      "error": null,
      "errorCode": null
    }
  ],
  "blocked": null,
  "pass": true,
  "exitCode": 0
}
```

`blocked` carries the refusal that stopped the run (`preflight_not_ok`,
`unknown_joint`, `motion_refused`, `joint_states_missing`,
...) and the report keeps everything learned before it.

## Units

Every number in the report and every commanded target is **joint radians**, read
from `/joint_states` (`dof_<key>` names) and sent to `/apply_joint_trajectory`,
which takes `trajectory_msgs/JointTrajectory` positions in radians.

`/get_all_joint_positions` answers **motor centidegrees**, before the calibration
transform, so it is never a source of a measured joint angle and never a verdict.
`--cross-check` reads it and records the number next to the radians it stands
for; a difference between them is the calibration, not a failure.

## After a run

- Keep the JSON reports with the robot's paperwork: they are the record of which
  joint was moved where, and what it measured.

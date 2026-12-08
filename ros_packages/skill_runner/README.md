# skill_runner

Plays a Skill Lab skill (`policy.onnx` + `policy.json` from `/data/skill-lab/skills/<id>/`) on pib:

- input: `/joint_states` (measured positions), the camera estimate (not wired yet), the task's place;
- output: every 0.1 s one `datatypes/srv/ApplyJointTrajectory` request on `/apply_joint_trajectory`
  with the next 10 commands (0.2 s) of the network's chunk, arm and hand motors in radians;
- control: `std_msgs/String` JSON on `/skill_runner/command` (`{"cmd": "run" | "stop", ...}`), status
  back on `/skill_runner/status`, `std_msgs/Bool` e-stop on `/skill_runner/estop`.

Dry runs (VirtualBox, or until `joint_map.verified` is true in `config/runner.yaml`) publish the same
trajectories on `/skill_runner/preview` and send nothing to the motors. `core.py` holds all the logic
without ROS; `test/test_core.py` runs it with `pytest`.

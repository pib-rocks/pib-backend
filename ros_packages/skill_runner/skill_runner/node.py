"""ROS 2 node: runs Skill Lab skills on pib.

Commands arrive as std_msgs/String JSON on /skill_runner/command ({"cmd": "run" | "stop", ...}), the
status goes back the same way on /skill_runner/status. Motor commands use pib-backend's existing path
only: datatypes/srv/ApplyJointTrajectory on /apply_joint_trajectory (radians), one request in flight,
each a short multi-point trajectory that replaces the running one. A dry run publishes the same
trajectories on /skill_runner/preview and sends nothing to the motors.
"""

from __future__ import annotations

import json
import os
import time
import traceback
from pathlib import Path

import rclpy
import yaml
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .core import RunnerConfig, SkillRun, joint_dict

try:
    from datatypes.srv import ApplyJointTrajectory
except ImportError:            # a dry-run-only image without pib's interfaces
    ApplyJointTrajectory = None


def _default_config() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("skill_runner"), "config", "runner.yaml")
    except Exception:
        return str(Path(__file__).resolve().parent.parent / "config" / "runner.yaml")


class SkillRunnerNode(Node):
    def __init__(self):
        super().__init__("skill_runner")
        self.declare_parameter("config", _default_config())
        with open(self.get_parameter("config").value, encoding="utf-8") as fh:
            self.conf = yaml.safe_load(fh)
        self.cfg = RunnerConfig.from_yaml_dict(self.conf)
        topics = self.conf.get("topics", {})
        self.status_pub = self.create_publisher(String, topics.get("status", "/skill_runner/status"), 10)
        self.preview_pub = self.create_publisher(JointTrajectory, topics.get("preview", "/skill_runner/preview"), 10)
        self.create_subscription(String, topics.get("command", "/skill_runner/command"), self.on_command, 10)
        self.create_subscription(Bool, topics.get("estop", "/skill_runner/estop"), self.on_estop, 10)
        self.create_subscription(JointState, topics.get("joint_states", "/joint_states"), self.on_joints, 10)
        self.client = (self.create_client(ApplyJointTrajectory, self.conf.get("service", "/apply_joint_trajectory"))
                       if ApplyJointTrajectory else None)
        self.joints: dict[str, float] = {}
        self.joints_t = 0.0
        self.run: SkillRun | None = None
        self.run_info: dict = {}
        self.pending = None
        self.sent = 0
        self.skipped = 0
        self.last_status = 0.0
        self.timer = self.create_timer(1.0 / self.cfg.hz, self.on_tick)
        self.get_logger().info("Now Running SKILL_RUNNER")

    # ---- inputs ----------------------------------------------------------------------------------------
    def on_joints(self, msg: JointState) -> None:
        self.joints.update(joint_dict(msg.name, msg.position))
        self.joints_t = time.monotonic()

    def on_estop(self, msg: Bool) -> None:
        if msg.data and self.run:
            self.finish("stopped", "e-stop")

    def on_command(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if cmd.get("cmd") == "stop":
            if self.run and cmd.get("run_id") in (None, self.run_info.get("run_id")):
                self.finish("stopped", "stopped by the Skill Lab")
            return
        if cmd.get("cmd") != "run":
            return
        if self.run:
            self.status(cmd.get("run_id"), "failed", "another skill is running", fraction=1.0)
            return
        try:
            root = Path(self.conf.get("skills_root", "/data/skill-lab/skills"))
            skill_dir = Path(cmd.get("skill_dir") or root / cmd["skill_id"])
            dry = bool(cmd.get("dry_run", True))
            if not dry and self.client is None:
                raise PermissionError("this image has no /apply_joint_trajectory interface: dry run only")
            self.run = SkillRun(skill_dir, cmd.get("policy", "policy.json"), self.cfg, cmd.get("target"), dry_run=dry,
                                place_xy=cmd.get("place_xy"), stop_at_ready=cmd.get("stop_at_ready"))
            seconds = min(float(cmd.get("seconds", 9.0)), self.cfg.max_seconds)
            self.run_info = {"run_id": cmd.get("run_id"), "t0": time.monotonic(), "seconds": seconds, "dry_run": dry,
                             "skill_id": cmd.get("skill_id"), "first": None}
            self.sent = self.skipped = 0
            self.status(self.run_info["run_id"], "running", "dry run: computing trajectories" if dry else "running on the motors",
                        fraction=0.0)
        except Exception as exc:
            self.run = None
            self.status(cmd.get("run_id"), "failed", f"{type(exc).__name__}: {exc}", fraction=1.0)

    # ---- the loop --------------------------------------------------------------------------------------
    def on_tick(self) -> None:
        if not self.run:
            return
        info = self.run_info
        el = time.monotonic() - info["t0"]
        try:
            fresh = (time.monotonic() - self.joints_t) < self.cfg.stale_joint_states_s
            if not info["dry_run"] and not fresh:
                self.finish("failed", f"/joint_states older than {self.cfg.stale_joint_states_s} s: stopped")
                return
            out = self.run.tick(self.joints if fresh else None)
            if self.run.due(el):
                traj = self.run.trajectory(out["chunk"], el)
                if info["first"] is None:
                    info["first"] = traj
                self.preview_pub.publish(self._msg(traj))
                if not info["dry_run"]:
                    if self.pending is not None and not self.pending.done():
                        self.skipped += 1
                    else:
                        req = ApplyJointTrajectory.Request()
                        req.joint_trajectory = self._msg(traj)
                        self.pending = self.client.call_async(req)
                        self.sent += 1
                else:
                    self.sent += 1
            if out.get("back"):
                self.finish("done", f"back at the ready pose: {self.sent} trajectories")
                return
            if el >= info["seconds"]:
                self.finish("done", f"{'dry run' if info['dry_run'] else 'run'} finished: {self.sent} trajectories"
                            + (f", {self.skipped} skipped (previous still in flight)" if self.skipped else ""))
                return
            if time.monotonic() - self.last_status > 0.2:
                self.status(info["run_id"], "running", f"tick {out['tick']}, {self.sent} trajectories", fraction=el / info["seconds"],
                            arm=out["arm"], hand=out["hand"])
        except Exception as exc:
            self.get_logger().error(traceback.format_exc())
            self.finish("failed", f"{type(exc).__name__}: {exc}")

    def finish(self, state: str, message: str) -> None:
        info = self.run_info
        self.status(info.get("run_id"), state, message, fraction=1.0, sent=self.sent, skipped=self.skipped,
                    warnings=sorted(self.run.warnings) if self.run else [], first_trajectory=info.get("first"),
                    dry_run=info.get("dry_run"))
        self.run = None

    def _msg(self, traj: dict) -> JointTrajectory:
        msg = JointTrajectory()
        msg.joint_names = traj["joint_names"]
        for p in traj["points"]:
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in p["positions"]]
            sec = int(p["time_from_start"])
            pt.time_from_start = Duration(sec=sec, nanosec=int(round((p["time_from_start"] - sec) * 1e9)))
            msg.points.append(pt)
        return msg

    def status(self, run_id, state: str, message: str, fraction: float = 0.0, **extra) -> None:
        self.last_status = time.monotonic()
        body = {"run_id": run_id, "state": state, "message": message, "fraction": round(min(1.0, fraction), 3), **extra}
        self.status_pub.publish(String(data=json.dumps(body, default=float)))
        if state in ("done", "failed", "stopped"):
            self.get_logger().info(f"skill run {run_id}: {state} - {message}")


def main(args=None):
    rclpy.init(args=args)
    node = SkillRunnerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

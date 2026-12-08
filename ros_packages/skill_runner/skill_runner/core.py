"""The runner's logic without ROS (so it can be unit-tested and reused in the twin).

One SkillRun plays one skill: every control tick it builds the network input from policy.json's
observation spec (newest frame first, stride as trained), runs policy.onnx, adds the joints as read to
the arm part of the chunk, blends the overlapping chunks (temporal ensembling, as in the twin) and
limits the change per tick. Every `send_every_s` it turns the next `points` commands of the latest
chunk into one trajectory: arm motors plus the six hand motors, in radians, twin angles mapped to
motor angles through the joint map.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class RunnerConfig:
    hz: float = 50.0
    send_every_s: float = 0.1
    points: int = 10
    stale_joint_states_s: float = 0.6
    max_step_rad: float = 0.05
    max_seconds: float = 30.0
    joint_map: dict = field(default_factory=dict)        # motor -> {sign, offset_rad}
    joint_map_verified: bool = False
    ready_pose_rad: list = field(default_factory=lambda: [0.737, 0.148, 0.838, -0.405, -1.472, -0.123])

    @classmethod
    def from_yaml_dict(cls, d: dict) -> "RunnerConfig":
        c, s, jm = d.get("control", {}), d.get("safety", {}), d.get("joint_map", {})
        return cls(hz=float(c.get("hz", 50)), send_every_s=float(c.get("send_every_s", 0.1)), points=int(c.get("points", 10)),
                   stale_joint_states_s=float(s.get("stale_joint_states_s", 0.6)), max_step_rad=float(s.get("max_step_rad", 0.05)),
                   max_seconds=float(s.get("max_seconds", 30)), joint_map=jm.get("motors", {}),
                   joint_map_verified=bool(jm.get("verified", False)),
                   ready_pose_rad=list(d.get("ready_pose_rad", cls().ready_pose_rad)))


class OnnxNet:
    def __init__(self, path: Path):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(str(path), sess_options=so, providers=["CPUExecutionProvider"])

    def __call__(self, x: np.ndarray) -> np.ndarray:
        return self.sess.run(["chunk"], {"obs_history": x[None].astype(np.float32)})[0][0]


class SkillRun:
    def __init__(self, skill_dir: Path, policy_file: str, cfg: RunnerConfig, target: dict | None = None,
                 dry_run: bool = True, place_xy=None, net=None, stop_at_ready: dict | None = None):
        self.dir = Path(skill_dir)
        # a part whose demonstrations end at the ready pose ends once the hand has closed and opened again and the
        # arm (as read) is back within `deg` of it, as in the twin (skill_lab.objects_cam.back_at_ready)
        self.stop_at_ready = stop_at_ready
        self.closed = False
        self.back = False
        self.spec = json.loads((self.dir / policy_file).read_text())
        if self.spec.get("format") != "onnx":
            raise ValueError("policy.json does not describe an ONNX policy")
        self.cfg, self.dry_run, self.target = cfg, dry_run, target or {}
        self.net = net or OnnxNet(self.dir / self.spec["file"])
        inp, out = self.spec["input"], self.spec["output"]
        self.H, self.S = int(inp["history_frames"]), int(inp["history_stride_ticks"])
        self.F, self.K, self.A = int(inp["frame_size"]), int(out["chunk"]), int(out["act_dim"])
        self.arm = list(self.spec.get("arm_joints") or [])
        hand = self.spec.get("hand") or {}
        self.hand_s = np.asarray(hand.get("s", [0.0, 1.0]), float)
        self.hand_motors = {m: np.asarray(v, float) for m, v in (hand.get("motors") or {}).items()}
        self.ensemble_k = float(self.spec.get("ensemble_k", 0.05))
        self.place_xy = np.asarray(place_xy if place_xy is not None else [0.0, 0.0], float)
        self.frames: list[np.ndarray] = []
        self.preds: list[tuple[int, np.ndarray]] = []
        self.t = 0
        self.cmd_arm: np.ndarray | None = None
        self.cmd_hand = 0.0
        self.last_send_t = -1e9
        self.warnings: set[str] = set()
        if not self.dry_run and not cfg.joint_map_verified:
            raise PermissionError("motion refused: the joint map is not verified on this robot (config/runner.yaml)")

    # ---- mapping twin <-> motors -----------------------------------------------------------------------
    def _to_motor(self, motor: str, twin_rad: float) -> float:
        m = self.cfg.joint_map.get(motor, {"sign": 1, "offset_rad": 0.0})
        return float(m.get("sign", 1)) * float(twin_rad) + float(m.get("offset_rad", 0.0))

    def _to_twin(self, motor: str, motor_rad: float) -> float:
        m = self.cfg.joint_map.get(motor, {"sign": 1, "offset_rad": 0.0})
        return (float(motor_rad) - float(m.get("offset_rad", 0.0))) * float(m.get("sign", 1))

    def hand_targets(self, s: float) -> dict[str, float]:
        s = float(np.clip(s, 0.0, 1.0))
        return {m: self._to_motor(m, float(np.interp(s, self.hand_s, v))) for m, v in self.hand_motors.items()}

    # ---- observation -------------------------------------------------------------------------------------
    def frame(self, joints: dict[str, float] | None, camera: dict | None = None) -> np.ndarray:
        """One observation frame in the order policy.json lists (cube_cam: q_read 6, hand 1, object_est 3,
        est_age 1, est_valid 1, place_xy 2)."""
        if joints and all(m in joints for m in self.arm):
            q = np.array([self._to_twin(m, joints[m]) for m in self.arm])
        else:
            q = np.asarray(self.cfg.ready_pose_rad if self.cmd_arm is None else self.cmd_arm, float)
            self.warnings.add("no joint states: the dry run starts from the twin's ready pose")
        parts = []
        for comp in self.spec["input"].get("frame", []):
            name, size = comp["name"], int(comp["size"])
            if name == "q_read":
                parts.append(q)
            elif name == "hand":
                parts.append([self.cmd_hand])
            elif name == "object_est":
                est = (camera or {}).get("xyz")
                if est is None:
                    self.warnings.add("no camera estimate of the object: the network sees 'not seen'")
                parts.append(np.zeros(3) if est is None else np.asarray(est, float))
            elif name == "est_age":
                parts.append([float((camera or {}).get("age_s", 9.9))])
            elif name == "est_valid":
                parts.append([1.0 if (camera or {}).get("xyz") is not None else 0.0])
            elif name == "place_xy":
                parts.append(self.place_xy)
            else:
                parts.append(np.zeros(size))
                self.warnings.add(f"input {name} is not wired in the runner yet")
        f = np.concatenate([np.asarray(p, float).ravel() for p in parts]).astype(np.float32)
        if f.size != self.F:
            raise ValueError(f"frame has {f.size} values, the network expects {self.F}")
        return f

    def history(self) -> np.ndarray:
        n = len(self.frames) - 1
        return np.concatenate([self.frames[max(0, n - k * self.S)] for k in range(self.H)])

    # ---- one control tick ----------------------------------------------------------------------------------
    def tick(self, joints: dict[str, float] | None, camera: dict | None = None) -> dict:
        f = self.frame(joints, camera)
        self.frames.append(f)
        q_read = f[:6].astype(float)
        chunk = np.asarray(self.net(self.history()), float).reshape(self.K, self.A)
        chunk[:, :6] += q_read
        self.preds.append((self.t, chunk))
        self.preds = [(t0, ch) for (t0, ch) in self.preds if self.t - t0 < self.K]
        acts = np.array([ch[self.t - t0] for t0, ch in self.preds])
        w = np.exp(-self.ensemble_k * np.array([self.t - t0 for t0, _ in self.preds]))
        a = np.average(acts, axis=0, weights=w)
        arm = a[:6]
        if self.cmd_arm is not None:
            arm = self.cmd_arm + np.clip(arm - self.cmd_arm, -self.cfg.max_step_rad, self.cfg.max_step_rad)
        self.cmd_arm, self.cmd_hand = arm, float(np.clip(a[6], 0.0, 1.0)) if self.A > 6 else 0.0
        self.t += 1
        if self.stop_at_ready:
            if self.cmd_hand > 0.5:
                self.closed = True
            q = np.asarray(self.stop_at_ready["q"], float)
            dev = float(np.degrees(np.abs(q_read - q).max()))
            self.back = self.closed and self.cmd_hand < 0.05 and dev < float(self.stop_at_ready.get("deg", 6.0))
        return {"tick": self.t, "arm": self.cmd_arm.tolist(), "hand": self.cmd_hand, "chunk": chunk, "back": self.back}

    def due(self, now_s: float) -> bool:
        return now_s - self.last_send_t >= self.cfg.send_every_s - 1e-9

    def trajectory(self, chunk: np.ndarray, now_s: float) -> dict:
        """The next `points` commands of the chunk as {joint_names, points: [{positions, time_from_start}]}."""
        self.last_send_t = now_s
        dt = 1.0 / self.cfg.hz
        names = list(self.arm) + list(self.hand_motors)
        pts = []
        prev = self.cmd_arm
        for k in range(min(self.cfg.points, self.K)):
            # point 0 is this tick's blended command, the rest follow the newest chunk
            arm = self.cmd_arm if k == 0 else chunk[k, :6]
            arm = prev + np.clip(arm - prev, -self.cfg.max_step_rad, self.cfg.max_step_rad)
            prev = arm
            s = self.cmd_hand if k == 0 else (float(chunk[k, 6]) if self.A > 6 else 0.0)
            hand = self.hand_targets(s)
            pos = [self._to_motor(m, v) for m, v in zip(self.arm, arm)] + [hand[m] for m in self.hand_motors]
            pts.append({"positions": [round(float(p), 5) for p in pos], "time_from_start": round((k + 1) * dt, 3)})
        return {"joint_names": names, "points": pts}


def joint_dict(names, positions) -> dict[str, float]:
    return {n: float(p) for n, p in zip(names, positions)}


def now() -> float:
    return time.monotonic()

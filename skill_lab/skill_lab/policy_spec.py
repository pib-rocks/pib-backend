"""policy.json: everything the twin and the ROS runner need to feed policy.onnx and use its output."""

from __future__ import annotations

from pathlib import Path

from . import catalogue
from .onnx_policy import OPSET, sha256


def hand_schedule(grip: str = "pinch", steps: int = 21) -> dict:
    """The twin's hand command s (0 open .. 1 closed) as per-motor angles (rad), so the runner can
    turn the network's hand output into the six hand motors' targets. Needs twinenv.prepare()."""
    from pibsim import robot as RB

    class _Probe:
        pass
    probe = _Probe()
    probe.grip = grip
    out = {"grip": grip, "s": [round(i / (steps - 1), 4) for i in range(steps)], "motors": {}}
    for i in range(steps):
        tg = RB.Pib._hand_targets(probe, i / (steps - 1))
        for motor, angle in tg.items():
            out["motors"].setdefault(motor, []).append(round(float(angle), 5))
    return out


def build(onnx_path: Path, observation_id: str, net_info: dict, check: dict, source: dict,
          call_seconds: float, ensemble_k: float = 0.05, grip: str | None = "pinch") -> dict:
    obs = catalogue.observations().get(observation_id, {})
    frame = obs.get("frame", [])
    frame_size = int(net_info["inputs"] // net_info["net"]["hist_n"])
    spec = {
        "format": "onnx",
        "file": Path(onnx_path).name,
        "sha256": sha256(Path(onnx_path)),
        "opset": OPSET,
        "observation": observation_id,
        "input": {
            "name": "obs_history", "size": int(net_info["inputs"]), "frame_size": frame_size,
            "history_frames": int(net_info["net"]["hist_n"]), "history_stride_ticks": int(net_info["net"]["hist_stride"]),
            "order": "newest frame first; frames older than the call start repeat the first frame",
            "frame": frame,
        },
        "output": {
            "name": "chunk", "chunk": int(net_info["net"]["K"]), "act_dim": int(net_info["net"]["act_dim"]),
            "dims": (obs.get("action") or {}).get("dims", []),
            "arm_relative_to": "q_read",
        },
        "control_hz": float(obs.get("control_hz", 50)),
        "ensemble_k": ensemble_k,
        "call_seconds": call_seconds,
        "arm_joints": obs.get("arm_joints", []),
        "hand_motors": obs.get("hand_motors", []),
        "check": {k: check[k] for k in ("max_abs_diff", "passed", "samples") if k in check},
        "params": check.get("params"),
        "source": source,
    }
    if grip:
        try:
            spec["hand"] = hand_schedule(grip)
        except Exception as exc:          # without pibsim (unit tests) the schedule is left out
            spec["hand"] = {"grip": grip, "error": str(exc)}
    return spec

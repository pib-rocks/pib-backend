"""Library: "Run in twin" - run a skill's trained policy.onnx on one layout and record the replay."""

from __future__ import annotations

import time
from pathlib import Path

from ..config import settings
from ..store import SkillStore, now_iso, read_json, write_json
from . import common


def run(job_dir: Path, spec: dict) -> dict:
    from .. import twinenv
    s = settings()
    store = SkillStore()
    skill_id = spec["skill_id"]
    doc = store.get(skill_id)
    twin_cfg = (doc.get("library") or {}).get("twin") or {}
    twinenv.prepare(spec.get("servo_mode") or twin_cfg.get("servo_mode") or s.get("twin.servo_mode", "0"))
    from .. import interpreter, replay, twin_adapters
    from ..onnx_policy import OnnxPolicy

    pjson = store.path_of(skill_id, "policy") or (store.folder(skill_id) / "policy.json")
    pspec = read_json(pjson)
    if not pspec:
        raise RuntimeError(f"{skill_id} has no trained policy (policy.json)")
    policy = OnnxPolicy.from_policy_json(pjson)
    seed = int(spec.get("seed") or (s.get("twin.run_seed0", 310000) + int(time.time()) % 1000))
    prog = common.Progress(job_dir, {"run": ("Running in the twin", 1.0)})
    prog.update("run", 0.05, f"building the scene (seed {seed})")
    if doc.get("origin") == "built-in":
        adapter = twin_adapters.ADAPTERS[twin_cfg["adapter"]]
        scene_id = doc["scene"]
        kwargs = {"call_seconds": float(twin_cfg.get("call_seconds", pspec.get("call_seconds", 9.0))),
                  "max_calls": int(twin_cfg.get("max_calls", 5)), "ensemble_k": float(pspec.get("ensemble_k", 0.05))}
    else:
        program = store.load_file(skill_id, "teacher")
        scene_id = program["scene"]
        from .. import catalogue, legacy_scenes
        generic = catalogue.is_generic(scene_id)
        adapter = twin_adapters.ADAPTERS["objects_cam_segments" if generic else
                                         "legacy" if legacy_scenes.for_scene(scene_id) else "cube_cam_single"]
        kwargs = {"program": program, "call_seconds": float(pspec.get("call_seconds", 9.0)),
                  "ensemble_k": float(pspec.get("ensemble_k", 0.05))}
        if generic:
            kwargs["segments"] = pspec.get("segments")
    tw = interpreter.build_twin(scene_id, seed, record=True)
    prog.update("run", 0.15, "the network is running")
    t0 = time.time()
    res = adapter(tw, policy, **kwargs)
    run_id = spec.get("run_id") or f"{skill_id}-twin-{time.strftime('%Y%m%d-%H%M%S')}"
    run_dir = s.runs_dir / run_id
    prog.update("run", 0.9, "recording the replay")
    rp = replay.build(tw.sim, fps=float(s.get("twin.replay_fps", 30)), to_centre=replay.centre_of(tw),
                      meta={"skill": skill_id, "kind": "twin_run", "seed": seed, "passed": res["passed"],
                            "reason": res.get("reason", ""), "servo_mode": twinenv.servo_mode(),
                            "target": replay.target_of(kwargs.get("program")), "labels": replay.labels_of(tw)})
    replay.save(rp, run_dir / "layout_1.json.gz")
    report = {"run_id": run_id, "skill_id": skill_id, "kind": "twin_run", "created_at": now_iso(), "seed": seed,
              "servo_mode": twinenv.servo_mode(), "wall_s": round(time.time() - t0, 1),
              "layouts": [{"seed": seed, "passed": res["passed"], "reason": res.get("reason", ""), "replay": "layout_1",
                           "detail": {k: v for k, v in res.items() if k not in ("passed", "reason")},
                           "layout": tw.layout, "info": tw.info, "sim_seconds": round(float(tw.sim.t), 2)}],
              "passed": int(res["passed"]), "total": 1}
    write_json(run_dir / "report.json", report)
    store.update(skill_id, note=f"twin run seed {seed}: {'passed' if res['passed'] else 'failed'}",
                 results={"last_twin_run": {"run_id": run_id, "passed": res["passed"], "seed": seed}})
    prog.update("run", 1.0, "passed" if res["passed"] else res.get("reason", "failed"))
    return {"ok": True, "run_id": run_id, "passed": res["passed"], "reason": res.get("reason", "")}


def main():
    args = common.parse("Run a trained skill in the twin")
    spec = common.job_request(Path(args.job))
    out = run(Path(args.job), spec)
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()

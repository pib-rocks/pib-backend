"""Studio plan step: a quick try in the twin right after the plan, for the plan card's small looping box.

A plan that checks out: the teacher program on one layout (the teacher test's first seed), recorded. A plan that
stops (not feasible) on a table Claude described, or whose program does not check out: that table with pib
standing still. The skill's status, notes, files other than "preview" and its teacher test are left as they are:
this is a look, not a test (the teacher test still runs its layouts before training).
"""

from __future__ import annotations

import time
from pathlib import Path

from ..config import settings
from ..store import SkillStore, now_iso, write_json
from . import common


def run(job_dir: Path, spec: dict) -> dict:
    from .. import twinenv
    s = settings()
    twinenv.prepare(spec.get("servo_mode") or s.get("twin.servo_mode", "0"))
    from .. import catalogue, interpreter, replay

    store = SkillStore()
    skill_id = spec["skill_id"]
    doc = store.get(skill_id)
    program = store.load_file(skill_id, "teacher")
    seed = int(spec.get("seed") or s.get("twin.test_seed0", 330000))
    fps = float(s.get("twin.preview_fps", 20))
    run_id = spec.get("run_id") or f"{skill_id}-preview-{time.strftime('%Y%m%d-%H%M%S')}"
    run_dir = s.runs_dir / run_id
    prog = common.Progress(job_dir, {"preview": ("Quick try in the twin", 1.0)})
    runnable = bool(program) and not spec.get("scene_only") and catalogue.check_program(program).ok
    t0 = time.time()
    if runnable:
        prog.update("preview", 0.1, f"the teacher on one layout (seed {seed})")
        res = interpreter.run_program(program, seed, record=True)
        tw = res.pop("_twin")
        scene_id = program["scene"]
    else:
        scene_id = spec.get("scene") or (program or {}).get("scene") or doc.get("scene")
        if not scene_id or scene_id not in catalogue.scenes():
            raise RuntimeError(f"no table to show (scene {scene_id!r})")
        prog.update("preview", 0.1, f"the table (seed {seed})")
        tw = interpreter.build_twin(scene_id, seed, record=True)
        tw.sim.hold(float(s.get("twin.preview_still_s", 1.5)), label="the table")
        res = {"passed": None, "reason": "", "steps": []}
    wall = round(time.time() - t0, 1)
    prog.update("preview", 0.8, "recording the replay")
    rp = replay.build(tw.sim, steps=res.get("steps"), fps=fps, to_centre=replay.centre_of(tw),
                      meta={"skill": skill_id, "kind": "preview", "seed": seed, "passed": res["passed"],
                            "reason": res["reason"], "scene_only": not runnable, "scene": scene_id,
                            "target": replay.target_of(program) if runnable else None,
                            "labels": replay.labels_of(tw)})
    replay.save(rp, run_dir / "layout_1.json.gz")
    report = {"run_id": run_id, "skill_id": skill_id, "kind": "preview", "created_at": now_iso(), "seed": seed,
              "scene": scene_id, "scene_only": not runnable, "passed": res["passed"], "reason": res["reason"],
              "wall_s": wall, "duration_s": rp["duration"],
              "layouts": [{"seed": seed, "passed": res["passed"], "reason": res["reason"], "replay": "layout_1",
                           "steps": res.get("steps") or []}],
              "total": 1}
    write_json(run_dir / "report.json", report)
    store.update(skill_id, files={"preview": run_id},
                 results={"preview": {"run_id": run_id, "passed": res["passed"], "scene_only": not runnable,
                                      "seed": seed}})
    prog.update("preview", 1.0, "the table" if not runnable else ("passed" if res["passed"] else res["reason"]))
    return {"ok": True, "run_id": run_id, "passed": res["passed"], "scene_only": not runnable}


def main():
    args = common.parse("A quick try of a planned skill in the twin")
    out = run(Path(args.job), common.job_request(Path(args.job)))
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()

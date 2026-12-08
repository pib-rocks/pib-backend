"""Studio step 3: run a skill's current teacher program on N test layouts in the twin, record a
replay of every layout and write the report the tab shows (and Claude reads for parameter fixes)."""

from __future__ import annotations

import gc
import os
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
    program = store.load_file(skill_id, "teacher")
    teacher_file = store.get(skill_id)["files"].get("teacher")
    n = int(spec.get("layouts") or s.get("twin.test_layouts", 5))
    seed0 = int(spec.get("seed0") or s.get("twin.test_seed0", 330000))
    fps = float(s.get("twin.replay_fps", 30))
    run_id = spec.get("run_id") or f"{skill_id}-test-{time.strftime('%Y%m%d-%H%M%S')}"
    run_dir = s.runs_dir / run_id
    prog = common.Progress(job_dir, {"test": (f"Teacher test, {n} layouts", 1.0)})
    store.update(skill_id, status="building_teacher", note=f"teacher test of {teacher_file} started")
    check = catalogue.check_program(program)
    if not check.ok:
        result = {"ok": False, "run_id": run_id, "check": check.as_dict(), "layouts": []}
        store.update(skill_id, status="needs_developer" if check.needs_developer else "teacher_failed",
                     note=check.as_dict()["summary"])
        return result
    layouts = []
    walls = []
    for k in range(n):
        seed = seed0 + k
        prog.update("test", k / n, f"layout {k + 1} of {n} (seed {seed})")
        t0 = time.time()
        res = interpreter.run_program(program, seed, record=True)
        walls.append(time.time() - t0)            # the run alone, not the replay: what one demonstration costs
        res["wall_s"] = round(walls[-1], 2)
        tw = res.pop("_twin")
        rp = replay.build(tw.sim, steps=res["steps"], fps=fps, to_centre=replay.centre_of(tw),
                          meta={"skill": skill_id, "kind": "teacher_test", "seed": seed, "layout": k + 1,
                                "passed": res["passed"], "reason": res["reason"], "teacher": teacher_file,
                                "target": replay.target_of(program), "labels": replay.labels_of(tw)})
        replay.save(rp, run_dir / f"layout_{k + 1}.json.gz")
        res["replay"] = f"layout_{k + 1}"
        layouts.append(res)
        common.log(f"layout {k + 1}/{n} seed {seed}: {'passed' if res['passed'] else 'FAILED: ' + res['reason']}")
        del tw, rp
        gc.collect()                              # the twin's C memory sits in reference cycles (see common.pool)
    passed = sum(r["passed"] for r in layouts)
    need = float(s.get("twin.test_pass_ratio", 0.8))
    ok = passed >= need * n
    # seconds per layout on one core, measured on this machine: the training estimate starts from it
    s_per_layout = round(sorted(walls)[len(walls) // 2], 2) if walls else None
    report = {"run_id": run_id, "skill_id": skill_id, "kind": "teacher_test", "teacher": teacher_file,
              "created_at": now_iso(), "layouts": layouts, "passed": passed, "total": n,
              "pass_ratio_needed": need, "ok": ok, "servo_mode": twinenv.servo_mode(),
              "s_per_layout": s_per_layout, "cores": os.cpu_count()}
    write_json(run_dir / "report.json", report)
    store.update(skill_id, status="teacher_ready" if ok else "teacher_failed",
                 note=f"teacher test {passed}/{n} ({teacher_file})",
                 files={"teacher_test": run_id},
                 results={"teacher_test": {"passed": passed, "total": n, "run_id": run_id, "teacher": teacher_file,
                                           "s_per_layout": s_per_layout, "cores": os.cpu_count()}})
    prog.update("test", 1.0, f"{passed} of {n} layouts passed")
    return {"ok": ok, "run_id": run_id, "passed": passed, "total": n}


def main():
    args = common.parse("Teacher test run in the twin")
    spec = common.job_request(Path(args.job))
    out = run(Path(args.job), spec)
    common.save_json(Path(args.job) / "result.json", out)


if __name__ == "__main__":
    main()

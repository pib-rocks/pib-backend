"""The interpreter: runs a checked teacher program (teacher.json) in the MuJoCo twin.

It never runs code from the program. It looks up each step's block in blocks.yaml, calls that
block's tested Python function with the step's (checked) parameters, stops at the first failing step
and finally applies the program's success test plus the scene's "other objects must stay" rule.
Call twinenv.prepare() in the process before using this module.
"""

from __future__ import annotations

import time
from typing import Callable

import numpy as np

from . import catalogue
from .scenes import Twin

SETTLE_S = 0.5


def build_twin(scene_id: str, seed: int, record: bool = True, vary: dict | None = None) -> Twin:
    """vary: objects of drawn sizes, masses and frictions (described scenes; scene_spec.build). The other scenes
    keep their own variation."""
    sc = catalogue.scene(scene_id)
    if not sc.get("builder"):
        raise RuntimeError(f"scene {scene_id!r} is not wired into the twin yet")
    from . import twinenv
    twinenv.prepare(twinenv.servo_mode() if twinenv.is_prepared() else None)   # no-op when the job already did it
    if sc.get("kind") == "generic":
        from . import scene_spec
        return scene_spec.build(scene_id, seed, record=record, vary=vary)
    return catalogue.resolve(sc["builder"])(seed, record=record)


def _tests_for(scene_id: str) -> dict:
    if catalogue.is_generic(scene_id):
        from .tests_generic import TESTS
        return TESTS
    if (catalogue.scenes().get(scene_id) or {}).get("legacy") and scene_id != "hand_over_cube":
        from .legacy_scenes import TESTS
        return TESTS
    if scene_id == "cube_table":
        from .blocks_cube import TESTS
        return TESTS
    if scene_id == "hand_over_cube":
        from .blocks_handover import TESTS
        return TESTS
    return {}


def order_for_layout(program: dict, tw: Twin) -> dict:
    """A "layout": "anywhere" scene (Mazen, 22 Nov: the placement of objects should not matter): the program with
    its per-object parts in the order that keeps pib's arm off the other objects on this layout
    (blocks_generic.plan_order). Each part must pick its own object, put it on a place and end at the ready pose;
    any other program, and every other scene, comes back as it is. Running it twice gives the same order."""
    if (tw.scene or {}).get("table") != "reach":
        return program
    from . import blocks_generic as BG
    from . import objects_cam as OC
    steps = program["steps"]
    segs = OC.program_segments(program)
    objs = [sg["object"] for sg in segs]
    if len(segs) < 2 or len(set(objs)) != len(objs) or not all(sg["place"] and sg["ends_at_ready"] for sg in segs):
        return program
    if any(st.get("block") == "look" for st in steps[segs[0]["start_step"] - 1:]):
        return program                                   # a part that looks again: keep the program's own order
    bounds = [sg["start_step"] - 1 for sg in segs] + [len(steps)]
    parts = [steps[bounds[k]:bounds[k + 1]] for k in range(len(segs))]
    order = BG.plan_order(tw, [(sg["object"], sg["place"]) for sg in segs])
    if order == list(range(len(segs))):
        return program
    return {**program, "steps": steps[:bounds[0]] + [st for k in order for st in parts[k]]}


def handled_objects(program: dict) -> set:
    """Objects the program works on: its target, every step's object and the success tests' objects.
    Every other object of the scene must stay where it is."""
    out = {program["target"]["object"]}
    out.update(st["object"] for st in program["steps"] if isinstance(st.get("object"), str))
    success = program.get("success") or {}
    out.update(p["object"] for p in [success] + list(success.get("also") or []) if isinstance(p.get("object"), str))
    return out


def success_verdict(tw: Twin, program: dict) -> dict:
    """The program's success test and every test in success.also, all of which must pass."""
    tests = _tests_for(program["scene"])
    success = program["success"]
    out: dict = {"passed": True}
    for k, part in enumerate([success] + list(success.get("also") or [])):
        fn = tests.get(part["test"])
        v = fn(tw, part) if fn else {"passed": False, "why": f"no test {part['test']} here"}
        prefix = "" if k == 0 else f"{part['test']}({part.get('object', '')}) "
        out.update({prefix + key: val for key, val in v.items() if key != "passed"})
        out["passed"] = bool(out["passed"] and v.get("passed"))
    return out


def run_program(program: dict, seed: int, record: bool = True, tw: Twin | None = None,
                on_step: Callable[[int, dict], None] | None = None,
                before_step: Callable[[int, dict, Twin], None] | None = None, start_step: int = 1) -> dict:
    """Run every step on one layout. `program` must have passed catalogue.check_program. start_step: the first
    step to run (a correction round: the teacher takes over in the middle of a program)."""
    check = catalogue.check_program(program)
    if not check.ok:
        raise ValueError(check.as_dict()["summary"])
    prog = check.program
    t0 = time.time()
    tw = tw or build_twin(prog["scene"], seed, record=record)
    if before_step is None and start_step == 1:     # callers with their own step hooks order the program themselves
        prog = order_for_layout(prog, tw)
    sc = catalogue.scene(prog["scene"])
    handled = handled_objects(prog)
    others = [o for o, spec in (sc.get("objects") or {}).items() if o not in handled and not spec.get("fixed")]
    start = {o: tw.object_pos(o).copy() for o in others}
    steps_out, failed = [], None
    for i, step in enumerate(prog["steps"], start=1):
        if i < start_step:
            continue
        block = catalogue.blocks()[step["block"]]
        fn = catalogue.resolve(catalogue.block_impl(block, prog["scene"]))
        if before_step:
            before_step(i, step, tw)
        t_start = float(tw.sim.t)
        try:
            res = fn(tw, step)
        except Exception as exc:                       # a block bug must not kill the whole test run
            res = {"ok": False, "reason": f"{type(exc).__name__}: {exc}", "info": {}}
        entry = {"step": i, "block": step["block"], "ok": bool(res.get("ok")), "reason": res.get("reason", ""),
                 "t0": round(t_start, 2), "t1": round(float(tw.sim.t), 2), "info": res.get("info", {})}
        steps_out.append(entry)
        if on_step:
            on_step(i, entry)
        if not entry["ok"]:
            failed = entry
            break
    if failed is None:
        tw.sim.hold(float(prog["success"].get("settle_s", SETTLE_S)), label="settle")
    verdict = success_verdict(tw, prog) if failed is None else {"passed": False}
    moved = {o: round(float(np.linalg.norm(tw.object_pos(o)[:2] - p[:2])) * 100, 2) for o, p in start.items()}
    limit = float(sc.get("others_must_stay_cm") or 1e9)
    others_ok = all(v < limit for v in moved.values())
    passed = bool(failed is None and verdict.get("passed") and others_ok)
    if failed is not None:
        reason = f"failed at step {failed['step']} ({failed['block']}): {failed['reason']}"
    elif not verdict.get("passed"):
        reason = "the success test failed: " + ", ".join(f"{k} {v}" for k, v in verdict.items() if k != "passed")
    elif not others_ok:
        worst = max(moved, key=moved.get)
        reason = f"{worst} was pushed {moved[worst]:.1f} cm (limit {limit:.1f} cm)"
    else:
        reason = ""
    return {"seed": seed, "passed": passed, "reason": reason, "steps": steps_out,
            "failed_step": failed["step"] if failed else None, "success": verdict,
            "others_moved_cm": moved, "layout": tw.layout, "info": tw.info,
            "sim_seconds": round(float(tw.sim.t), 2), "wall_seconds": round(time.time() - t0, 1),
            "_twin": tw}

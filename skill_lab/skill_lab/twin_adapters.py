"""How "Run in twin" runs a trained policy, per adapter named in library.yaml (built-in skills) or
implied by the scene's observation spec (Studio skills). Each returns {"passed", "reason", ...}."""

from __future__ import annotations

import numpy as np

from .scenes import Twin, place_xy_for_network


def sort_cam(tw: Twin, policy, call_seconds: float = 9.0, max_calls: int = 5, ensemble_k: float = 0.05, **_) -> dict:
    """The camera-sorting planner with the learned skill (tools/eval_sort_cam.py, method "student")."""
    from pibsim import sort as S
    from pibsim import sort_cam as SC

    def skill(sim, c, pad):
        SC.run_cam_policy(sim, tw.cam, policy, c, pad, duration=call_seconds, ensemble_k=ensemble_k)

    res = SC.sort_cubes_cam(tw.sim, tw.cam, skill, max_calls=max_calls)
    on_pad = {c: bool(S.on_pad(tw.sim, c)) for c in S.ORDER}
    passed = res["sorted"] == len(S.ORDER)
    reason = "" if passed else f"{res['sorted']} of {len(S.ORDER)} cubes on their pads after {res['calls']} calls"
    return {"passed": passed, "reason": reason, "sorted": res["sorted"], "calls": res["calls"],
            "believed_sorted": res["believed_sorted"], "on_pad": on_pad}


def cube_cam_single(tw: Twin, policy, program: dict, call_seconds: float = 9.0, ensemble_k: float = 0.05, **_) -> dict:
    """A Studio skill trained on the cube_cam observation: look, one call on the program's target,
    then the program's success test and the "others must stay" rule."""
    from pibsim import sort_cam as SC

    from . import catalogue
    from .blocks_cube import TESTS, look

    look(tw, {"frames": 5})
    target = program["target"]
    colour = target["object"].split("_", 1)[1]
    place_xy = place_xy_for_network(tw, target.get("place"))
    sc = catalogue.scene(program["scene"])
    others = [o for o in sc["objects"] if o != target["object"]]
    start = {o: tw.object_pos(o).copy() for o in others}
    tw.cam.watch = target["object"]
    SC.run_cam_policy(tw.sim, tw.cam, policy, colour, place_xy, duration=call_seconds, ensemble_k=ensemble_k)
    tw.cam.watch = None
    tw.sim.hold(float(program["success"].get("settle_s", 0.5)), label="settle")
    verdict = TESTS[program["success"]["test"]](tw, program["success"])
    moved = {o: round(float(np.linalg.norm(tw.object_pos(o)[:2] - p[:2])) * 100, 2) for o, p in start.items()}
    limit = float(sc.get("others_must_stay_cm") or 1e9)
    passed = bool(verdict.get("passed")) and all(v < limit for v in moved.values())
    reason = "" if passed else ("success test: " + ", ".join(f"{k} {v}" for k, v in verdict.items() if k != "passed")
                                if not verdict.get("passed") else "another object was pushed: " + str(moved))
    return {"passed": passed, "reason": reason, "success": verdict, "others_moved_cm": moved}


def hand_over_cam(tw: Twin, policy, call_seconds: float = 15.0, ensemble_k: float = 0.05, **_) -> dict:
    """The learned pass-the-cube (tools/eval_transfer_cam.py)."""
    from pibsim import transfer_cam as TC
    out = TC.run_policy(tw.sim, tw.bi, tw.cam, policy, duration=call_seconds, ensemble_k=ensemble_k)
    passed = bool(out.get("held_left"))
    return {"passed": passed, "reason": "" if passed else "the left hand does not hold the cube at the end",
            **{k: v for k, v in out.items() if isinstance(v, (bool, int, float))}}


def objects_cam_segments(tw: Twin, policy, program: dict, segments: list | None = None, ensemble_k: float = 0.05,
                         call_seconds: float | None = None, **_) -> dict:
    """A Studio skill trained in a described scene (objects_cam): look, then one call per segment of the
    program (its object and place, as long as its longest demonstration), then the program's success tests
    and the "others must stay" rule."""
    from . import blocks_generic as BG
    from . import catalogue, interpreter
    from . import objects_cam as OC
    segs = segments or [dict(sg, seconds=float(call_seconds or 9.0), grip="pinch") for sg in OC.program_segments(program)]
    program = interpreter.order_for_layout(program, tw)          # an "anywhere" layout: the parts in its own order
    order = [sg["object"] for sg in OC.program_segments(program)]
    by_obj = {sg.get("object"): sg for sg in segs}
    if len(by_obj) == len(segs) == len(order) and all(o in by_obj for o in order):
        segs = [by_obj[o] for o in order]
    tw.ctx["camera_centre"] = getattr(policy, "camera_centre", BG.CAMERA_CENTRE)   # the rule this network learned with
    sc = catalogue.scene(program["scene"])
    handled = interpreter.handled_objects(program)
    others = [o for o, spec in (sc.get("objects") or {}).items() if o not in handled and not spec.get("fixed")]
    start = {o: tw.object_pos(o).copy() for o in others}
    ends = [sg["ends_at_ready"] for sg in OC.program_segments(program)]     # networks exported before 22 Nov lack it
    for k, sg in enumerate(segs):
        if k == 0 or sg.get("look_before"):
            BG.look(tw, {"frames": 5})
        grip = OC.grip_for(tw, sg["object"], sg.get("grip"))
        if tw.sim.hand_state < 0.05 and grip:
            tw.sim.grip = grip                  # the hand schedule the demonstrations of this segment used
        place_xy = OC.segment_place_xy(tw, sg)
        tw.cam.watch = sg["object"]
        back = sg.get("ends_at_ready", ends[k] if k < len(ends) else False)
        OC.run_policy(tw, policy, sg["object"], place_xy, float(sg.get("seconds") or call_seconds or 9.0), ensemble_k,
                      label=f"learned policy: {sg['object']}" + (f" to {sg['place']}" if sg.get("place") else ""),
                      stop=OC.back_at_ready(tw) if back else None)
        tw.cam.watch = None
    tw.sim.hold(float(program["success"].get("settle_s", 0.5)), label="settle")
    verdict = interpreter.success_verdict(tw, program)
    moved = {o: round(float(np.linalg.norm(tw.object_pos(o)[:2] - p[:2])) * 100, 2) for o, p in start.items()}
    limit = float(sc.get("others_must_stay_cm") or 1e9)
    passed = bool(verdict.get("passed")) and all(v < limit for v in moved.values())
    reason = "" if passed else ("success test: " + ", ".join(f"{k} {v}" for k, v in verdict.items() if k != "passed")
                                if not verdict.get("passed") else "another object was pushed: " + str(moved))
    return {"passed": passed, "reason": reason, "success": verdict, "others_moved_cm": moved, "segments": len(segs)}


def legacy(tw: Twin, policy, program: dict, call_seconds: float = 9.0, ensemble_k: float = 0.05, **_) -> dict:
    """A Studio skill trained in one of the existing trainings' scenes (legacy_scenes): the network runs the way
    its laptop evaluation ran it, then the program's success test."""
    from . import interpreter, legacy_scenes
    out = legacy_scenes.for_scene(program["scene"]).run(tw, policy, float(call_seconds), float(ensemble_k))
    tw.sim.hold(float(program["success"].get("settle_s", 0.5)), label="settle")
    verdict = interpreter.success_verdict(tw, program)
    passed = bool(verdict.get("passed"))
    reason = "" if passed else "success test: " + ", ".join(f"{k} {v}" for k, v in verdict.items() if k != "passed")
    return {"passed": passed, "reason": reason, "success": verdict,
            **{k: v for k, v in (out or {}).items() if isinstance(v, (bool, int, float))}}


ADAPTERS = {"sort_cam": sort_cam, "cube_cam_single": cube_cam_single, "hand_over_cam": hand_over_cam,
            "objects_cam_segments": objects_cam_segments, "legacy": legacy}

"""The pass-the-cube teacher (pibsim/transfer.py teacher) as one block of the hand_over_cube scene.

It runs the whole tested hand-over unchanged; its only parameters are the hand-over point's height
shift and whether the privileged teacher may re-grasp once.
"""

from __future__ import annotations

import numpy as np

from .scenes import Twin


def hand_over(tw: Twin, step: dict) -> dict:
    from pibsim import transfer as T
    dz = float(step.get("handover_dz_cm") or 0.0) / 100
    old_point, old_retry = T.H_POINT.copy(), T.RETRY
    try:
        T.H_POINT = old_point + np.array([0.0, 0.0, dz])
        T.RETRY = bool(step.get("retry", True))
        res = T.teacher(tw.sim, tw.bi)
    finally:
        T.H_POINT, T.RETRY = old_point, old_retry
    out = T.outcome(tw.sim, res.get("lifted", True) if isinstance(res, dict) else True)
    tw.ctx["held"] = None
    info = {k: v for k, v in out.items() if isinstance(v, (bool, int, float, str))}
    if out.get("held_left"):
        return {"ok": True, "reason": "", "info": info}
    why = "the left hand does not hold the cube"
    if out.get("on_table"):
        why += " (it is on the table)"
    elif out.get("touch_right"):
        why += " (the right hand still touches it)"
    return {"ok": False, "reason": why, "info": info}


def hold(tw: Twin, step: dict) -> dict:
    tw.sim.hold(float(step.get("seconds") or 1.0), label="hold")
    return {"ok": True, "reason": "", "info": {}}


def test_held_left(tw: Twin, test: dict) -> dict:
    from pibsim import transfer as T
    out = T.outcome(tw.sim, True)
    return {"passed": bool(out["held_left"]), "cube_z_cm": out["cube_z_cm"]}


TESTS = {"held_left": test_held_left}

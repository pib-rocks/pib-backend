"""Success tests for scenes described in words (scenes.yaml `generic.success_tests` describes them to Claude).

Each takes the twin after the program ran (and settled) and the test's parameters, and returns
{"passed": bool, ...measurements}. They read the simulator's truth: they judge the teacher and the
trained network, they are never inputs to either.
"""

from __future__ import annotations

import math

import numpy as np

from . import scene_spec as SS
from .scenes import Twin

STILL = 0.03          # m/s: an object moving faster than this is not resting


def _R(tw: Twin, oid: str) -> np.ndarray:
    return tw.sim.d.xmat[tw.sim.m.body(oid).id].reshape(3, 3)


def _speed(tw: Twin, oid: str) -> float:
    import mujoco
    v = np.zeros(6)
    mujoco.mj_objectVelocity(tw.sim.m, tw.sim.d, mujoco.mjtObj.mjOBJ_BODY, tw.sim.m.body(oid).id, v, 0)
    return float(np.linalg.norm(v[3:]))


def _resting(tw: Twin, oid: str) -> bool:
    return tw.ctx.get("held") != oid and _speed(tw, oid) < STILL


def _mm(v: float) -> float:
    return round(float(v) * 1000, 1)


def test_on_place(tw: Twin, t: dict) -> dict:
    oid = t["object"]
    p = SS.place_spec(tw, t["place"])
    pos = tw.object_pos(oid)
    bottom = pos[2] - SS.half_now(tw, oid)
    if p["kind"] in ("pad", "coaster"):
        dx, dy = pos[0] - p["xy"][0], pos[1] - p["xy"][1]
        inside = (max(abs(dx), abs(dy)) < p["size"] / 2) if p["kind"] == "pad" else (math.hypot(dx, dy) < p["size"] / 2)
        on_table = bottom < SS.TABLE_Z + 0.01
        ok = bool(inside and on_table and _resting(tw, oid))
        return {"passed": ok, "off_mm": _mm(math.hypot(dx, dy)), "on_table": bool(on_table)}
    if p["kind"] == "in_object":
        return test_inside(tw, t)
    ref = p["object"]
    below = tw.object_pos(ref)
    top = below[2] + SS.half_now(tw, ref)
    rh = SS.object_spec(tw, ref)["half"]
    off = float(np.hypot(*(pos[:2] - below[:2])))
    dz = float(bottom - top)
    ok = off < max(0.012, min(rh[0], rh[1]) - 0.010) and abs(dz) < 0.008 and _resting(tw, oid)   # centre over the top face
    return {"passed": bool(ok), "off_mm": _mm(off), "height_err_mm": _mm(dz)}


def test_inside(tw: Twin, t: dict) -> dict:
    oid = t["object"]
    p = SS.place_spec(tw, t["place"])
    cont = p.get("object")
    if not cont:
        return {"passed": False, "why": f"{t['place']} is not inside an object"}
    o = SS.object_spec(tw, cont)
    c = tw.object_pos(cont)
    rim = c[2] + SS.half_now(tw, cont)
    pos = tw.object_pos(oid)
    off = float(np.hypot(*(pos[:2] - c[:2])))
    r_in = (o["radius"] or min(o["half"][:2])) - 0.004
    upright = _R(tw, cont)[2, 2] > 0.9
    ok = off < r_in and pos[2] < rim and upright
    return {"passed": bool(ok), "off_centre_mm": _mm(off), "below_rim_mm": _mm(rim - pos[2]), "container_upright": bool(upright)}


def test_lifted(tw: Twin, t: dict) -> dict:
    oid = t["object"]
    rise = float(tw.object_pos(oid)[2] - tw.ctx["start"][oid][2])
    need = float(t.get("height_cm") or 5) / 100
    return {"passed": rise >= need, "lifted_mm": _mm(rise)}


def _axis(tw: Twin, t: dict, want: str) -> dict:
    oid = t["object"]
    z = float(_R(tw, oid)[2, 2])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, z))))
    if want == "upright":
        ok = tilt < 15
    elif want == "upside_down":
        ok = tilt > 165
    else:
        ok = abs(tilt - 90) < 20
    rest = _resting(tw, oid)
    return {"passed": bool(ok and rest), "axis_from_up_deg": round(tilt, 1), "resting": bool(rest)}


def test_upright(tw: Twin, t: dict) -> dict:
    return _axis(tw, t, "upright")


def test_upside_down(tw: Twin, t: dict) -> dict:
    return _axis(tw, t, "upside_down")


def test_on_side(tw: Twin, t: dict) -> dict:
    return _axis(tw, t, "on_side")


def test_moved(tw: Twin, t: dict) -> dict:
    oid = t["object"]
    d = float(np.hypot(*(tw.object_pos(oid)[:2] - tw.ctx["start"][oid][:2])))
    need = float(t.get("distance_cm") or 5) / 100
    return {"passed": d >= need, "moved_mm": _mm(d)}


def test_near(tw: Twin, t: dict) -> dict:
    d = float(np.hypot(*(tw.object_pos(t["object"])[:2] - tw.object_pos(t["other"])[:2])))
    need = float(t.get("distance_cm") or 10) / 100
    return {"passed": d <= need, "distance_mm": _mm(d)}


TESTS = {"on_place": test_on_place, "inside": test_inside, "lifted": test_lifted, "upright": test_upright,
         "upside_down": test_upside_down, "on_side": test_on_side, "moved": test_moved, "near": test_near}

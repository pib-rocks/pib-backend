"""Building blocks for the cube_table scene, cut out of the cube-sorting teacher
(pibsim/sort.py pick_place_cube) without changing its motions: every pose is an IK solution next to
the previous one, played back in joint space; transit happens high above the grasp so the hanging
thumb clears the other cubes.

Each block takes the twin and its step (parameters already checked and defaulted by the interpreter)
and returns {"ok": bool, "reason": str, "info": {...}}. What later blocks need (the held cube, the
pick heading, keyframes) is kept in tw.ctx.
"""

from __future__ import annotations

import math

import numpy as np

from .scenes import Twin, place_point, yaw_deg

DROP_DIST = 0.06          # the cube is lost when its centre is further than this from the pinch site


def _mods():
    from pibsim import sort as S
    from pibsim.pour import ik_near, play_keyframes, tilt_axes
    from pibsim.skills import Q_READY_R
    return S, ik_near, play_keyframes, tilt_axes, Q_READY_R


def _colour(object_id: str) -> str:
    return object_id.split("_", 1)[1]


def _site(tw: Twin) -> np.ndarray:
    return tw.sim.d.site_xpos[tw.sim.m.site("grasp_right").id].copy()


def _t(step: dict, seconds: float) -> float:
    return seconds / float(step.get("speed") or 1.0)


def _fail(reason: str, **info) -> dict:
    return {"ok": False, "reason": reason, "info": info}


def _ok(**info) -> dict:
    return {"ok": True, "reason": "", "info": info}


# ---- perception ------------------------------------------------------------------------------------
def look(tw: Twin, step: dict) -> dict:
    from pibsim import sort_cam as SC
    est = SC.look_cubes(tw.sim, tw.cam, frames=int(step.get("frames") or 5))
    tw.ctx["look"] = {f"cube_{c}": (None if v is None else np.asarray(v, float)) for c, v in est.items()}
    seen = [k for k, v in tw.ctx["look"].items() if v is not None]
    return _ok(seen=seen)


# ---- moves -------------------------------------------------------------------------------------------
def reach(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, tilt_axes, _ = _mods()
    sim, obj = tw.sim, step["object"]
    hi = np.array([0.0, 0.0, float(step.get("height_cm") or 11) / 100])
    up = np.array([0.0, 0.0, S.LIFT])
    cen = S.cube_pos(sim, _colour(obj))
    if step.get("turn_deg") is None:
        yaw, reach_ok = S.top_yaw(sim, lambda y: [S.grasp_point(cen, y), S.grasp_point(cen, y) + hi])
    else:
        yaw, reach_ok = math.radians(float(step["turn_deg"])), True
    ax = tilt_axes(yaw, S.TOP)
    g = S.grasp_point(cen, yaw)
    q_g, e_g = ik_near(sim, g, ax, sim.q_arm, tries=8)
    q_up, e_up = ik_near(sim, g + up, ax, q_g, tries=1)
    q_hi, e_hi = ik_near(sim, g + hi, ax, q_up, tries=1)
    play_keyframes(sim, [sim.q_arm, q_hi], [_t(step, 1.2)], label="reach")
    sim.yaw = yaw
    tw.ctx.update(reached=obj, yaw=yaw, ax=ax, g=g, q_g=q_g, q_up=q_up, q_hi=q_hi, hi=hi)
    worst = float(max(e_g, e_up, e_hi))
    if worst > 0.02:
        return _fail(f"cannot reach {obj}: IK {worst * 1000:.0f} mm short", yaw_deg=yaw_deg(yaw))
    return _ok(yaw_deg=yaw_deg(yaw), ik_mm=round(worst * 1000, 1), heading_found=bool(reach_ok))


def grasp(tw: Twin, step: dict) -> dict:
    _, _, play_keyframes, _, _ = _mods()
    sim, obj = tw.sim, step["object"]
    if tw.ctx.get("reached") != obj:
        r = reach(tw, {"object": obj, "height_cm": 11, "turn_deg": None, "speed": step.get("speed")})
        if not r["ok"]:
            return r
    if step.get("grasp", "pinch") == "pinch":
        sim.grip = "pinch"
    play_keyframes(sim, [sim.q_arm, tw.ctx["q_up"], tw.ctx["q_g"]], [_t(step, 0.5), _t(step, 0.7)], label="approach")
    sim.hand_to(float(step.get("close") or 1.0), _t(step, 0.85), label="grasp")
    tw.ctx["held"] = obj
    gap = float(np.linalg.norm(tw.object_pos(obj) - _site(tw)))
    return _ok(object_to_pinch_mm=round(gap * 1000, 1))


def lift(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, _, _ = _mods()
    sim, obj = tw.sim, tw.ctx.get("held")
    if obj is None:
        return _fail("lift: the hand holds nothing")
    h = float(step.get("height_cm") or 11) / 100
    g, ax, q_up = tw.ctx["g"], tw.ctx["ax"], tw.ctx["q_up"]
    if abs(h - float(tw.ctx["hi"][2])) < 1e-6:
        q_l = tw.ctx["q_hi"]
    else:
        q_l, _ = ik_near(sim, g + np.array([0.0, 0.0, h]), ax, q_up, tries=1)
        tw.ctx.update(q_hi=q_l, hi=np.array([0.0, 0.0, h]))
    play_keyframes(sim, [sim.q_arm, q_up, q_l], [_t(step, 0.4), _t(step, 0.5)], label="lift")
    p = tw.object_pos(obj)
    off = p - _site(tw)
    tw.ctx["off"] = off
    rise = float(p[2] - (tw.table_z() + S.EDGE / 2))
    if rise < 0.02:
        return _fail(f"{obj} stayed on the table (lifted {rise * 1000:.0f} mm)", lifted_mm=round(rise * 1000, 1))
    slip = float(np.linalg.norm(off))
    limit = float(step.get("slip_mm") or 10) / 1000 + 0.04       # pinch site to cube centre is ~3-4 cm
    if slip > limit:
        return _fail(f"{obj} slipped in the pinch ({slip * 1000:.0f} mm from the pinch site)")
    return _ok(lifted_mm=round(rise * 1000, 1), in_hand_mm=round(slip * 1000, 1))


def _site_for(tw: Twin, dst: np.ndarray, y: float, ref_yaw: float) -> np.ndarray:
    """Grasp-site target that puts the held cube's centre on dst when the hand heads y
    (the cube's offset in the hand measured now, turned with the hand) - as in pick_place_cube."""
    S, *_ = _mods()
    off = tw.object_pos(tw.ctx["held"]) - _site(tw)
    cth, sth = math.cos(y - ref_yaw), math.sin(y - ref_yaw)
    od = np.array([cth * off[0] - sth * off[1], sth * off[0] + cth * off[1], off[2]])
    gp = dst - od
    gp[2] = max(gp[2], S.grasp_point(dst, y)[2] - 0.004)
    return gp


def carry(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, tilt_axes, Q_READY_R = _mods()
    sim, obj = tw.sim, tw.ctx.get("held")
    if obj is None:
        return _fail("carry: the hand holds nothing")
    hi = np.array([0.0, 0.0, float(step.get("height_cm") or 11) / 100])
    dst = place_point(tw, step["to"], 0.006)
    yaw = tw.ctx["yaw"]
    yaw_p, reach_ok = S.top_yaw(sim, lambda y: [_site_for(tw, dst, y, yaw), _site_for(tw, dst, y, yaw) + hi],
                                q_ref=tw.ctx["q_hi"])
    axp = tilt_axes(yaw_p, S.TOP)
    gp = _site_for(tw, dst, yaw_p, yaw)
    q_phi, err = ik_near(sim, gp + hi, axp, tw.ctx["q_hi"], tries=8)
    play_keyframes(sim, [sim.q_arm, q_phi], [_t(step, 1.2)], label="carry")
    sim.yaw = yaw_p
    tw.ctx.update(to=step["to"], dst=dst, yaw_p=yaw_p, axp=axp, q_phi=q_phi, hi_p=hi)
    if np.linalg.norm(tw.object_pos(obj) - _site(tw)) > DROP_DIST:
        sim.hand_to(0.0, _t(step, 0.4), label="release")
        play_keyframes(sim, [sim.q_arm, Q_READY_R], [_t(step, 1.0)], label="ready")
        sim.yaw = 0.0
        tw.ctx["held"] = None
        return _fail(f"{obj} dropped on the way to {step['to']}")
    if err > 0.02:
        return _fail(f"cannot reach above {step['to']}: IK {err * 1000:.0f} mm short")
    return _ok(yaw_deg=yaw_deg(yaw_p), heading_found=bool(reach_ok))


def place(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, tilt_axes, _ = _mods()
    sim, obj = tw.sim, tw.ctx.get("held")
    if obj is None:
        return _fail("place: the hand holds nothing")
    if tw.ctx.get("to") != step["to"]:
        r = carry(tw, {"to": step["to"], "height_cm": 11, "speed": step.get("speed")})
        if not r["ok"]:
            return r
    up = np.array([0.0, 0.0, S.LIFT])
    dst = place_point(tw, step["to"], float(step.get("clearance_mm", 6)) / 1000)
    yaw_p, axp = tw.ctx["yaw_p"], tw.ctx["axp"]
    gp = _site_for(tw, dst, yaw_p, yaw_p)           # measure again above the place
    q_pup, _ = ik_near(sim, gp + up, axp, tw.ctx["q_phi"], tries=1)
    q_pg, err = ik_near(sim, gp, axp, q_pup, tries=1)
    play_keyframes(sim, [sim.q_arm, q_pup, q_pg], [_t(step, 0.4), _t(step, 0.6)], label="place")
    pre = tw.object_pos(obj)
    tw.ctx.update(q_pup=q_pup, q_pg=q_pg, pre=pre, dst=dst)
    return _ok(above_place_mm=round(float(np.hypot(*(pre[:2] - dst[:2]))) * 1000, 1),
               height_gap_mm=round(float(pre[2] - dst[2]) * 1000, 1), ik_mm=round(float(err) * 1000, 1))


def release(tw: Twin, step: dict) -> dict:
    sim = tw.sim
    held = tw.ctx.get("held")
    sim.hand_to(0.0, _t(step, 0.5), label="release")
    tw.ctx["held"] = None
    info = {}
    if held and tw.ctx.get("pre") is not None:
        post = tw.object_pos(held)
        info["shift_on_release_mm"] = round(float(np.hypot(*(post[:2] - tw.ctx["pre"][:2]))) * 1000, 1)
    return _ok(**info)


def retreat(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, _, _ = _mods()
    sim = tw.sim
    h = float(step.get("height_cm") or 11) / 100
    if tw.ctx.get("q_pup") is not None and tw.ctx.get("q_phi") is not None and abs(h - float(tw.ctx["hi_p"][2])) < 1e-6:
        play_keyframes(sim, [sim.q_arm, tw.ctx["q_pup"], tw.ctx["q_phi"]], [_t(step, 0.3), _t(step, 0.4)], label="retreat")
    else:
        p, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
        q_up, err = ik_near(sim, p + np.array([0.0, 0.0, h]), (), sim.q_arm, tries=4)
        play_keyframes(sim, [sim.q_arm, q_up], [_t(step, 0.6)], label="retreat")
    tw.ctx.update(q_pup=None, q_pg=None)
    return _ok()


def hold(tw: Twin, step: dict) -> dict:
    tw.sim.hold(float(step.get("seconds") or 1.0), label="hold")
    return _ok()


def ready(tw: Twin, step: dict) -> dict:
    _, _, play_keyframes, _, Q_READY_R = _mods()
    sim = tw.sim
    play_keyframes(sim, [sim.q_arm, Q_READY_R], [_t(step, 1.0)], label="ready")
    sim.yaw = 0.0
    tw.ctx.update(reached=None, to=None)
    return _ok()


def pick(tw: Twin, step: dict) -> dict:
    """reach + grasp + lift, as the sorting teacher does it."""
    r = reach(tw, {"object": step["object"], "height_cm": step.get("lift_cm", 11), "turn_deg": step.get("turn_deg"),
                   "speed": step.get("speed")})
    if not r["ok"]:
        return r
    g = grasp(tw, {"object": step["object"], "grasp": step.get("grasp", "pinch"), "close": 1.0, "speed": step.get("speed")})
    if not g["ok"]:
        return g
    li = lift(tw, {"height_cm": step.get("lift_cm", 11), "slip_mm": 10, "speed": step.get("speed")})
    info = {**r["info"], **g["info"], **li["info"]}
    return {"ok": li["ok"], "reason": li["reason"], "info": info}


# ---- success tests -----------------------------------------------------------------------------------
def test_on_place(tw: Twin, test: dict) -> dict:
    from pibsim import sort as S
    obj, place_id = test["object"], test["place"]
    p = tw.object_pos(obj)
    if place_id.startswith("pad_"):
        ok = bool(S.on_pad(tw.sim, _colour(obj), pad=S.PADS[place_id[4:]]))
        px, py = S.PADS[place_id[4:]]
        return {"passed": ok, "off_mm": round(float(np.hypot(p[0] - px, p[1] - py)) * 1000, 1)}
    if place_id.startswith("on_cube_"):
        below = tw.object_pos(place_id[len("on_"):])
        off = float(np.hypot(*(p[:2] - below[:2])))
        dz = float(p[2] - below[2] - S.EDGE)
        ok = off < 0.010 and abs(dz) < 0.004
        return {"passed": bool(ok), "off_mm": round(off * 1000, 1), "height_err_mm": round(dz * 1000, 1)}
    return {"passed": False, "why": f"unknown place {place_id}"}


def test_lifted(tw: Twin, test: dict) -> dict:
    from pibsim import sort as S
    p = tw.object_pos(test["object"])
    rise = float(p[2] - (tw.table_z() + S.EDGE / 2))
    need = float(test.get("height_cm") or 5) / 100
    return {"passed": rise >= need, "lifted_mm": round(rise * 1000, 1)}


TESTS = {"on_place": test_on_place, "lifted": test_lifted}

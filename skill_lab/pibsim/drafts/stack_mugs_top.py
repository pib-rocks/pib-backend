"""Teacher: put one Isento stacking mug on top of an identical one with a top grip across the rim (pib advanced, right
arm, palm-down pinch). Demonstration only, no training.

Why a top grip: the side power grip of the drinks teachers (pibsim/drafts/stack_mugs.py) lost the 8.5 cm mug on the
lift in 7 of 10 development layouts at the measured servo flaws and 7 of 10 at the v2 ranges (13 Nov); the hand's
power grip was shaped on 6.4 cm jugs and a glass. Palm down, pib's pinch (the cube-sorting grip, pibsim.sort) opens to
about 9.5 cm between thumb and fingertips, so it spans the mug front to back with ~5 mm to spare per side; in a lift
and fast-carry test (ideal servos, 2 spots x 2 palm yaws x 3 handle angles) it held the mug in all 18 reachable
trials.

Grip: palm down (pibsim.pour.tilt_axes(yaw, pi/2), as sorting), the thumb on the near wall and the index and middle
fingertips on the far wall, fingertips FZ above the mug's bottom (just under the rim). The site is placed so the
midpoint of the thumb's and fingertips' inner faces, at the closure where they are GAP apart, lands on the mug's axis
(hand_geometry: forward kinematics of the hand on a scratch copy of the model). The handle must not sit under the
thumb or the fingertips (at least HANDLE_CLEAR from the squeeze axis).

Phases (privileged, like the other teachers): plan a pick yaw and a place yaw (IK on every keyframe) -> above the
mug, hand pre-shaped -> correct against the true hand -> down -> correct -> close the pinch -> lift to the carry height
(the moving mug's foot CLEAR above the lower rim) -> check the hold -> carry, turning to the place yaw -> turn the
mug's lean in the hand back (smoothly, as far as reachable) -> line the mug's true bottom up over the lower mug 1.5 cm
up, then 3 mm above the rim (corrections) -> the foot into the rim -> open -> straight up -> ready (joint space, as
sorting's to_ready). Success: seated (bottom 6.3 cm above the lower one's within 2 mm), tilt under 2 deg, lower mug
moved under 1 cm, 2 s after the hand leaves.
"""
import math

import mujoco
import numpy as np

from .. import pour as P
from .. import pour_cam as PC
from ..pour import tilt_axes
from ..robot import FINGERS_R, THUMB_R
from ..scene import TABLE_Z
from ..skills import Q_READY_R
from ..transfer import right_site_true
from . import mug_model as MM
from .mug_scene import shoulder_r
from .stack_mugs import REACH_MAX, IKFail, _set_correct, mug_pose  # noqa: F401  (shared with the side-grip draft)

UP = np.array([0.0, 0.0, 1.0])
TOP = math.pi / 2
FZ = 0.069              # fingertips' inner faces this high above the moving mug's bottom (6 mm under the rim)
GAP = 0.088             # close until thumb and fingertips are this far apart (mug 8.5 cm; the hand then squeezes on)
PRESHAPE = 0.20         # hand command on the way down (the thumb clear of the near wall, the fingers above the rim)
APPROACH_UP = 0.06      # come down onto the mug from this far above the grip
CLEAR = 0.018           # carry with the moving mug's foot this far above the lower mug's rim
ABOVE_RIM = 0.003       # line up with the foot 3 mm above the rim
PRE_SET = 0.015         # first line-up this much higher
SEAT_IN = 0.002         # then down until the bottom is this far above seated (the foot 1 cm inside the rim), then open
RETREAT_UP = 0.08       # open hand straight up this far
SLIP_TOL = 0.015
YAWS = np.radians(np.arange(-15.0, 75.1, 7.5))     # palm yaws tried (sorting's palm-down yaws are 0-69 deg)
HANDLE_CLEAR = math.radians(45.0)

_GEO = {}


def _hand_q(sim, d, s):
    """Set the right hand's joints in scratch data d to hand command s (pinch schedule), with the coupled joints."""
    m = sim.m
    for mot, v in sim._hand_targets(s).items():
        d.qpos[m.jnt_qposadr[m.actuator_trnid[sim.act[mot], 0]]] = v
    for e in range(m.neq):
        j1, j2 = m.eq_obj1id[e], m.eq_obj2id[e]
        d.qpos[m.jnt_qposadr[j1]] = m.eq_data[e, 1] * d.qpos[m.jnt_qposadr[j2]]


def _tip_points(sim, d, body):
    m = sim.m
    b = m.body(body).id
    out = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == b and m.geom_contype[g] == 2 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = m.geom_dataid[g]
            a = m.mesh_vertadr[mid]
            v = m.mesh_vert[a:a + m.mesh_vertnum[mid]]
            out.append(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)
    return np.vstack(out)


def hand_geometry(sim):
    """The palm-down pinch in the grasp site's own frame (it depends on the hand only): the closure s where thumb and
    fingertips are GAP apart, the midpoint of their inner faces, the fingertips' inner face, the squeeze axis u
    (thumb to fingers) and the thumb's lowest point, for that closure and for the pre-shape."""
    key = id(sim.m)
    if key in _GEO:
        return _GEO[key]
    m = sim.m
    old_grip = sim.grip
    sim.grip = "pinch"
    d = mujoco.MjData(m)
    d.qpos[:] = sim.d.qpos
    sid = m.site("grasp_right").id
    fingers = ["d55_finger_tip", "d55_finger_tip_1"]          # index and middle (pibsim.robot: they pinch)

    def frame(s):
        _hand_q(sim, d, s)
        mujoco.mj_kinematics(m, d)
        p0, R = d.site_xpos[sid].copy(), d.site_xmat[sid].reshape(3, 3).copy()
        loc = lambda P_: (P_ - p0) @ R
        T, F = loc(_tip_points(sim, d, "d58_thumb_tip")), loc(np.vstack([_tip_points(sim, d, f) for f in fingers]))
        return T, F

    up = site_R(0.0).T @ UP                                   # world up in the site frame (the same at every yaw)

    def faces(s):
        """inner faces of thumb and fingertips along the horizontal squeeze axis at closure s (as the lift test)"""
        T, F = frame(s)
        u = F.mean(0) - T.mean(0)
        u = u - (u @ up) * up
        u /= np.linalg.norm(u)
        t_in, f_in = T[np.argmax(T @ u)], F[np.argmin(F @ u)]
        return float((f_in - t_in) @ u), t_in, f_in, u, T, F
    rows = [(float(s), faces(s)[0]) for s in np.arange(0.20, 0.60, 0.01)]
    s_c = min(rows, key=lambda r: abs(r[1] - GAP))
    gap, t_in, f_in, u_loc, T, F = faces(s_c[0])
    Tp, Fp = frame(PRESHAPE)
    sim.grip = old_grip
    geo = dict(s_close=s_c[0], gap=gap, mid=0.5 * (t_in + f_in), finger=f_in, thumb=t_in, u=u_loc, T=T, F=F, Tpre=Tp,
               Fpre=Fp, up=up)
    _GEO[key] = geo
    return geo


def site_R(yaw):
    """Rotation of the grasp site for the palm-down hand at palm yaw `yaw` (the IK's axis targets, completed)."""
    (_, x_w, _), (_, my_w, _) = tilt_axes(yaw, TOP)
    x = np.asarray(x_w, float) / np.linalg.norm(x_w)
    y = -np.asarray(my_w, float)
    y = y - (y @ x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def top_axes(yaw, R_turn=None):
    ax = tilt_axes(yaw, TOP)
    if R_turn is None:
        return ax
    return [(i, R_turn @ np.asarray(v, float), w) for i, v, w in ax]


def grip_site(c, yaw, geo):
    """Grasp site that puts the pinch's midpoint on the axis of the mug standing at c (bottom centre), fingertips FZ
    above its bottom; and the squeeze axis u in the world."""
    R = site_R(yaw)
    mid, fin = R @ geo["mid"], R @ geo["finger"]
    return np.array([c[0] - mid[0], c[1] - mid[1], c[2] + FZ - fin[2]]), R @ geo["u"]


def handle_clear(u_w, handle_yaw):
    a = math.atan2(u_w[1], u_w[0])
    d = abs((handle_yaw - a + math.pi / 2) % math.pi - math.pi / 2)        # distance from the squeeze axis, either end
    return d >= HANDLE_CLEAR


def pick_sites(c, cb, yaw, geo):
    g, _ = grip_site(c, yaw, geo)
    carry_z = cb[2] + MM.H + CLEAR + (g[2] - c[2])
    return dict(above=g + APPROACH_UP * UP, grip=g, top=np.array([g[0], g[1], carry_z]))


def place_sites(cb, yaw, geo):
    g, _ = grip_site(cb, yaw, geo)                     # the hand as gripped, the mug's bottom moved over cb
    h = g[2] - cb[2]
    over = np.array([g[0], g[1], cb[2] + MM.H + CLEAR + h])
    hover = np.array([g[0], g[1], cb[2] + MM.SEAT_DZ + MM.FOOT_H + ABOVE_RIM + h])
    seat = np.array([g[0], g[1], cb[2] + MM.SEAT_DZ + SEAT_IN + h])
    return dict(over=over, hover_hi=hover + PRE_SET * UP, hover=hover, seat=seat, up=seat + RETREAT_UP * UP)


def reachable(sim, sites, yaw, tol=0.006):
    ax = top_axes(yaw)
    for k, p in sites.items():
        q, ok, ep, er = sim.ik.solve(np.asarray(p, float), ax, q0=sim.q_arm, restarts=8, iters=150,
                                     qbase=sim.d.qpos.copy())
        if ep > tol:
            return False, k
    return True, None


def plan(sim, c, h_yaw, cb, geo):
    sh = getattr(sim, "shoulder_r", None)
    sh = shoulder_r(sim) if sh is None else sh
    for p in (c, cb):
        if math.hypot(p[0] - sh[0], p[1] - sh[1]) > REACH_MAX:
            return None, None, f"mug {math.hypot(p[0] - sh[0], p[1] - sh[1]) * 100:.0f} cm from the shoulder"
    why = "the handle is under the thumb or the fingertips at every palm yaw"
    y_pick = None
    for y in sorted(YAWS, key=lambda v: abs(v - math.radians(30))):          # sorting's yaws centre near 30 deg
        if not handle_clear(grip_site(c, y, geo)[1], h_yaw):
            continue
        ok, bad = reachable(sim, pick_sites(c, cb, y, geo), y)
        if ok:
            y_pick = float(y)
            break
        why = f"no palm yaw clear of the handle reaches every pick keyframe (last miss: {bad})"
    if y_pick is None:
        return None, None, why
    for y in sorted(YAWS, key=lambda v: (abs(v - y_pick), abs(v))):
        if reachable(sim, place_sites(cb, y, geo), y)[0]:
            return y_pick, float(y), None
    return y_pick, None, "no palm yaw reaches every place keyframe"


def move_axes(sim, pos, yaw0, yaw1, duration, label=None, R0=None, axis=None, angle=0.0):
    """Straight-line move of the grasp site while the palm-down hand turns from yaw0 to yaw1 about the vertical and,
    optionally, from R0 by `angle` about `axis` (interpolated every tick; sim.move_to with axes= turns at once)."""
    if label:
        sim.events.append((sim.t, label))
    start, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    k_n = max(1, int(round(duration / sim.dt_ctrl)))
    for k in range(1, k_n + 1):
        u = k / k_n
        u = u * u * (3 - 2 * u)
        Rt = None if axis is None else P._rot(axis, u * angle)
        if R0 is not None:
            Rt = R0 if Rt is None else Rt @ R0
        ax = top_axes(yaw0 + u * (yaw1 - yaw0), Rt)
        q, ok, ep, er = sim.ik.solve(start + u * (np.asarray(pos) - start), ax, q0=sim.q_arm,
                                     qbase=sim.d.qpos.copy(), restarts=0, iters=120)
        sim._tick(q, sim.hand_state)


def teacher(sim, rng=None, move="mug", base="mug_base", corrections=4):
    info = {"grip": "top"}
    geo = hand_geometry(sim)
    sim.grip = "pinch"
    c, h_yaw, _ = mug_pose(sim, move)
    cb, _, _ = mug_pose(sim, base)
    cb0 = cb.copy()
    y_p, y_d, why = plan(sim, c, h_yaw, cb, geo)
    if y_d is None:
        return {"success": False, "reason": why, "phase": "plan", **info}
    S = pick_sites(c, cb, y_p, geo)
    u_w = grip_site(c, y_p, geo)[1]
    info.update(yaw_pick_deg=round(math.degrees(y_p), 1), yaw_place_deg=round(math.degrees(y_d), 1),
                handle_from_squeeze_deg=round(math.degrees(abs((h_yaw - math.atan2(u_w[1], u_w[0]) + math.pi / 2)
                                                               % math.pi - math.pi / 2)), 1),
                close_at=round(geo["s_close"], 2))
    site_now = right_site_true
    ax = top_axes(y_p)
    site = sim.m.site("grasp_right").id

    # 2 above the mug with the hand pre-shaped, correct (the right pour's corrections), down, correct, close
    sim.hand_to(PRESHAPE, 0.4)
    sim.move_to(S["above"], 1.2, axes=ax, label="reach")
    corr = PC._correct(sim, S["above"], site_now, corrections, cap=0.06, axes=ax) if corrections else np.zeros(3)
    sim.move_to(S["grip"] + corr, 0.8, axes=ax, label="down")
    if corrections:
        corr = PC._correct(sim, S["grip"], site_now, corrections, corr0=corr, axes=ax)
    sim.hold(0.1)
    p_before = mug_pose(sim, move)[0]
    sim.hand_to(1.0, 1.0, label="pinch")
    info["corr_pick_mm"] = round(float(np.linalg.norm(corr)) * 1000, 1)
    info["pushed_by_grip_mm"] = round(float(np.linalg.norm((mug_pose(sim, move)[0] - p_before)[:2])) * 1000, 1)

    # 3 lift to the carry height and check the hold
    off = mug_pose(sim, move)[0] - sim.d.site_xpos[site]
    sim.move_to(S["top"] + corr, 1.0, axes=ax, label="lift")
    sim.hold(0.3, label="check hold")
    p_up = mug_pose(sim, move)[0]
    slip = float(np.linalg.norm(p_up - sim.d.site_xpos[site] - off))
    info["slip_mm"] = round(slip * 1000, 1)
    info["lifted_mm"] = round(float(p_up[2] - c[2]) * 1000, 1)
    if p_up[2] - c[2] < 0.5 * (MM.H + CLEAR) or slip > SLIP_TOL:
        return {"success": False, "reason": "mug slipped in the grip" if p_up[2] - c[2] > 0.02 else "mug not lifted",
                "phase": "lift", **info}

    # 4 carry over the lower mug, turning to the place yaw (the mug's offset from the site turns with the hand)
    off = p_up - sim.d.site_xpos[site]
    dy = y_d - y_p
    off_d = np.array([math.cos(dy) * off[0] - math.sin(dy) * off[1], math.sin(dy) * off[0] + math.cos(dy) * off[1],
                      off[2]])
    over_bottom = np.array([cb[0], cb[1], cb[2] + MM.H + CLEAR])
    move_axes(sim, over_bottom - off_d, y_p, y_d, 1.4, label="carry")
    ax = top_axes(y_d)

    # 5 set-down: lean out (smoothly, at the carry height), line up 1.5 cm up and 3 mm above the rim, foot into the rim
    sim.hold(0.2)
    p_m, _, a_m = mug_pose(sim, move)
    off = p_m - sim.d.site_xpos[site]
    lean = math.acos(float(np.clip(a_m @ UP, -1.0, 1.0)))
    info["lean_deg"] = round(math.degrees(lean), 1)
    pax, R_fix = ax, None
    hover_bottom = np.array([cb[0], cb[1], cb[2] + MM.SEAT_DZ + MM.FOOT_H + ABOVE_RIM])
    seat_bottom = np.array([cb[0], cb[1], cb[2] + MM.SEAT_DZ + SEAT_IN])
    info["lean_fix_deg"] = 0.0
    if lean > math.radians(2.0):
        axr = np.cross(a_m, UP)
        axr /= np.linalg.norm(axr)
        for frac in (1.0, 0.8, 0.6, 0.4, 0.2):
            Rf = P._rot(axr, frac * lean)
            axes_f = top_axes(y_d, Rf)
            o2 = Rf @ off
            okf, q_try = True, np.array(sim.q_arm, float)
            for tgt in (over_bottom - o2, hover_bottom + PRE_SET * UP - o2, hover_bottom - o2, seat_bottom - o2,
                        seat_bottom - o2 + RETREAT_UP * UP):
                q_try, _, ep, _ = sim.ik.solve(tgt, axes_f, q0=q_try, qbase=sim.d.qpos.copy(), restarts=0, iters=200)
                if ep > 0.004:
                    okf = False
                    break
            if okf:
                move_axes(sim, over_bottom - o2, y_d, y_d, 0.6, label="straighten", axis=axr, angle=frac * lean)
                pax, R_fix = axes_f, Rf
                info["lean_fix_deg"] = round(math.degrees(frac * lean), 1)
                sim.hold(0.2)
                break
    p_m, _, a_m = mug_pose(sim, move)
    off_set = p_m - sim.d.site_xpos[site]
    info["lean_after_deg"] = round(math.degrees(math.acos(float(np.clip(a_m @ UP, -1.0, 1.0)))), 1)
    base_now = lambda: mug_pose(sim, base)[0]
    t_hi = hover_bottom + PRE_SET * UP
    sim.move_to(t_hi - off_set, 0.6, axes=pax, label="line up")

    def move_hi(cr):
        sim.move_to(t_hi - off_set + cr, 0.3, axes=pax)
    c_set = _set_correct(sim, move, t_hi, move_hi, corrections, base_now, z_tol=0.004) if corrections else np.zeros(3)
    sim.move_to(hover_bottom - off_set + c_set, 0.6, axes=pax, label="lower")

    def move_lo(cr):
        sim.move_to(hover_bottom - off_set + cr, 0.3, axes=pax)
    if corrections:
        c_set = _set_correct(sim, move, hover_bottom, move_lo, corrections, base_now, corr0=c_set)
    sim.hold(0.2, label="steady")
    p_m = mug_pose(sim, move)[0]
    info["lineup_err_mm"] = round(float(np.linalg.norm((p_m - base_now())[:2])) * 1000, 1)
    info["lineup_gap_mm"] = round(float(p_m[2] - base_now()[2] - MM.SEAT_DZ - MM.FOOT_H) * 1000, 1)
    info["corr_set_mm"] = round(float(np.linalg.norm(c_set)) * 1000, 1)
    sim.move_to(seat_bottom - off_set + c_set, 0.8, axes=pax, label="seat")
    sim.hold(0.3)
    p_m = mug_pose(sim, move)[0]
    info["release_err_mm"] = round(float(np.linalg.norm((p_m - base_now())[:2])) * 1000, 1)
    info["release_dz_mm"] = round(float(p_m[2] - base_now()[2] - MM.SEAT_DZ) * 1000, 1)

    # 6 open, straight up, back to the ready pose (joint space, as sorting's to_ready)
    sim.hand_to(0.0, 0.6, label="release")
    sim.hold(0.3)
    s_now = sim.d.site_xpos[site].copy()
    sim.move_to(s_now + RETREAT_UP * UP, 0.8, axes=pax, label="up")
    P.move_joint(sim, Q_READY_R, 1.6, label="ready")

    # 7 success after 2 s
    sim.hold(2.0, label="stack settles")
    p, _, z = mug_pose(sim, move)
    pb, _, zb = mug_pose(sim, base)
    dz, off_xy = float(p[2] - pb[2] - MM.SEAT_DZ), float(np.linalg.norm((p - pb)[:2]))
    tilt = math.degrees(math.acos(float(np.clip(z[2], -1, 1))))
    moved = float(np.linalg.norm((pb - cb0)[:2]))
    ok = abs(dz) < 0.002 and tilt < 2.0 and zb[2] > 0.99 and moved < 0.01
    return {"success": bool(ok), "seat_dz_mm": round(dz * 1000, 1), "centre_mm": round(off_xy * 1000, 1),
            "tilt_deg": round(tilt, 2), "base_moved_mm": round(moved * 1000, 1), "phase": "done", **info}

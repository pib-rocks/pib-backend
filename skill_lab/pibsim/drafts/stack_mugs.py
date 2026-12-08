"""Teacher: put one Isento stacking mug on top of an identical one (pib advanced, right arm, side power grip).

Request (13 Nov, photos of the mug): "placing it on top of the same exact cup"; demonstration only, no training yet.
Mug (pibsim/drafts/mug_model.py, estimated from the photos): 8.5 cm across, 7.5 cm tall, 330 g, a stacking foot
1.2 cm high and 7.1 cm across that drops inside the other mug's rim (7.5 cm inside); seated, the upper mug's bottom
is 6.3 cm above the lower one's and the stack is 13.8 cm tall.
Physics check of the goal state (check_mug_stack.py, mugs alone, no pib; re-run in the cloud 13 Nov with the same
result): released with the foot 3 mm above the rim and no push, the mug seats itself up to 5 mm off centre (8 of 8
directions; 7/8 at 6 mm, 0/8 at 8 mm) and up to 5 deg tilted. So the release has to be within ~4 mm of the lower mug's
axis: the set-down correction is not optional.

Wired against the laptop's code on 13 Nov (the 13 Nov draft from the documentation chat had two HOOKs):
  * side_axes: the drinks teachers' side power grip is pibsim.robot.grasp_axes(yaw_normal(heading)) (thumb up, palm
    toward the object), as in pibsim.pour_cam.teacher (right pour) and pibsim.drinks.teacher_C (glass).
  * shoulder: pibsim/drafts/mug_scene.shoulder_r, the anchor of the first right-arm joint, (-0.235, 0.106, 0.961) m.
Changes against the draft, each from a run on the twin (notes in PROJECT_NOTES.md):
  * Kinematics: the laptop has no pibsim/sdk_kin.py (pib-sdk's model); keyframes and moves use the twin's own IK
    (pibsim.pour.ik_near, sim.move_to), as the pour, swirl and sorting teachers do.
  * Grip height 7 cm above the mug's bottom, not 5: the twin's grasp site sits 4.3 cm in front of the palm and the open
    pinky reaches 6.8 cm below it (the cup's 7.5 cm grasp height is set by that), so at 5 cm the hand hits the table;
    seated, a 5 cm grip would also put the fingers on the lower mug's rim, while at 7 cm the closed hand ends 9 mm
    above it.
  * Where the site sits on the mug: 1 cm from the axis toward the fingertips and 5 mm past it (palm ~4 mm into the
    wall, as the draft wanted). With the site on the axis the closing fingers shoved the mug 2-3 cm toward the heel of
    the hand and it hung 8-11 deg tilted; at this spot it moved 0.2 mm, hung 2 deg tilted and drifted 4 mm on a fast
    carry (grip study, ideal servos: plateau df 0.5-1 cm, dn 0.25-1 cm).
  * Grip side: the draft aimed the palm along the shoulder-to-mug line, which on the twin turns the palm forward where
    the side grip cannot reach. The heading now comes from an IK check of the keyframes over -30..+60 deg (0 = palm
    toward pib's left, the right pour's grip), the reachable one closest to 0 wins; the shoulder is the reach check.
  * Pick and place headings separate (as the right pour picks and puts back at two yaws): no single heading reached
    both the pick at the right of the table and the place nearer the middle (10 development layouts); the hand turns
    the mug about its axis on the carry, which a stack does not mind.
  * Handle: allowed from 60 deg on the fingers' side to 90 deg on the thumb's side of the far side, or 140-160 deg on
    the thumb's side, where it rests against the palm as a stop (scan of 6 headings x 12 handle directions, ideal
    servos): nearer the palm the closing hand shoves the mug 3-6 cm.
  * Approach and corrections as the right pour (pibsim.pour_cam.teacher): above the stand-off, at it, 1.5 cm before and
    at the grip, against the true hand (privileged).
  * Set-down as the right pour's: the mug's lean in the hand is turned back first (as far as the arm reaches; smoothly
    and at the carry height: turned at once next to the rim, it knocked the mug out of the hand, layout 950007), then
    the moving mug's own true bottom is lined up over the lower mug, 1.5 cm up and again 3 mm above the rim.
  * Release with the foot inside the rim, not 3 mm above it: opening the hand sweeps the thumb across the mug and
    threw a mug lined up to 0.4 mm off the rim (layout 950005). Lowered into the rim first, the foot's rounded edge
    and the 2 mm play centre it and the opening hand cannot push it out.
"""
import math

import numpy as np

from .. import pour as P
from .. import pour_cam as PC
from .. import skills as K
from ..robot import grasp_axes, yaw_normal
from ..scene import TABLE_Z
from ..transfer import right_site_true
from . import mug_model as MM
from .mug_scene import shoulder_r

UP = np.array([0.0, 0.0, 1.0])
GRIP_Z = 0.070          # grip height above the moving mug's bottom (draft 0.050; see above)
GRIP_F = 0.010          # grasp site this far from the mug's axis toward the fingertips (grip study)
GRIP_N = 0.005          # and this far past the axis, away from the palm (draft: palm 4 mm into the wall)
CLEAR = 0.018           # carry with the moving mug's foot this far above the lower mug's rim (draft 3.5 cm: out of reach)
ABOVE_RIM = 0.003       # set-down: foot 3 mm above the rim when the hand opens
PRE_SET = 0.015         # first line-up this much higher
SEAT_IN = 0.002         # then down until the moving mug's bottom is this far above seated (the foot 1 cm inside the
                        # rim) before the hand opens: opened 3 mm above the rim, the thumb's sweep flung the mug off
                        # (layout 950005: lined up to 0.4 mm, then thrown 13 cm)
HI_UP = 0.05            # correction point above the stand-off (the right pour's 10 cm is out of reach here)
CENTRE_TOL = 0.003      # correct the hand until the mug's axis is within 3 mm of the lower mug's axis
Z_TOL = 0.002
SLIP_TOL = 0.015        # the mug may move at most this much in the hand while lifting (draft 6 mm; see notes)
STAND_OFF = K.APPROACH + (MM.R_OUT - P.JUG_R)   # pre-grasp stand-off of the site, as the glass in teacher_C
HEADINGS = np.radians(np.arange(-30.0, 60.1, 7.5))
HANDLE_WINDOWS = ((math.radians(-60.0), math.radians(90.0)),    # handle vs the far side (+ = thumb side, toward pib)
                  (math.radians(140.0), math.radians(160.0)))  # beside the palm on the thumb side: a stop (scan)
REACH_MAX = 0.53        # horizontal reach from the right shoulder (IK scan: 0.55 m was out of reach)
SET_CAP = 0.05          # largest set-down correction (m)


class IKFail(Exception):
    pass


def solve(sim, pos, axes, q_ref, tol=0.006):
    """Keyframe IK on the twin, closest to q_ref (pibsim.pour.ik_near)."""
    q, err = P.ik_near(sim, pos, axes, q_ref)
    if err > tol:
        raise IKFail(f"{err * 1000:.0f} mm short of the target")
    return q


def mug_pose(sim, name):
    """Privileged: the mug's true bottom centre, handle heading and axis (the teacher may look; the network may not)."""
    b = sim.m.body(name).id
    R = sim.d.xmat[b].reshape(3, 3)
    return sim.d.xpos[b].copy(), math.atan2(R[1, 0], R[0, 0]), R[:, 2].copy()


def side_axes(heading):
    """The drinks teachers' side power grip (palm toward the mug's axis, fingers wrapping, thumb up) for a palm heading
    `heading` about the vertical: pibsim.robot.grasp_axes, as pibsim.pour_cam.teacher and pibsim.drinks.teacher_C."""
    return grasp_axes(yaw_normal(heading))


def handle_ok(heading, handle_yaw):
    phi = handle_phi(heading, handle_yaw)
    return any(lo <= phi <= hi for lo, hi in HANDLE_WINDOWS)


def handle_phi(heading, handle_yaw):
    """Handle direction relative to the far side of the grip (the palm's normal), wrapped to [-pi, pi)."""
    return (handle_yaw - heading + math.pi) % (2 * math.pi) - math.pi


def grip_offset(heading):
    """Grasp site relative to the mug's axis point at the grip height, for a palm heading."""
    n = yaw_normal(heading)
    return GRIP_F * np.cross(UP, -n) + GRIP_N * n


def pick_sites(c, cb, heading):
    """Grasp-site targets of the pick for a palm heading."""
    n = yaw_normal(heading)
    g = c + GRIP_Z * UP + grip_offset(heading)
    carry_z = cb[2] + MM.H + CLEAR + GRIP_Z
    return dict(hi=g - STAND_OFF * n + HI_UP * UP, pre=g - STAND_OFF * n, grip=g, top=np.array([g[0], g[1], carry_z]))


def place_sites(cb, heading):
    """Grasp-site targets of the place for a palm heading (the mug assumed on the site's vertical, as gripped)."""
    n = yaw_normal(heading)
    carry_z = cb[2] + MM.H + CLEAR + GRIP_Z
    hover_z = cb[2] + MM.SEAT_DZ + MM.FOOT_H + ABOVE_RIM + GRIP_Z
    hover = np.array([cb[0], cb[1], hover_z]) + grip_offset(heading)
    seat = np.array([cb[0], cb[1], cb[2] + MM.SEAT_DZ + SEAT_IN + GRIP_Z]) + grip_offset(heading)
    return dict(over=np.array([cb[0], cb[1], carry_z]) + grip_offset(heading), hover_hi=hover + PRE_SET * UP,
                hover=hover, seat=seat, out=seat - 0.03 * n + 0.01 * UP)


def reachable(sim, sites, heading, tol=0.006):
    ax = side_axes(heading)
    for k, p in sites.items():
        q, ok, ep, er = sim.ik.solve(np.asarray(p, float), ax, q0=sim.q_arm, restarts=8, iters=150,
                                     qbase=sim.d.qpos.copy())
        if ep > tol:
            return False, k
    return True, None


def grip_heading(sim, c, handle_yaw, cb):
    """Palm heading for the side grip (from the hand toward the mug's axis): the handle inside HANDLE_WINDOW and every
    pick keyframe reachable; the one closest to the right pour's grip (0 = palm toward pib's left) wins.
    Returns (heading, why-not) with heading None when no grip side works."""
    sh = getattr(sim, "shoulder_r", None)
    sh = shoulder_r(sim) if sh is None else sh                       # the right shoulder on the twin
    for p in (c, cb):
        if math.hypot(p[0] - sh[0], p[1] - sh[1]) > REACH_MAX:
            return None, f"mug {math.hypot(p[0] - sh[0], p[1] - sh[1]) * 100:.0f} cm from the shoulder"
    why = "no grip side clear of the handle"
    for h in sorted(HEADINGS, key=abs):
        if not handle_ok(h, handle_yaw):
            continue
        ok, bad = reachable(sim, pick_sites(c, cb, h), h)
        if ok:
            return float(h), None
        why = f"no grip side clear of the handle reaches every pick keyframe (last miss: {bad})"
    return None, why


def place_heading(sim, cb, h_pick):
    """Palm heading over the lower mug: every place keyframe reachable, the one closest to the pick heading (least
    turn on the carry). None if there is none."""
    for h in sorted(HEADINGS, key=lambda x: (abs(x - h_pick), abs(x))):
        if reachable(sim, place_sites(cb, h), h)[0]:
            return float(h)
    return None


def _set_correct(sim, mug, target, go, n_corr, base_now, z_tol=Z_TOL, settle=0.25, tol=CENTRE_TOL, corr0=None,
                 cap=SET_CAP):
    """Move the hand until the moving mug's true bottom is at `target` (privileged; as the jug set-down corrections:
    the arm's offsets, its sag under the mug and where the mug sits in the hand are corrected at once)."""
    corr = np.zeros(3) if corr0 is None else np.array(corr0, float)
    for k in range(n_corr):
        sim.hold(settle)
        p = mug_pose(sim, mug)[0]
        tgt = np.asarray(target, float).copy()
        tgt[:2] = base_now()[:2]                                 # the lower mug's axis as it stands now
        e = tgt - p
        if np.linalg.norm(e[:2]) < tol and abs(e[2]) < z_tol:
            break
        new = corr + e
        if np.linalg.norm(new) > cap:
            new = new * cap / np.linalg.norm(new)
        if np.allclose(new, corr):
            break
        corr = new
        go(corr)
    return corr


def move_turn(sim, pos, axis, angle, n, duration, label=None):
    """Straight-line move of the grasp site while the side grip turns by `angle` about `axis` (both interpolated every
    tick, as pibsim.pour.move_tilt; sim.move_to with axes= would turn the hand at once)."""
    if label:
        sim.events.append((sim.t, label))
    start, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    k_n = max(1, int(round(duration / sim.dt_ctrl)))
    for k in range(1, k_n + 1):
        u = k / k_n
        u = u * u * (3 - 2 * u)
        Ru = P._rot(axis, u * angle)
        q, ok, ep, er = sim.ik.solve(start + u * (np.asarray(pos) - start), [(0, Ru @ UP, 1.0), (-2, Ru @ n, 1.0)],
                                     q0=sim.q_arm, qbase=sim.d.qpos.copy(), restarts=0, iters=120)
        sim._tick(q, sim.hand_state)


def teacher(sim, rng=None, move="mug", base="mug_base", corrections=4):
    info = {}
    # 1 find both mugs (privileged true poses) and pick the grip side away from the handle
    c, h_yaw, _ = mug_pose(sim, move)
    cb, _, up_b = mug_pose(sim, base)
    cb0 = cb.copy()
    head, why = grip_heading(sim, c, h_yaw, cb)
    if head is None:
        return {"success": False, "reason": why, "phase": "plan"}
    head_p = place_heading(sim, cb, head)
    if head_p is None:
        return {"success": False, "reason": "no heading reaches every place keyframe", "phase": "plan"}
    n = yaw_normal(head)
    S = pick_sites(c, cb, head)
    info.update(heading_deg=round(math.degrees(head), 1), place_heading_deg=round(math.degrees(head_p), 1),
                handle_phi_deg=round(math.degrees(handle_phi(head, h_yaw)), 1))
    site_now = right_site_true

    # 2 approach from the side (pibsim.pour_cam.teacher's pick corrections), close the power grip
    sim.move_to(S["hi"], 1.0, yaw=head, label="reach")
    corr = PC._correct(sim, S["hi"], site_now, corrections, cap=0.06) if corrections else np.zeros(3)
    sim.move_to(S["pre"] + corr, 0.6)
    if corrections:
        corr = PC._correct(sim, S["pre"], site_now, corrections, corr0=corr, cap=0.04)
    near = S["grip"] - PC.PICK_NEAR * n                        # 1.5 cm before the grip, as the right pour
    sim.move_to(near + corr, 0.5, label="approach")
    if corrections:
        corr = PC._correct(sim, near, site_now, corrections, corr0=corr)
    sim.move_to(S["grip"] + corr, 0.4)
    if corrections:
        corr = PC._correct(sim, S["grip"], site_now, corrections, corr0=corr)
    sim.hold(0.1)
    p_before = mug_pose(sim, move)[0]
    sim.hand_to(1.0, 0.9, label="grip")
    info["corr_pick_mm"] = round(float(np.linalg.norm(corr)) * 1000, 1)
    info["pushed_by_grip_mm"] = round(float(np.linalg.norm((mug_pose(sim, move)[0] - p_before)[:2])) * 1000, 1)

    # 3 lift straight up to the carry height and check the hold (the mug's offset in the hand, measured as the sorting
    #   teacher does)
    site = sim.m.site("grasp_right").id
    off = mug_pose(sim, move)[0] - sim.d.site_xpos[site]
    sim.move_to(S["top"] + corr, 1.0, label="lift")
    sim.hold(0.3, label="check hold")
    p_up = mug_pose(sim, move)[0]
    slip = float(np.linalg.norm(p_up - sim.d.site_xpos[site] - off))
    info["slip_mm"] = round(slip * 1000, 1)
    info["lifted_mm"] = round(float(p_up[2] - c[2]) * 1000, 1)
    if p_up[2] - c[2] < 0.5 * (MM.H + CLEAR) or slip > SLIP_TOL:
        return {"success": False, "reason": "mug slipped in the grip" if p_up[2] - c[2] > 0.02 else "mug not lifted",
                "phase": "lift", **info}

    # 4 carry over the lower mug, turning the palm to the place heading (the stack works at any handle angle); the
    #   mug's offset from the grasp site turns with the hand, as the jug's in pibsim.pour_cam.teacher
    off = p_up - sim.d.site_xpos[site]                         # where the mug's bottom hangs from the grasp site now
    cz, sz = math.cos(head_p - head), math.sin(head_p - head)
    off_d = np.array([cz * off[0] - sz * off[1], sz * off[0] + cz * off[1], off[2]])
    over_bottom = np.array([cb[0], cb[1], cb[2] + MM.H + CLEAR])
    sim.move_to(over_bottom - off_d, 1.4, yaw=head_p, label="carry")
    n = yaw_normal(head_p)
    ax = side_axes(head_p)

    # 5 set-down (the right pour's): at the carry height, turn the mug's lean in the hand back as far as the arm reaches
    #   there and over the lower mug (smoothly), then line the mug's own bottom up over the lower mug's axis, 1.5 cm up
    #   and again 3 mm above the rim (privileged)
    sim.hold(0.2)
    p_m, _, a_m = mug_pose(sim, move)
    off = p_m - sim.d.site_xpos[site]
    lean = math.acos(float(np.clip(a_m @ UP, -1.0, 1.0)))
    info["lean_deg"] = round(math.degrees(lean), 1)
    pax, n_out = ax, n
    hover_bottom = np.array([cb[0], cb[1], cb[2] + MM.SEAT_DZ + MM.FOOT_H + ABOVE_RIM])
    info["lean_fix_deg"] = 0.0
    if lean > math.radians(2.0):
        axr = np.cross(a_m, UP)
        axr /= np.linalg.norm(axr)
        for frac in (1.0, 0.8, 0.6, 0.4, 0.2):
            Rf = P._rot(axr, frac * lean)
            axes_f = [(0, Rf @ UP, 1.0), (-2, Rf @ n, 1.0)]       # side_axes(head_p) turned by Rf
            o2 = Rf @ off
            okf, q_try = True, np.array(sim.q_arm, float)
            for tgt in (over_bottom - o2, hover_bottom + PRE_SET * UP - o2, hover_bottom - o2,
                        hover_bottom - o2 - 0.03 * (Rf @ n) + 0.01 * UP):
                q_try, _, ep, _ = sim.ik.solve(tgt, axes_f, q0=q_try, qbase=sim.d.qpos.copy(), restarts=0, iters=200)
                if ep > 0.004:
                    okf = False
                    break
            if okf:
                move_turn(sim, over_bottom - o2, axr, frac * lean, n, 0.6, label="straighten")
                pax, n_out = axes_f, Rf @ n
                info["lean_fix_deg"] = round(math.degrees(frac * lean), 1)
                sim.hold(0.2)
                break
    p_m, _, a_m = mug_pose(sim, move)
    off_set = p_m - sim.d.site_xpos[site]                    # the mug's bottom from the grasp site, as it hangs now
    info["lean_after_deg"] = round(math.degrees(math.acos(float(np.clip(a_m @ UP, -1.0, 1.0)))), 1)
    sim.move_to(hover_bottom + PRE_SET * UP - off_set, 0.6, axes=pax, label="line up")
    base_now = lambda: mug_pose(sim, base)[0]
    t_hi = hover_bottom + PRE_SET * UP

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
    # the foot into the rim (its rounded edge and the 2 mm play centre it), then let go
    seat_bottom = np.array([cb[0], cb[1], cb[2] + MM.SEAT_DZ + SEAT_IN])
    sim.move_to(seat_bottom - off_set + c_set, 0.8, axes=pax, label="seat")
    sim.hold(0.3)
    p_m = mug_pose(sim, move)[0]
    info["release_err_mm"] = round(float(np.linalg.norm((p_m - base_now())[:2])) * 1000, 1)
    info["release_dz_mm"] = round(float(p_m[2] - base_now()[2] - MM.SEAT_DZ) * 1000, 1)

    # 6 open the hand, back the palm out sideways, then up and to the ready pose
    sim.hand_to(0.0, 0.5, label="release")
    sim.hold(0.3)
    s_now = sim.d.site_xpos[site].copy()
    sim.move_to(s_now - 0.03 * n_out + 0.01 * UP, 0.5, axes=pax, label="retreat")
    sim.move_to(K.READY_POS, 1.3, yaw=0.0, label="ready")       # away from the stack (the ready hand is right-back)

    # 7 success: seated (bottom 6.3 cm above the lower mug's, within 2 mm), upright, lower mug not moved, after 2 s
    sim.hold(2.0, label="stack settles")
    p, _, z = mug_pose(sim, move)
    pb, _, zb = mug_pose(sim, base)
    dz, off_xy = float(p[2] - pb[2] - MM.SEAT_DZ), float(np.linalg.norm((p - pb)[:2]))
    tilt = math.degrees(math.acos(float(np.clip(z[2], -1, 1))))
    moved = float(np.linalg.norm((pb - cb0)[:2]))
    ok = abs(dz) < 0.002 and tilt < 2.0 and zb[2] > 0.99 and moved < 0.01
    return {"success": bool(ok), "seat_dz_mm": round(dz * 1000, 1), "centre_mm": round(off_xy * 1000, 1),
            "tilt_deg": round(tilt, 2), "base_moved_mm": round(moved * 1000, 1), "phase": "done", **info}

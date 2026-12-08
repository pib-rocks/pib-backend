"""Pour a drink through the simulated OAK-D Lite, the liquid felt through the servos' load readings, with pib
advanced at its worst-case servo flaws.

What changes against the original pour skill (pibsim.pour): the drink weighs what a real one does (the 5 mm beads
are 4 g each, 36-60 beads = 150-240 g; the original 0.5 g beads made 18-30 g, too light to feel); the glass stands in
a 4 x 4 cm area the camera has to find; the network never gets the simulator's jug, glass or liquid levels, only
the head camera's estimates (jug, glass, hand markers) and the arm servos' load readings (pibsim.realism.servo_load),
which change as the jug empties; the scripted teacher corrects the hand before grasping and before putting the jug
back (worst-case offsets): privileged from the true grasp site and jug, the camera-only script from the hand markers
and the jug it sees. The privileged teacher tips back once the jug is empty (simulator); the camera-only script
pours for a fixed time.

Observation per tick (34): arm joints as read (6), hand command (1), jug estimate (3, its axis), age (1), valid (1),
glass estimate (3, snapshot), jug home (3, the jug's snapshot: where it goes back), the right hand's two markers
(3 + age + valid each), the six arm servos' load readings (6)."""
import math
import os

import numpy as np

from . import pour as P
from . import skills as K
from .oak import OakDLite
from .robot import UP, grasp_axes, yaw_normal
from .scene import TABLE_Z

OBS_POUR = 34
ACT_POUR = 7
HIST_N, HIST_STRIDE = 8, 5
BEAD_MASS = 0.004
GLASS_SPREAD = 0.02                      # glass within +-2 cm of the reachable pour spot
MARKERS = ["marker_r", "marker_rs"]
HEAD_TURN, HEAD_TILT = math.radians(25.0), math.radians(40.0)
PICK_NEAR = float(os.environ.get("POUR_PICK_NEAR", "0.015"))   # corrections 1.5 cm before and at the grasp (0: off)
# servo model v2: hold the hand over the pour spot through the tilt (_tilt_tracked); on in the v2 modes only, so the
# older modes' teachers and their demonstrations stay as they were (DRINKS_POUR_TRACK=1 / 0 forces it)
def _pour_track_default():
    from .realism import V2
    return "1" if V2 else "0"


POUR_TRACK = os.environ.get("DRINKS_POUR_TRACK", _pour_track_default()) == "1"
POUR_TRACK_CAP = float(os.environ.get("DRINKS_POUR_TRACK_CAP", "0.07"))   # m: errors up to 54 mm after the carry
# a second pick correction at the stand-off, at grasp height (DRINKS_STANDOFF=1; off: with the open hand 3 cm from the
# jug wall, the correcting move knocked the left jug over in development setup 330000)
STANDOFF = os.environ.get("DRINKS_STANDOFF", "0") == "1"
POUR_S = 26.0                            # policy time budget (the teacher with its corrections takes up to ~25 s)


def build_scene(name, jug_xy, n_beads, glass_xy, bead_friction, visual=False):
    P.BEAD_MASS = BEAD_MASS
    return P.build_pour_scene(name=name, jug_xy=jug_xy, n_beads=n_beads, glass_xy=glass_xy,
                              bead_friction=bead_friction, noslip=0, visual=visual)


def attach_camera(sim, rng, params=None):
    cam = OakDLite(sim, rng, params, targets=["jug", "glass"] + MARKERS, turn=HEAD_TURN, tilt=HEAD_TILT)
    # jug and glass are many geoms (walls, bottom): measure them as their outer cylinders
    cam.box_override = {"jug": (np.array([0, 0, P.JUG_H / 2]), np.array([P.JUG_R, P.JUG_R, P.JUG_H / 2])),
                        "glass": (np.array([0, 0, P.GLASS_H / 2]), np.array([P.GLASS_R, P.GLASS_R, P.GLASS_H / 2]))}
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    cam.watch = ["jug"] + MARKERS
    return cam


def axis_estimate(cam, est, r):
    """The camera measures a container's visible wall; its axis is one radius further along the horizontal ray."""
    pb, _ = cam.believed
    ray = np.asarray(est, float) - pb
    ray[2] = 0.0
    n = np.linalg.norm(ray)
    return np.asarray(est, float) + (r * ray / n if n > 1e-6 else 0.0)


def look(cam, frames=5):
    got = cam.look(["jug", "glass"], frames)
    jug = None if got["jug"] is None else axis_estimate(cam, got["jug"], P.JUG_R)
    glass = None if got["glass"] is None else axis_estimate(cam, got["glass"], P.GLASS_R)
    return jug, glass


def observe(sim, cam, glass_est, home_est):
    from .realism import q_read_noisy, servo_effort
    e, a, v = cam.estimate("jug")
    if v:
        e = axis_estimate(cam, e, P.JUG_R)
    g = np.zeros(3) if glass_est is None else np.asarray(glass_est, float)
    h = np.zeros(3) if home_est is None else np.asarray(home_est, float)
    parts = [q_read_noisy(sim), [sim.hand_state], e, [a, v], g, h]
    for mk in MARKERS:
        em, am, vm = cam.estimate(mk)
        parts += [em, [am, vm]]
    parts.append(servo_effort(sim))      # servo loads (older modes) or currents (servo model v2)
    return np.concatenate(parts).astype(np.float32)


def stack_history(seq, t, n=HIST_N, stride=HIST_STRIDE):
    return np.concatenate([seq[max(0, t - k * stride)] for k in range(n)])


# ---------------------------------------------------------------------------------------------------------- teacher
def _correct(sim, target, site_now, n=4, settle=0.2, tol=0.003, cap=0.03, corr0=None, axes=None):
    """As in cup_cam, with the correction capped at 3 cm: a larger error means the pose is at the edge of the
    reach (the correction would chase it out of reach), not a servo offset. corr0: the correction already in the
    command (the arm is at target + corr0); the cap applies to what this call adds to it."""
    c0 = np.zeros(3) if corr0 is None else np.array(corr0, float)
    corr = c0.copy()
    for _ in range(n):
        sim.hold(settle)
        now = site_now(sim)
        if now is None:
            break
        e = target - now
        if np.linalg.norm(e) < tol:
            break
        new = corr + e
        if np.linalg.norm(new - c0) > cap:
            new = c0 + (new - c0) * cap / np.linalg.norm(new - c0)
        if np.allclose(new, corr):
            break
        corr = new
        sim.move_to(target + corr, 0.25, axes=axes)
    return corr


def jac_pos(ik, q, qbase, h=1e-4):
    """Grasp-site position Jacobian (m/rad) of an arm model (pibsim.ik) at q, by finite differences of its FK."""
    p0, _ = ik.fk(q, qbase)
    J = np.zeros((3, len(q)))
    for j in range(len(q)):
        dq = np.array(q, float)
        dq[j] += h
        J[:, j] = (ik.fk(dq, qbase)[0] - p0) / h
    return J


def bias_step(J, e, lam=0.01):
    """Joint change that moves the grasp site by e (damped least squares on the position Jacobian)."""
    return J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(3), e)


def bias_fit(obs, mu=0.02):
    """Joint bias from all hand errors seen so far: each observation (J, e, b) is the position Jacobian at the
    commanded pose, the error (target - true site) and the bias that was in the command. If the error comes from
    constant joint offsets x (e = -J (b + x)), every observation gives J x = -(e + J b); stacked over poses with
    different wrist angles they pin x down in all six joints, and the bias that cancels it is -x (ridge mu keeps
    poorly seen directions near zero)."""
    A = np.vstack([J for J, e, b in obs])
    y = np.concatenate([-(e + J @ b) for J, e, b in obs])
    x = np.linalg.solve(A.T @ A + mu * mu * np.eye(A.shape[1]), A.T @ y)
    return -x


def _vee(R):
    return 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def jac6(ik, q, qbase, w_rot=0.1, h=1e-4):
    """Grasp-site position (m/rad) and orientation (x w_rot m per rad) Jacobian of an arm model at q."""
    p0, R0 = ik.fk(q, qbase)
    J = np.zeros((6, len(q)))
    for j in range(len(q)):
        dq = np.array(q, float)
        dq[j] += h
        p1, R1 = ik.fk(dq, qbase)
        J[:3, j] = (p1 - p0) / h
        J[3:, j] = w_rot * _vee(R1 @ R0.T) / h
    return J


def pose_error6(p_des, R_des, p_now, R_now, w_rot=0.1):
    """Where the hand should move: position error and orientation error (axis x angle, x w_rot), stacked."""
    return np.concatenate([np.asarray(p_des) - p_now, w_rot * _vee(R_des @ R_now.T)])


def _jac_pos(sim, q, h=1e-4):
    return jac_pos(sim.ik, q, sim.d.qpos.copy(), h)


def _tilt_tracked(sim, site, yaw, tilts, seg, site_now, n_corr, gain=0.8, lam=0.01, max_bias=math.radians(6.0),
                  check_deg=60.0, q_noms=None):
    """Servo model v2: the pour with the hand held over its pour spot. With 3 deg calibration offsets the hand ends
    3-5 cm from the pour pose after the carry, and the error turns with the wrist as the jug tips (development setups
    330000-330009 at the v2 worst corner: 29-85 mm after the carry, 10-62 mm at full tilt; the drink missed the glass
    whenever it was over ~35 mm). A Cartesian correction of the pour spot (as at the pick) asked the arm model for
    the same jug orientation at a shifted spot, out of reach (IK 37-50 mm off). The offsets are joint offsets, so the
    correction is a joint bias instead: the hand error seen at the pour spot, mapped to the joints with the damped
    pseudo-inverse of the arm's position Jacobian, added to every keyframe of the planned tilt. Corrected upright over
    the glass, then again with the jug tipped to check_deg (before anything flows: TILT_FLOW 80 deg), which pins the
    bias in more directions; from there the tilt and the pour run smoothly with that bias (correcting during the flow
    shook the stream out of the glass: 18 of 28 beads in setup 330000). q_noms: keyframes given (pibsim.right_pour,
    the jug tipped 45 deg at the first), each corrected toward its own grasp site. Returns the keyframes as played (the
    tilt back reverses them)."""
    dbg = getattr(sim, "dbg", None)
    if q_noms is None:
        q_up = np.array(sim.q_arm, float)        # the carry's end: the pour spot upright (arm model)
        q_noms, _ = P.tilt_keyframes(sim, site, yaw, tilts, q_up)
        sites = [site] * len(q_noms)
    else:
        q_noms = [np.array(q, float) for q in q_noms]
        sites = [sim.ik.fk(q, sim.d.qpos.copy())[0] for q in q_noms]
    bias = np.zeros(6)

    def correct(k, n):
        nonlocal bias
        for _ in range(n):
            sim.hold(0.2)
            q_cmd = np.clip(q_noms[k] + bias, sim.ik.lo, sim.ik.hi)
            now = site_now(sim)
            if now is None:
                return
            e = sites[k] - now
            if dbg is not None:
                dbg.append(dict(tilt=round(math.degrees(tilts[k]), 1), err_mm=[round(float(-v) * 1000, 1) for v in e],
                                bias_deg=[round(float(v), 2) for v in np.degrees(bias)]))
            if np.linalg.norm(e) < 0.003:
                return
            bias = np.clip(bias + gain * bias_step(_jac_pos(sim, q_cmd), e, lam), -max_bias, max_bias)
            P.move_joint(sim, np.clip(q_noms[k] + bias, sim.ik.lo, sim.ik.hi), 0.3)

    correct(0, n_corr)                           # upright over the glass (the v2 pose: tipped 45 deg)
    sim.events.append((sim.t, "pour"))
    kc = int(np.argmin([abs(math.degrees(t) - check_deg) for t in tilts]))
    first = [np.clip(q + bias, sim.ik.lo, sim.ik.hi) for q in q_noms[1:kc + 1]]
    P.play_keyframes(sim, [sim.q_arm] + first, list(seg[:kc]))
    correct(kc, 2)                               # tipped, nothing flowing yet
    qs = [np.array(sim.q_arm, float) if k == kc else np.clip(q + bias, sim.ik.lo, sim.ik.hi)
          for k, q in enumerate(q_noms)]
    P.play_keyframes(sim, [sim.q_arm] + qs[kc + 1:], list(seg[kc:]))
    return qs


def teacher(sim, jug_xy, glass_xy, home_xy, site_now, privileged=True, speed=1.0, tilt_deg=120.0, pour_s=1.6,
            corrections=4, fixed_hold_s=2.2, pose_keyframes=None):
    """pibsim.pour.pour with hand corrections (pick stand-off; above the jug's home before setting it down). jug_xy,
    glass_xy, home_xy: true (privileged) or camera estimates (script). pose_keyframes: glass_xy -> (tilts in deg,
    joint keyframes) of a pour pose with the hand turned about the jug's axis (pibsim.right_pour.keyframes); the
    carry then tips the jug to the first keyframe (45 deg) in joint space."""
    t = lambda x: x / speed
    jug = np.array([jug_xy[0], jug_xy[1], K.GRASP_Z])
    up = np.array([0.0, 0.0, 0.10])
    th_p, ok1 = K.pick_yaw(sim, [jug, jug + up])
    n_p = yaw_normal(th_p)
    sim.move_to(jug - K.APPROACH * n_p + up * 0.8, t(1.0), yaw=th_p, label="reach")
    if corrections and PICK_NEAR > 0:
        # worst-case servos (12 development runs of the earlier pick: 8 failed, most because the correction at a
        # 10 cm stand-off hit its 3 cm cap and the hand closed 3-4 cm beside and 1-2 cm above the grasp, so the jug
        # was never lifted): correct above the jug's rim, where a large correction cannot hit it, then 1.5 cm before
        # the grasp and at the grasp itself, as in cup_cam (small moves fall into the 0.9 deg deadband)
        hi = jug - K.APPROACH * n_p + np.array([0.0, 0.0, 0.10])
        sim.move_to(hi, t(0.4))
        corr = _correct(sim, hi, site_now, corrections, cap=0.06)
        sim.move_to(jug - K.APPROACH * n_p + corr, t(0.6))
        if STANDOFF:
            # v2: correct again at the stand-off, at grasp height, before the hand goes in: with 3 deg offsets the
            # correction made 10 cm higher no longer holds there (development setups 330000-330019 at the v2 worst
            # corner: the jug fell at the grasp, the lift or the carry in 3 of 20)
            corr = _correct(sim, jug - K.APPROACH * n_p, site_now, corrections, corr0=corr, cap=0.04)
        near = jug - PICK_NEAR * n_p
        sim.move_to(near + corr, t(0.5), label="approach")
        corr = _correct(sim, near, site_now, corrections, corr0=corr)
        sim.move_to(jug + corr, t(0.4))
        corr = _correct(sim, jug, site_now, corrections, corr0=corr)
        sim.hold(t(0.1))
    else:
        safe = jug - 0.10 * n_p + np.array([0.0, 0.0, 0.02])     # correct well clear of the jug (a 5 cm correction
        sim.move_to(safe, t(0.5))                                 # next to it can knock it over)
        corr = _correct(sim, safe, site_now, corrections) if corrections else np.zeros(3)
        sim.move_to(jug - K.APPROACH * n_p + corr, t(0.5))
        sim.move_to(jug + corr, t(0.8), label="approach")
    sim.hand_to(1.0, t(0.85), label="grasp")
    sim.move_to(jug + corr + up, t(0.8), label="lift")
    yaw, tilt = P.POUR_YAW, math.radians(tilt_deg)
    if pose_keyframes is not None:
        # v2 pose (pibsim.right_pour): the planned pose above holds three joints at their limits, so the joint bias
        # has no room; with the hand turned about the jug every joint keeps >= 6 deg from 45 deg of tilt on. The arm
        # cannot hold the jug upright there, so the carry tips it to 45 (nothing flows below ~80); corrected at 45
        # and 60, then quickly to 80 and slowly on
        q_lift = np.array(sim.q_arm, float)
        th_deg, q_noms = pose_keyframes(glass_xy)
        tilts = [math.radians(v) for v in th_deg]
        seg = [t(0.3), t(0.2), t(0.2)] + [t(2.2) / 4] * 4
        P.move_joint(sim, q_noms[0], t(1.6), label="carry")
        if corrections:
            qs = _tilt_tracked(sim, None, yaw, tilts, seg, site_now, corrections, q_noms=q_noms)
        else:
            qs = q_noms
            P.play_keyframes(sim, [sim.q_arm] + qs[1:], seg, label="pour")
    else:
        site = np.array(P.pour_site_for(glass_xy))
        sim.move_to(site, t(1.2), yaw=yaw, label="carry")
        fast = list(np.linspace(0.0, P.TILT_FLOW, 5))
        slow = list(np.linspace(P.TILT_FLOW, tilt, 5))[1:]
        seg = [t(0.9) / 4] * 4 + [t(2.2) / 4] * 4
        if corrections and POUR_TRACK:
            qs = _tilt_tracked(sim, site, yaw, fast + slow, seg, site_now, corrections)
        else:
            qs, _ = P.tilt_keyframes(sim, site, yaw, fast + slow, sim.q_arm)
            P.play_keyframes(sim, [sim.q_arm] + qs[1:], seg, label="pour")
    if privileged:
        held = P.hold_until_empty(sim, min_s=t(0.3), max_s=t(pour_s + 1.4), after_s=t(0.25))
    else:                                         # the script cannot see the liquid: it pours for a fixed time
        sim.hold(t(fixed_hold_s))
        held = fixed_hold_s
    back_qs = [sim.q_arm] + qs[::-1][1:]
    P.play_keyframes(sim, back_qs, P.seg_times(sim, back_qs, t(1.6)), label="tilt back")
    yaw_ref = yaw                                 # the hand's heading when the jug's offset in it is measured
    if pose_keyframes is not None:                # still tipped 45 deg: upright first (tipped, the jug's base sits
        P.move_joint(sim, q_lift, t(0.8), label="return")      # ~5 cm sideways of the grasp site)
        sim.hold(0.2)
        yaw_ref = th_p
    sim.yaw = yaw_ref
    home = np.asarray(home_xy, float)
    s_id, j_id = sim.m.site("grasp_right").id, sim.m.body("jug").id
    off = sim.d.xpos[j_id][:2] - sim.d.site_xpos[s_id][:2] if privileged else np.zeros(2)

    def target(th):
        c, s_ = math.cos(th - yaw_ref), math.sin(th - yaw_ref)
        off_d = np.array([c * off[0] - s_ * off[1], s_ * off[0] + c * off[1]])
        return np.array([home[0] - off_d[0], home[1] - off_d[1], K.GRASP_Z + 0.004])

    th_d, _ = K.pick_yaw(sim, [target(th_p), target(th_p) + up])
    th_d, _ = K.pick_yaw(sim, [target(th_d), target(th_d) + up])
    best = None
    for th in dict.fromkeys((th_d, th_p)):
        b = target(th)
        q_up, e_up = P.ik_near(sim, b + up, grasp_axes(yaw_normal(th)), sim.q_arm, tries=8)
        q_dn, e_dn = P.ik_near(sim, b, grasp_axes(yaw_normal(th)), q_up, tries=2)
        if best is None or max(e_up, e_dn) < best[0] - 1e-4:
            best = (max(e_up, e_dn), th, b, q_up, q_dn)
    _, th_d, back, q_up, q_dn = best
    P.move_joint(sim, q_up, t(1.2), label="return")
    sim.yaw = th_d
    pre = back + np.array([0.0, 0.0, 0.015])
    sim.move_to(pre, t(0.8))
    pax, n_out = None, yaw_normal(th_d)
    if pose_keyframes is not None and privileged:
        # the v2 pose holds the jug tipped longer and it turns in the grip (as the left pour's, 17-24 deg at the v2
        # worst corner); set down leaning, it fell (development setups at the v2 ranges: 3 of the first 12): turn the
        # hand back by as much of the lean as the arm reaches there, then put the jug's base on its spot
        sim.hold(0.2)
        a_j = sim.d.xmat[j_id].reshape(3, 3)[:, 2].copy()
        lean = math.acos(float(np.clip(a_j @ UP, -1.0, 1.0)))
        if lean > math.radians(2.0):
            ax = np.cross(a_j, UP)
            ax /= np.linalg.norm(ax)
            n_h = yaw_normal(th_d)
            o = sim.d.xpos[j_id] - sim.d.site_xpos[s_id]
            for frac in (1.0, 0.8, 0.6, 0.4, 0.2):
                Rf = P._rot(ax, frac * lean)
                axes_f = [(0, Rf @ UP, 1.0), (-2, Rf @ n_h, 1.0)]         # grasp_axes(n_h) turned by Rf
                o2 = Rf @ o
                rest = math.sin((1.0 - frac) * lean) * P.JUG_R
                back_f = np.array([home[0] - o2[0], home[1] - o2[1], TABLE_Z - o2[2] + 0.004 + rest])
                n_f = Rf @ n_h
                q_try, ok = np.array(sim.q_arm, float), True
                for tgt, tol in ((back_f + np.array([0.0, 0.0, 0.015]), 0.003), (back_f, 0.003),
                                 (back_f - K.APPROACH * n_f + np.array([0.0, 0.0, 0.01]), 0.008)):
                    q_try, _, ep, _ = sim.ik.solve(tgt, axes_f, q0=q_try, qbase=sim.d.qpos.copy(), restarts=0,
                                                   iters=200)
                    if ep > tol:
                        ok = False
                        break
                if ok:
                    pax, back, n_out = axes_f, back_f, n_f
                    pre = back + np.array([0.0, 0.0, 0.015])
                    sim.move_to(pre, t(0.6), axes=pax)
                    break
    if corrections:
        if privileged:
            # v2: the 3 cm cap left the jug 1-3 cm off its spot or set it down on its edge (development setups
            # 330000-330019 at the v2 worst corner: the cap was hit in 19 of 20, 5 jugs fell)
            corr2 = _correct(sim, pre, site_now, corrections, cap=POUR_TRACK_CAP if POUR_TRACK else 0.03, axes=pax)
        else:                                     # line up the jug the camera sees with its home spot
            corr2 = np.zeros(3)
            for _ in range(corrections):
                sim.hold(0.3)
                e_j, age, valid = sim.cam.estimate("jug")
                if not valid or age > 0.3:
                    break
                e = np.zeros(3)
                e[:2] = home[:2] - axis_estimate(sim.cam, e_j, P.JUG_R)[:2]
                if np.linalg.norm(e) < 0.003:
                    break
                corr2 = corr2 + e
                sim.move_to(pre + corr2, 0.25)
    else:
        corr2 = np.zeros(3)
    sim.move_to(back + corr2, t(0.5), label="place", axes=pax)
    sim.hand_to(0.0, t(0.5), label="release")
    sim.hold(t(0.3))                                          # let the fingers open fully before moving away
    sim.move_to(back + corr2 - K.APPROACH * n_out + np.array([0.0, 0.0, 0.01]), t(0.6), label="retreat", axes=pax)
    sim.move_to(K.READY_POS, t(1.3), yaw=0.0, label="ready")
    return dict(held_s=round(float(held), 2), corr_pick_mm=round(float(np.linalg.norm(corr)) * 1000, 1),
                corr_place_mm=round(float(np.linalg.norm(corr2)) * 1000, 1))


def outcome(sim, home_xy, n_beads):
    st = P.bead_stats(sim)
    jb = sim.m.body("jug").id
    back = float(np.linalg.norm(sim.d.xpos[jb][:2] - np.asarray(home_xy)[:2]))
    up = float(sim.d.xmat[jb].reshape(3, 3)[2, 2])
    ok = st["glass"] >= 0.8 * n_beads and back < 0.03 and up > 0.97
    return dict(success=bool(ok), beads_glass=st["glass"], beads_jug=st["jug"], beads_spill=st["spill"],
                jug_back_mm=round(back * 1000, 1), upright=round(up, 3))


# ---------------------------------------------------------------------------------------------------------- student
def run_policy(sim, cam, policy, glass_est, home_est, duration=POUR_S, ensemble_k=0.05):
    K_ = policy.K
    n = int(round(duration / sim.dt_ctrl))
    cmd = policy.x_mu.size == policy.hist_n * (OBS_POUR + 6)    # trained with ACT_REL=cmd (train_skill.py)
    seq, preds = [], []
    for t in range(n):
        o = observe(sim, cam, glass_est, home_est)
        seq.append(np.concatenate([o, sim.q_arm]).astype(np.float32) if cmd else o)
        x = stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, 0:6] += (np.asarray(sim.q_arm, np.float32) if cmd else seq[-1][0:6])
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K_]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[0:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0, 1)))

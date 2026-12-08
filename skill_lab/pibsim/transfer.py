"""Skill 5: pass a cube from the right hand to the left (ACT's "Transfer Cube", Zhao et al. 2023, on pib).

The right hand picks the 4.5 cm cube from the table with the palm-down pinch used for sorting, turns its palm toward
the body's centre and brings the cube in front of the chest. The left hand comes in from the other side and pinches
the other pair of faces; the right hand lets go and backs off; the left hand carries the cube to its side and holds it.

Why this hand-over pose: pib's wrist has one axis (+-30 deg) and the forearm turns +-90 deg, so near the body's centre
the only pinch orientations both hands reach are palms vertical, facing each other diagonally (fingers pointing
forward-inward at 45 deg). The two pinch axes are then perpendicular: rotated 45 deg, the cube's four side faces split
between the two hands, and the fingertips meet only at the front edge (tools/transfer study: reachable map of both
hands, hull distances, physics test of the hand-over; the left pinch tolerates +-2 cm of misplacement in x, y and z).
"""
import math
import os

import mujoco
import numpy as np

from . import sort as S
from .bimanual import Bimanual, set_collision_bits
from .robot import PINCH_CENTER
from .scene import MODEL_DIR, TABLE_Z, build_scene

EDGE, CUBE_MASS = S.EDGE, S.CUBE_MASS
CUBE_REGION = S.CUBE_REGION
H_POINT = np.array([-0.16, -0.27, 0.92])           # where the cube is handed over (cube centre)
YAW_HO = math.pi / 4                               # right hand palm-down, fingers forward-left (45 deg)
LEFT_BELOW = float(os.environ.get("TR_BELOW", "0.015"))   # left pinch centre this far below the cube centre
APPROACH = 0.07                                    # the left hand comes in palm first over this distance
LEFT_FF = os.environ.get("TR_LEFT_FF", "1") == "1"    # gravity feed-forward on the left arm (CAD masses, nominal kp)
CORRECTIONS = int(os.environ.get("TR_CORR", "4"))     # correction steps of the left hand before it closes
RIGHT_FF = os.environ.get("TR_RIGHT_FF", "1") == "1"  # same feed-forward on the right arm's hand-over pose
RIGHT_FF_PICK = os.environ.get("TR_RIGHT_FF_PICK", "1") == "1"   # and on its pick
RETRY = os.environ.get("TR_RETRY", "1") == "1"        # privileged teacher re-grasps once if the left hand missed
PRE_Z = float(os.environ.get("TR_PRE_Z", "0.012"))     # the right hand's corrections happen this far above the grasp
PICK_CORR = int(os.environ.get("TR_PICK_CORR", "4"))   # correction steps of the right hand above the cube (worst-case
                                                       # servos: offsets of 0.9 deg put the hand 1-2 cm off)
GRIP_UP = float(os.environ.get("TR_GRIP_UP", "0.008"))   # the right hand pinches the cube's upper half and the left
                                                   # its lower half: the two thumbs and the fingertips then pass
                                                   # each other at the cube's edges instead of colliding
PRESHAPE = float(os.environ.get("TR_PRESHAPE", "0.0"))   # left hand half-closed into a "C" before it comes in
APPROACH_DIR = os.environ.get("TR_APPROACH", "palm")     # "palm" (along the palm normal) or "below"
F_R, P_R = np.array([1.0, -1.0, 0.0]) / math.sqrt(2), np.array([0.0, 0.0, -1.0])     # palm down
F_L, P_L = np.array([-1.0, -1.0, 0.0]) / math.sqrt(2), np.array([-1.0, 1.0, 0.0]) / math.sqrt(2)
SITE_R, SITE_L = np.array([-0.03, -0.05, 0.072]), np.array([-0.02, -0.05, 0.072])
PINCH_R, PINCH_L = PINCH_CENTER, np.array([-0.070, -0.060, 0.095])     # left: measured with a held cube
LEFT_START = np.array([0.06, -0.20, 0.93])         # left hand waits here (pinch centre), open
LEFT_HOLD = np.array([0.04, -0.24, 0.96])          # and shows the cube here at the end
HEAD_TURN, HEAD_TILT = math.radians(27.5), math.radians(35.0)   # pick area 0.39-0.63 m, hand-over 0.25-0.4 m away
TRANSFER_S = 15.0         # time budget of the learned skill: the teacher's demonstrations take 11.4-14.2 s, those with
                          # a re-grasp 13.2-14.2 s (60 development demos); the first test (v1) used 12 s


def palm_R(f, p):
    """Palm frame for fingers along f and palm facing p: x = thumb side, y = -p, z = f."""
    f, p = f / np.linalg.norm(f), p / np.linalg.norm(p)
    return np.column_stack([np.cross(-p, f), -p, f])


def axes(f, p):
    return [(2, f / np.linalg.norm(f), 1.0), (-2, p / np.linalg.norm(p), 1.0)]


def site_for_pinch(side, centre, f, p, pinch=None):
    pinch = (PINCH_R if side == "right" else PINCH_L) if pinch is None else pinch
    return np.asarray(centre, float) + palm_R(f, p) @ ((SITE_R if side == "right" else SITE_L) - pinch)


def ik_near(sim, ik, pos, ax, q_ref, tries=8, tol=0.006, seed=0):
    """IK solution close to q_ref (continuity), as pour.ik_near but for either arm."""
    rng = np.random.default_rng(seed)
    cands = []
    for k in range(tries + 1):
        q0 = q_ref if k == 0 else np.clip(q_ref + rng.normal(0, 0.6, 6), ik.lo, ik.hi)
        q, ok, ep, er = ik.solve(np.asarray(pos, float), ax, q0=q0, qbase=sim.d.qpos.copy(), restarts=0, iters=200)
        cands.append((float(ep), float(er), q))
    good = [(float(np.linalg.norm(q - q_ref)), ep, q) for ep, er, q in cands if ep < tol and er < 0.15]
    if good:
        _, ep, q = min(good, key=lambda g: g[0])
        return q, ep
    ep, er, q = min(cands, key=lambda c: c[0] + 0.05 * c[1])
    return q, ep


# ---------------------------------------------------------------------------------------------------- scene
def build_transfer_scene(name="scene_transfer.xml", visual=False, friction=1.0, mass=CUBE_MASS, edge=EDGE):
    path = build_scene(name=name, cup=False, place_marker=None, visual=visual)
    xml = open(path).read()
    r, g, b = S.COLORS["red"]
    world = [f'<body name="cube_red" pos="-0.37 -0.32 {TABLE_Z + edge / 2 + 0.001}"><freejoint name="cube_red_free"/>'
             f'<geom name="cube_red" type="box" size="{edge / 2} {edge / 2} {edge / 2}" mass="{mass}" rgba="{r} {g} {b} 1" '
             f'contype="1" conaffinity="3" friction="{friction:.3f} 0.02 0.002" condim="4" solref="0.004 1"/></body>']
    xml = xml.replace("  </worldbody>", "    " + "\n    ".join(world) + "\n  </worldbody>", 1)
    out = os.path.join(MODEL_DIR, name)
    open(out, "w").write(xml)
    return out


def make_sim(path, fr=1.0, mass=CUBE_MASS):
    from .robot import Pib
    sim = Pib(path)
    m = sim.m
    set_collision_bits(m)
    g, b = m.geom("cube_red").id, m.body("cube_red").id
    m.geom_friction[g, 0] = fr
    m.body_mass[b] = mass
    m.body_inertia[b] = mass * EDGE ** 2 / 6
    mujoco.mj_setConst(m, sim.d)
    sim.record = False
    return sim, Bimanual(sim)


CUBE_YAW = math.pi / 4
CUBE_YAW_SPREAD = float(os.environ.get("TR_YAW_SPREAD", "0.26"))   # the cube lies diagonally +-15 deg (ACT: fixed)
PICK = os.environ.get("TR_PICK", "reach")      # "reach": the pick angle the arm reaches there (cube angle unknown);
                                               # "aligned": the pinch lined up with the cube's faces (needs the angle)


def sample_cube(rng):
    lo, hi = CUBE_REGION
    xy = rng.uniform(lo, hi)
    return float(xy[0]), float(xy[1]), float(CUBE_YAW + rng.uniform(-CUBE_YAW_SPREAD, CUBE_YAW_SPREAD))


def left_start_q(sim):
    q, _ = ik_near(sim, sim.ikl, site_for_pinch("left", LEFT_START, F_L, P_L), axes(F_L, P_L),
                   (sim.ikl.lo + sim.ikl.hi) / 2, tries=16)
    return q


GRIP_R, TUCK_L = os.environ.get("TR_GRIP", "pinch_tuck"), int(os.environ.get("TR_TUCK", "2"))


def reset_transfer(sim, bi, cube, settle=0.3, q_l0=None):
    from .skills import Q_READY_R
    mujoco.mj_resetData(sim.m, sim.d)
    x, y, yaw = cube
    a = sim.qadr["cube_red_free"]
    sim.d.qpos[a:a + 7] = [x, y, TABLE_Z + EDGE / 2 + 0.001, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    sim.grip, bi.tuck_l = GRIP_R, TUCK_L
    q_l0 = left_start_q(sim) if q_l0 is None else q_l0
    sim.teleport(Q_READY_R, 0.0, q_l0)
    bi.teleport_left(q_l0, 0.0)
    sim.yaw = 0.0
    bi.hold(settle)
    return q_l0


def left_pinch_true(sim):
    b = sim.m.body("d01_l_palm_left").id
    return sim.d.xpos[b] + sim.d.xmat[b].reshape(3, 3) @ PINCH_L


def left_pinch_read(sim, bi):
    """Where the left hand's joint readings (forward kinematics) put its pinch centre."""
    p_site, R_site = sim.ikl.fk(bi.q_read_left(), sim.d.qpos.copy())
    return p_site + R_site @ (PINCH_L - SITE_L)


def left_has_cube(sim):
    """The cube touches the left thumb and at least one left finger (contacts: the privileged teacher's grasp check)."""
    m, d = sim.m, sim.d
    g = m.geom("cube_red").id
    thumb = finger = False
    for i in range(d.ncon):
        c = d.contact[i]
        if g not in (c.geom1, c.geom2):
            continue
        o = c.geom2 if c.geom1 == g else c.geom1
        if m.geom_contype[o] != 4:
            continue
        name = m.body(m.geom_bodyid[o]).name
        thumb |= "thumb" in name
        finger |= "finger" in name
    return thumb and finger


def left_grasp_ok_fingers(sim):
    """The left grasp as the hand servos' position readings report it (observable, unlike the contact check): with
    the cube between them the index stops near -35 deg and the thumb stretch near -26 deg; a miss closes the index all
    the way (about -57 deg) or stops the thumb almost at once (it landed on an edge). Thresholds from 60 teacher runs
    on development setups (50 good grasps, 10 misses)."""
    from .transfer_cam import finger_read
    f = np.degrees(finger_read(sim))
    return bool(f[4] > -45.0 and f[7] < -18.0)


def cube_pos(sim):
    return sim.d.xpos[sim.m.body("cube_red").id].copy()


def right_site_true(sim, bi=None):
    """Where the right hand's grasp site really is (privileged)."""
    return sim.d.site_xpos[sim.ik.site].copy()


def site_from_marker(sim, name="marker_r"):
    """Where a camera-only script thinks the right grasp site is: the camera's estimate of hand marker `name` plus
    the CAD offset from the marker to the site, turned by the hand orientation from the joint readings. None if the
    marker estimate is missing or older than 0.3 s."""
    cam = getattr(sim, "cam", None)
    if cam is None or name not in cam.half:
        return None
    est, age, valid = cam.estimate(name)
    if not valid or age > 0.3:
        return None
    m, d = sim.m, sim.d
    cache = sim.__dict__.setdefault("_mk_in_site", {})
    if name not in cache:                             # CAD: the marker in the grasp-site frame (rigid on the palm)
        bm = m.body(name).id
        Rs = d.site_xmat[sim.ik.site].reshape(3, 3)
        cache[name] = Rs.T @ (d.xpos[bm] - d.site_xpos[sim.ik.site])
    _, R_fk = sim.ik.fk(sim.q_read(), d.qpos.copy())
    return np.asarray(est, float) - R_fk @ cache[name]


def right_site_from_marker(sim, bi=None):
    return site_from_marker(sim, "marker_r")


def right_site_from_markers(sim, bi=None, names=("marker_rs", "marker_r")):
    """The first of the right hand's markers the camera currently sees (the cup's side grasp shows marker_rs)."""
    for n in names:
        est = site_from_marker(sim, n)
        if est is not None:
            return est
    return None


def hand_contacts(sim):
    """(touches right hand, touches left hand, touches table) for the cube."""
    m, d = sim.m, sim.d
    g = m.geom("cube_red").id
    r = l_ = t = False
    for i in range(d.ncon):
        c = d.contact[i]
        if g not in (c.geom1, c.geom2):
            continue
        o = c.geom2 if c.geom1 == g else c.geom1
        if m.geom_contype[o] == 2:
            r = True
        elif m.geom_contype[o] == 4:
            l_ = True
        elif o == m.geom("table_top").id:
            t = True
    return r, l_, t


def outcome(sim, lifted):
    c = cube_pos(sim)
    r, l_, t = hand_contacts(sim)
    held_left = bool(c[2] > TABLE_Z + 0.06 and l_ and not r)
    return dict(lifted=bool(lifted), held_left=held_left, cube_z_cm=round(float(c[2] - TABLE_Z) * 100, 1),
                touch_right=bool(r), touch_left=bool(l_), on_table=bool(t))


def aligned_pick_yaw(sim, c, theta, q_ref=None):
    """Palm-down pick yaw whose pinch axis is parallel to the cube's faces (yaw = cube yaw + k * 90 deg), the one
    closest to fingers-forward that the arm reaches without touching the table; None if there is none."""
    from .pour import ik_near as ik_near_r
    q_ref = sim.q_arm if q_ref is None else q_ref
    hi = np.array([0.0, 0.0, S.HIGH])
    cands = sorted((theta + k * math.pi / 2 for k in range(-2, 3)), key=lambda y: abs(y - 0.4))
    for yaw in cands:
        if not -0.45 <= yaw <= 1.75:
            continue
        ax = S.tilt_axes(yaw, S.TOP)
        q, e1 = ik_near_r(sim, S.grasp_point(c, yaw), ax, q_ref, tries=4)
        _, e2 = ik_near_r(sim, S.grasp_point(c, yaw) + hi, ax, q, tries=1)
        if max(e1, e2) < 0.008 and S.arm_table_clearance(sim, q) > -0.001:
            return yaw
    return None


def cube_yaw(sim):
    q = sim.d.xquat[sim.m.body("cube_red").id]
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


# ---------------------------------------------------------------------------------------------------- teacher
def teacher(sim, bi, speed=1.0, cen=None, inhand="true", left_target="true", log=None, theta=None, regrasp=None):
    """Scripted transfer. Privileged by default: the true cube pose for the pick and the true cube position in the
    right hand for the left hand's grasp. cen (camera estimate) + inhand="nominal" + left_target="fk" turn it into the
    camera-only baseline: pick where the camera says, assume the cube sits at the nominal pinch centre, and aim the left
    hand at where the right hand's joint readings (forward kinematics) put the cube.
    regrasp: "contact" (privileged contact check, the default with left_target="true"), "fingers" (the finger servos'
    readings, left_grasp_ok_fingers) or "none" (the default with left_target="fk")."""
    from .skills import Q_READY_R
    t = lambda x: x / speed
    ik_r, ik_l = sim.ik, sim.ikl
    q_l = bi.q_l.copy()
    lift = {"z0": cube_pos(sim)[2], "max": cube_pos(sim)[2]}

    def watch():
        lift["max"] = max(lift["max"], cube_pos(sim)[2])
    prev = sim.on_tick
    sim.on_tick = lambda: ((prev() if prev else None), watch())
    try:
        # 1. pick with the right hand (palm-down pinch, as in sorting)
        c0 = cube_pos(sim) if cen is None else np.asarray(cen, float)
        up, hi = np.array([0.0, 0.0, S.LIFT]), np.array([0.0, 0.0, S.HIGH])
        th = (cube_yaw(sim) if theta is None else theta) if PICK == "aligned" else CUBE_YAW
        yaw = aligned_pick_yaw(sim, c0, th)
        if yaw is None:                     # no aligned pick reachable: the closest the arm can do
            yaw, _ = S.top_yaw(sim, lambda y: [S.grasp_point(c0, y), S.grasp_point(c0, y) + hi])
        ax = S.tilt_axes(yaw, S.TOP)
        fine = (S.FINE[0], S.FINE[1] + GRIP_UP, S.FINE[2])
        g = S.grasp_point(c0, yaw, fine=fine)
        q_g, _ = ik_near(sim, ik_r, g, ax, sim.q_arm)
        q_up, _ = ik_near(sim, ik_r, g + up, ax, q_g, tries=1)
        q_hi, _ = ik_near(sim, ik_r, g + hi, ax, q_up, tries=1)
        ffp = bi.gravity_ff_right if RIGHT_FF_PICK else (lambda q: q)
        q_g, q_up, q_hi = ffp(q_g), ffp(q_up), ffp(q_hi)
        bi.play([sim.q_arm, q_hi], [q_l, q_l], [t(1.2)])
        bi.play([sim.q_arm, q_up], [q_l, q_l], [t(0.5)])
        # corrections above the cube: privileged teacher from the true grasp site; the camera-only script from the
        # camera's view of the hand marker (relative to its view of the cube, so camera calibration errors cancel)
        site_now = right_site_true if cen is None else right_site_from_marker
        corr, pre = np.zeros(3), np.array([0.0, 0.0, PRE_Z])
        if PICK_CORR:                                         # down to just above the grasp, then correct there
            q_pre, _ = ik_near(sim, ik_r, g + pre, ax, sim.q_arm, tries=1)
            bi.play([sim.q_arm, ffp(q_pre)], [q_l, q_l], [t(0.5)])
        for _ in range(PICK_CORR):
            bi.hold(t(0.3))                                   # let the arm settle (and a fresh camera frame arrive)
            now = site_now(sim, bi)
            if now is None:
                break
            e = (g + pre) - now
            if np.linalg.norm(e) < 0.003:
                break
            corr = corr + e
            q_pre, _ = ik_near(sim, ik_r, g + pre + corr, ax, sim.q_arm, tries=1)
            bi.play([sim.q_arm, ffp(q_pre)], [q_l, q_l], [t(0.25)])
        if PICK_CORR:
            q_g, _ = ik_near(sim, ik_r, g + corr, ax, sim.q_arm, tries=1)
            q_g = ffp(q_g)
            q_up, _ = ik_near(sim, ik_r, g + up + corr, ax, q_g, tries=1)
            q_up = ffp(q_up)
        bi.play([sim.q_arm, q_g], [q_l, q_l], [t(0.5 if PICK_CORR else 0.7)])
        bi.play([sim.q_arm, sim.q_arm], [q_l, q_l], [t(0.85)], h_r=(0.0, 1.0))
        bi.play([sim.q_arm, q_up, q_hi], [q_l, q_l, q_l], [t(0.4), t(0.5)])
        # 2. right hand to the hand-over pose, left hand to its pre-grasp at the same time
        b = sim.m.body("d01_r_palm_right").id
        if inhand == "true":
            Rp, pp = sim.d.xmat[b].reshape(3, 3), sim.d.xpos[b]
            off = Rp.T @ (cube_pos(sim) - pp)                 # where the cube sits in the right palm frame
        else:
            off = PINCH_R
        Rh = palm_R(F_R, P_R)
        site_r = H_POINT - Rh @ off + Rh @ SITE_R
        ax_ho = S.tilt_axes(YAW_HO, S.TOP)
        p_hi = sim.ik.fk(q_hi, sim.d.qpos.copy())[0]
        q_mid, _ = ik_near(sim, ik_r, 0.5 * (site_r + p_hi) + [0, 0, 0.02], S.tilt_axes(0.5 * (yaw + YAW_HO), S.TOP), q_hi)
        q_ho, _ = ik_near(sim, ik_r, site_r, ax_ho, q_mid)
        back = APPROACH * (P_L if APPROACH_DIR == "palm" else np.array([0, 0, 1.0]))
        pre_l = H_POINT - LEFT_BELOW * np.array([0, 0, 1.0]) - back     # the cube enters the open pinch
        q_lpre, _ = ik_near(sim, ik_l, site_for_pinch("left", pre_l, F_L, P_L), axes(F_L, P_L), q_l)
        ff = bi.gravity_ff_left if LEFT_FF else (lambda q: q)
        ffr = bi.gravity_ff_right if RIGHT_FF else (lambda q: q)
        q_mid, q_ho = ffr(q_mid), ffr(q_ho)
        bi.play([sim.q_arm, q_mid, q_ho], [q_l, ff(0.5 * (q_l + q_lpre)), ff(q_lpre)], [t(0.8), t(0.8)], h_l=(0.0, PRESHAPE))
        q_lpre = ff(q_lpre)
        sim.yaw = YAW_HO
        q_l = q_lpre
        bi.hold(t(0.2))
        # 3. left hand in along its fingers, onto the cube's lower half, and closes
        if left_target == "true":
            c_ho = cube_pos(sim)
        else:                       # where the right hand's joint readings and the nominal grip put the cube
            p_site, R_site = sim.ik.fk(sim.q_read(), sim.d.qpos.copy())
            c_ho = p_site + R_site @ (PINCH_R - SITE_R)       # the grasp site's frame is the palm frame
        tgt = c_ho - LEFT_BELOW * np.array([0, 0, 1.0])
        where = (lambda: left_pinch_true(sim)) if left_target == "true" else (lambda: left_pinch_read(sim, bi))
        corr = pre_l - where()                     # the arm's sag and offsets at the pre-grasp, corrected from here on
        q_lg, _ = ik_near(sim, ik_l, site_for_pinch("left", tgt + corr, F_L, P_L), axes(F_L, P_L), q_l, tries=2)
        q_lg = ff(q_lg)
        bi.play([sim.q_arm, sim.q_arm], [q_l, q_lg], [t(0.8)])
        q_l = q_lg
        bi.hold(t(0.15))
        for _ in range(CORRECTIONS):               # iterate: each command adds the remaining error, so the sum
            e2 = tgt - where()                     # eventually crosses the servos' deadband
            if np.linalg.norm(e2) < 0.004:
                break
            corr = corr + e2
            q_lg, _ = ik_near(sim, ik_l, site_for_pinch("left", tgt + corr, F_L, P_L), axes(F_L, P_L), q_l, tries=1)
            q_lg = ff(q_lg)
            bi.play([sim.q_arm, sim.q_arm], [q_l, q_lg], [t(0.25)])
            q_l = q_lg
            bi.hold(t(0.1))
        sim._dbg = dict(left_err_mm=round(float(np.linalg.norm(left_pinch_true(sim) - (cube_pos(sim) - LEFT_BELOW * np.array([0, 0, 1.0])))) * 1000, 1),
                        cube_ho=np.round(cube_pos(sim), 3).tolist())
        bi.play([sim.q_arm, sim.q_arm], [q_l, q_l], [t(0.85)], h_l=(PRESHAPE, 1.0))
        if regrasp is None:
            regrasp = "contact" if left_target == "true" else "none"
        if regrasp == "contact":
            missed = RETRY and not left_has_cube(sim)
        else:
            missed = regrasp == "fingers" and not left_grasp_ok_fingers(sim)
        if missed:
            # missed: open, come in again a little higher and deeper, close (shows recoveries in the data)
            bi.play([sim.q_arm, sim.q_arm], [q_l, q_l], [t(0.4)], h_l=(1.0, PRESHAPE))
            if left_target == "true":
                c_now = cube_pos(sim)
            else:
                p_site, R_site = sim.ik.fk(sim.q_read(), sim.d.qpos.copy())
                c_now = p_site + R_site @ (PINCH_R - SITE_R)
            tgt = c_now - (LEFT_BELOW - 0.005) * np.array([0, 0, 1.0]) + 0.005 * P_L
            for _ in range(2):
                e2 = tgt - where()
                corr = corr + e2
                q_lg, _ = ik_near(sim, ik_l, site_for_pinch("left", tgt + corr, F_L, P_L), axes(F_L, P_L), q_l, tries=1)
                q_lg = ff(q_lg)
                bi.play([sim.q_arm, sim.q_arm], [q_l, q_lg], [t(0.3)])
                q_l = q_lg
            bi.play([sim.q_arm, sim.q_arm], [q_l, q_l], [t(0.85)], h_l=(PRESHAPE, 1.0))
            sim._dbg["retry"] = True
        # 4. right hand lets go and backs off; then right to ready while the left shows the cube on its side
        bi.play([sim.q_arm, sim.q_arm], [q_l, q_l], [t(0.5)], h_r=(1.0, 0.0))
        p_now, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
        q_back, _ = ik_near(sim, ik_r, p_now + np.array([-0.02, 0.0, 0.06]), ax_ho, sim.q_arm, tries=2)
        bi.play([sim.q_arm, q_back], [q_l, q_l], [t(0.6)])
        q_lhold, _ = ik_near(sim, ik_l, site_for_pinch("left", LEFT_HOLD, F_L, P_L), axes(F_L, P_L), q_l, tries=2)
        q_lhold = ff(q_lhold)
        bi.play([sim.q_arm, Q_READY_R], [q_l, q_lhold], [t(1.2)])
        q_l = q_lhold
        bi.hold(t(1.0))
    finally:
        sim.on_tick = prev
    return outcome(sim, lift["max"] > lift["z0"] + 0.03)

"""Skill 5: basic Jenga with pib's index finger, mindful of cheap servos.

A tower of 12 levels of wooden blocks stands in front of pib. The blocks are 12 x 4 x 2.8 cm (standard Jenga is
7.5 x 2.5 x 1.5 cm; pib's fingertip is 2 cm thick, so a block's end face has to be larger than it). pib points its
index finger, pushes a block along its length and watches the force on the finger, as in Fazeli et al. 2019
(Science Robotics, "See, feel, act"): blocks differ slightly in height, so some are loose and slide out while others
carry the tower and resist; a stuck block is left alone and another one is tried. Here a level's middle block is
slightly thinner (0.35-0.7 mm) with probability P_LOOSE, so the level above rests on the two side blocks and the
middle one is free; otherwise the three are equal and share the load. (Random heights for every block make MuJoCo's
soft contacts let rocking blocks walk: an untouched tower crept 4 cm in 20 s. Equal side blocks keep every level flat.) Score = blocks pushed out before
the tower falls. On the real robot the finger force would come from the servos' load readings (STS servos report it).

The arm runs through the servo imperfection model (servo_profiles.py: calibration offsets, deadband, backlash,
resolution, latency) with new random draws every game, and the push is closed-loop on the fingertip position
computed from the joint encoders, so the finger stays on the block's end face despite them.
"""
import math
import os

import numpy as np

from .scene import MODEL_DIR, TABLE_Z, build_scene

BL, BW, BH = 0.12, 0.04, 0.028      # block length, width, height
BMASS = 0.080
P_LOOSE = 0.7
LEVELS = 12
TOWER_XY = (-0.38, -0.44)            # tower centre and yaw from the reach scan (all 9 push lines reachable)
TOWER_YAW = 0.25
TIP_LOCAL = (0.0004, -0.0004, 0.024)  # index fingertip push point in the d55_finger_tip body (hull cap centre)
GAP = 0.0004                          # side gap between neighbouring blocks of a level
PUSH_LEVELS = (4, 6, 8, 10)          # levels whose blocks run along the push direction, in the order they are tried
                                     # (lower ones would put pib's curled fingers on the table)
F_PROBE = 0.9                         # first 5 mm: a loose block slides with less than this on the finger
F_STUCK = 1.6                         # N on the finger once it slides: above this for 0.25 s it is dragging load
F_SOFT = 2.2                          # the push slows down as the finger force approaches this (gentle push)
F_MAX = 4.0                           # never push harder than this
# Worst-case servos (0.9 deg deadband) move the fingertip in jumps of several millimetres: every jump is a short force
# spike on the block. The teacher then judges the force low-passed over FORCE_TAU and stops on a drag of the rest of
# the tower above DRAG_STOP (PIB_WORST=1: worst-case values; else the original ones).
_W = __import__("os").environ.get("PIB_WORST", "1") == "1"
FORCE_TAU = 0.15 if _W else 0.0
DRAG_STOP = 0.005 if _W else 0.003
PROBE_T = 0.15 if _W else 0.04
RIGHT_HAND = ("d55_finger_tip", "d54_finger_distal", "d53_finger_middle", "d52_finger_proximal")


def push_dir(yaw=TOWER_YAW):
    return np.array([math.sin(yaw), -math.cos(yaw), 0.0])      # away from pib, along the pushable blocks


def lat_dir(yaw=TOWER_YAW):
    return np.array([math.cos(yaw), math.sin(yaw), 0.0])


def level_axis(k):
    """Even levels run along the push direction, odd levels across it."""
    return "push" if k % 2 == 0 else "across"


def build_jenga_scene(name="scene_jenga.xml", rng=None, visual=False, levels=LEVELS, tower_xy=TOWER_XY,
                      tower_yaw=TOWER_YAW, friction=0.38, p_loose=None, noslip=0, impratio=10, condim=3):
    """Tower of blocks; in each level the middle block is thinner (loose) with probability p_loose."""
    p_loose = P_LOOSE if p_loose is None else p_loose
    rng = np.random.default_rng(0) if rng is None else rng
    path = build_scene(name=name, cup=False, place_marker=None, visual=visual)
    xml = open(path).read()
    xml = xml.replace('noslip_iterations="3"', f'noslip_iterations="{int(noslip)}"', 1)
    xml = xml.replace('impratio="10"', f'impratio="{impratio:g}"', 1)
    key = '<body name="d55_finger_tip"'
    i = xml.index(key)
    j = xml.index(">", i) + 1
    xml = (xml[:j] + f'\n<site name="index_tip_right" pos="{TIP_LOCAL[0]} {TIP_LOCAL[1]} {TIP_LOCAL[2]}" size="0.004" '
           f'rgba="1 0.2 0.2 1" group="4"/>' + xml[j:])
    f, l = push_dir(tower_yaw), lat_dir(tower_yaw)
    c = np.array([tower_xy[0], tower_xy[1]])
    q = (math.cos(tower_yaw / 2), 0, 0, math.sin(tower_yaw / 2))
    bodies, z = [], TABLE_Z
    for k in range(levels):
        hs = np.full(3, BH)
        if rng.uniform() < p_loose:
            hs[1] = BH * (1 - rng.uniform(0.0125, 0.025))
        for b in range(3):
            off = (b - 1) * (BW + GAP)
            if level_axis(k) == "push":
                p, size = c + off * l[:2], (BW / 2, BL / 2)
            else:
                p, size = c + off * f[:2], (BL / 2, BW / 2)
            h = hs[b]
            shade = 0.80 + 0.07 * rng.uniform(-1, 1)
            bodies.append(f'<body name="blk_{k}_{b}" pos="{p[0]:.5f} {p[1]:.5f} {z + h / 2 + 0.0002:.5f}" '
                          f'quat="{q[0]:.6f} 0 0 {q[3]:.6f}"><freejoint/>'
                          f'<geom name="blk_{k}_{b}" type="box" size="{size[0]:.5f} {size[1]:.5f} {h / 2:.5f}" '
                          f'mass="{BMASS:.4f}" rgba="{shade:.3f} {shade * 0.83:.3f} {shade * 0.62:.3f} 1" contype="1" '
                          f'conaffinity="3" friction="{friction:.3f} 0.005 0.0001" condim="{condim}" solref="0.004 1"/></body>')
        z += float(hs.max())
    xml = xml.replace("  </worldbody>", "    " + "\n    ".join(bodies) + "\n  </worldbody>", 1)
    out = os.path.join(MODEL_DIR, name)
    open(out, "w").write(xml)
    return out


def block_names(levels=LEVELS):
    return [f"blk_{k}_{b}" for k in range(levels) for b in range(3)]


class Tower:
    """Bookkeeping: initial block poses, which blocks are out, and whether the tower still stands."""

    def __init__(self, sim, levels=LEVELS):
        self.sim, self.levels = sim, levels
        self.ids = {n: sim.m.body(n).id for n in block_names(levels)}
        self.p0 = {n: sim.d.xpos[i].copy() for n, i in self.ids.items()}
        self.out = set()
        hand_bodies = []
        for i in range(sim.m.nbody):
            nm = sim.m.body(i).name
            # every body of the right hand below the palm (finger and thumb links)
            p = i
            while p > 0 and sim.m.body(p).name != "d01_r_palm_right":
                p = sim.m.body_parentid[p]
            if p > 0:
                hand_bodies.append(i)
        self.hand = set(hand_bodies)

    def pos(self, n):
        return self.sim.d.xpos[self.ids[n]].copy()

    def disp_along(self, n, f=None):
        f = push_dir() if f is None else f
        return float((self.pos(n) - self.p0[n]) @ f)

    def removed(self, n):
        """Pushed far enough out that it is off the tower, or it fell."""
        k = int(n.split("_")[1])
        # past 55 % of its length the block's centre of mass is beyond the blocks below it: it tips off by itself
        return self.disp_along(n) > 0.55 * BL or self.pos(n)[2] < self.p0[n][2] - 0.75 * BH or k < 0

    def standing(self):
        """The tower stands while no block (other than those pushed out) has dropped or tipped: sliding a few
        millimetres is normal in Jenga, falling is not."""
        for n, p0 in self.p0.items():
            if n in self.out:
                continue
            p = self.pos(n)
            if p[2] < p0[2] - 0.5 * BH:
                return False
            R = self.sim.d.xmat[self.ids[n]].reshape(3, 3)
            if R[2, 2] < math.cos(math.radians(20)):
                return False
        return True

    def max_shift(self, exclude=None):
        return max(float(np.linalg.norm(self.pos(n) - p0)) for n, p0 in self.p0.items()
                   if n not in self.out and n != getattr(self, "active", None))

    def finger_force(self, n):
        """Normal force between pib's right hand and block n (N)."""
        import mujoco
        sim, bid = self.sim, self.ids[n]
        tot = 0.0
        fr = np.zeros(6)
        for i in range(sim.d.ncon):
            con = sim.d.contact[i]
            b1, b2 = sim.m.geom_bodyid[con.geom1], sim.m.geom_bodyid[con.geom2]
            if (b1 == bid and b2 in self.hand) or (b2 == bid and b1 in self.hand):
                mujoco.mj_contactForce(sim.m, sim.d, i, fr)
                tot += abs(fr[0])
        return tot


def candidates(tower):
    """Blocks to try, in order: per pushable level the middle one first, then the two sides (never one side only
    after the middle is gone, which would leave a level on a single block)."""
    out = []
    for k in PUSH_LEVELS:
        if k >= tower.levels - 1:      # never from the top level
            continue
        out += [(k, 1), (k, 0), (k, 2)]
    return out


def allowed(tower, k, b):
    gone = {bb for bb in range(3) if f"blk_{k}_{bb}" in tower.out}
    if b == 1:
        return not gone                       # middle only from a full level
    return 1 not in gone and len(gone) < 2    # a side only while the middle is still there


# ---------------------------------------------------------------------------------------------- expert
def tip_ik(sim):
    from .ik import ArmIK
    if not hasattr(sim, "ik_tip"):
        sim.ik_tip = ArmIK(sim.m, "right", "index_tip_right")
    return sim.ik_tip


def tip_pos(sim, measured=True):
    """Fingertip position from the measured joints (encoders) or the commanded ones."""
    from .ik import ARM
    ik = tip_ik(sim)
    q = np.array([sim.d.qpos[sim.qadr[n]] for n in ARM["right"]]) if measured else sim.q_arm
    p, _ = ik.fk(q, sim.d.qpos.copy())
    return p


def ik_tip_near(sim, pos, q_ref, f, tries=4, cold=0):
    """Fingertip IK (finger along f, roll free) close to q_ref: a warm start, `tries` perturbed starts and `cold`
    random restarts; among solutions within 6 mm the one nearest q_ref in joint space."""
    ik = tip_ik(sim)
    rng = np.random.default_rng(0)
    cands = []
    starts = [q_ref] + [np.clip(q_ref + rng.normal(0, 0.6, 6), ik.lo, ik.hi) for _ in range(tries)]
    starts += [rng.uniform(ik.lo, ik.hi) for _ in range(cold)]
    for q0 in starts:
        q, ok, ep, er = ik.solve(np.asarray(pos, float), [(2, f, 1.0)], q0=q0, qbase=sim.d.qpos.copy(), restarts=0,
                                 iters=200, tol_r=0.15)
        cands.append((float(ep), q))
    good = [(float(np.linalg.norm(q - q_ref)), ep, q) for ep, q in cands if ep < 0.006]
    if good:
        _, ep, q = min(good, key=lambda g: g[0])
        return q, ep
    ep, q = min(cands, key=lambda c: c[0])
    return q, ep


OBS_JENGA = 13   # q(6) hand(1) target near-face centre (3) block displacement (1) finger force (1) peak force (1)


def observe_jenga(sim, tower, n, start_face):
    from .ik import ARM
    qa = sim.q_read()          # joint angles as read (encoder frame / last command for PWM servos)
    return np.concatenate([qa, [sim.hand_state], start_face, [tower.disp_along(n)],
                           [min(5.0, sim.jenga_force)], [min(5.0, sim.jenga_peak)]]).astype(np.float32)


def push_block(sim, tower, k, b, speed=1.0, push_v=0.022, depth=0.085, gain=0.06):
    """Expert push of block (k, b): approach the near end face with the index finger, push along the block while
    correcting the fingertip's sideways and vertical error from the encoders, stop if the block resists (stuck),
    pull back. Returns 'removed', 'stuck' or 'pushed' (moved but not out)."""
    from .pour import play_keyframes
    t = lambda x: x / speed
    n = f"blk_{k}_{b}"
    f, l = push_dir(), lat_dir()
    c = tower.pos(n)
    face = c - f * (BL / 2)
    start = face - f * 0.02
    pre = face - f * 0.07
    sim.jenga_force = sim.jenga_peak = 0.0
    tower.active = n
    # the push line's start pose first (many starts, nearest to the current pose), the line end and the
    # pre-pose from it, so the whole stroke sits on one IK branch
    q_start, e2 = ik_tip_near(sim, start, sim.q_arm, f, tries=6, cold=10)
    q_end, e4 = ik_tip_near(sim, start + f * (depth + 0.02), q_start, f, tries=0)
    if e4 > 0.006:                       # the stroke end is not reachable from this branch: try the others
        for q_try, _ in [ik_tip_near(sim, start, q_start + 0.0, f, tries=0, cold=k) for k in (6, 12)]:
            q_e, e_e = ik_tip_near(sim, start + f * (depth + 0.02), q_try, f, tries=0)
            if e_e < e4:
                q_start, q_end, e4 = q_try, q_e, e_e
    q_pre, e1 = ik_tip_near(sim, pre, q_start, f, tries=0)
    play_keyframes(sim, [sim.q_arm, q_pre, q_start], [t(1.4), t(0.6)], label="reach")
    # push: the fingertip moves along f from start, slowing down as the finger force rises (a gentle, force-limited
    # push); sideways and vertical error of the measured fingertip is corrected by an integral term
    sim.events.append((sim.t, "push"))
    corr = np.zeros(3)
    stroke = depth + 0.02
    s_along, stall, result = 0.0, 0.0, "pushed"
    shift0 = tower.max_shift()
    q = q_start.copy()
    t_max = 2.5 * stroke / push_v
    t0 = sim.t
    probe_t = 0.0
    while sim.t - t0 < t_max / speed:
        F = sim.jenga_force
        probing = tower.disp_along(n) < 0.005
        v = push_v * (0.45 if probing else 1.0)          # feel the block slowly first
        f_soft = (F_PROBE + 0.2) if probing else F_SOFT  # and never press a block harder than that before it slides
        s_along = min(stroke, s_along + v * speed * sim.dt_ctrl * max(0.0, 1.0 - F / f_soft))
        goal = start + f * s_along
        err = goal - tip_pos(sim)
        err_perp = err - f * (err @ f)
        corr = np.clip(corr + gain * err_perp, -0.008, 0.008)
        q, ep = ik_tip_near(sim, goal + corr, q, f, tries=0)
        sim._tick(q, sim.hand_state)
        F_raw = tower.finger_force(n)
        a = 1.0 if FORCE_TAU <= 0 else min(1.0, sim.dt_ctrl / FORCE_TAU)
        F = (1 - a) * sim.jenga_force + a * F_raw          # low-passed finger force (spikes from servo jumps)
        sim.jenga_force = F
        sim.jenga_peak = max(sim.jenga_peak, F)
        moved = tower.disp_along(n)
        # stuck: the finger keeps feeling more than F_STUCK (the block carries load, also if it creeps along), or the
        # rest of the tower starts to move with it (what the head camera would see)
        stall = stall + sim.dt_ctrl if F > F_STUCK else max(0.0, stall - sim.dt_ctrl)
        probe_t = probe_t + sim.dt_ctrl if (probing and F > F_PROBE) else max(0.0, probe_t - sim.dt_ctrl)
        drag = tower.max_shift() - shift0
        if probe_t > PROBE_T or stall > 0.25 or F > F_MAX or drag > DRAG_STOP:
            result = "stuck"
            break
        if moved > 0.60 * BL or s_along >= stroke:
            break
    # pull back along the push line, then clear the tower
    sim.events.append((sim.t, "retract"))
    back, e3 = ik_tip_near(sim, start - f * 0.01, sim.q_arm, f, tries=0)
    play_keyframes(sim, [sim.q_arm, back, q_pre], [t(0.7), t(0.6)])
    sim.hold(t(0.4))
    if tower.removed(n):
        tower.out.add(n)
        result = "removed"
    return result


def play_jenga(sim, tower, skill=None, max_attempts=15):
    """Game: try candidate blocks in order; count blocks out while the tower stands. A second pass retries the
    blocks that were stuck: once others are out, the load shifts and some of them come loose."""
    from .pour import play_keyframes
    skill = skill or push_block
    log, score = [], 0
    stuck = []
    for pass_ in (0, 1):
        todo = candidates(tower) if pass_ == 0 else stuck
        stuck = []
        for (k, b) in todo:
            if len(log) >= max_attempts or not tower.standing():
                break
            if not allowed(tower, k, b) or f"blk_{k}_{b}" in tower.out:
                continue
            r = skill(sim, tower, k, b)
            ok = tower.standing()
            if r == "removed" and ok:
                score += 1
            if r == "stuck":
                stuck.append((k, b))
            n = f"blk_{k}_{b}"
            log.append(dict(block=n, result=r, standing=ok, moved_cm=round(tower.disp_along(n) * 100, 1),
                            peak_N=round(float(sim.jenga_peak), 2), tower_shift_cm=round(tower.max_shift() * 100, 1),
                            pass_=pass_))
            if not ok:
                break
        if not tower.standing() or not stuck:
            break
    play_keyframes(sim, [sim.q_arm, sim.q_ready_jenga], [1.0], label="ready")
    return dict(score=score, standing=tower.standing(), attempts=log)


def ready_pose(sim):
    """Pointing hand 12 cm in front of the tower's near face at the middle pushable level, finger along the push."""
    f = push_dir()
    c = np.array([TOWER_XY[0], TOWER_XY[1], TABLE_Z + (6 + 0.5) * BH])
    p = c - f * (BL / 2 + 0.12)
    q, ep = ik_tip_near(sim, p, sim.q_arm, f, tries=12)
    return q


def reset_jenga(sim, settle=1.0, profile="advanced", rng=None, imperfect=True):
    import mujoco
    from .skills import Q_READY_L, Q_READY_R
    from . import servo_profiles as SP
    mujoco.mj_resetData(sim.m, sim.d)
    sim.grip = "point"
    sim.teleport(Q_READY_R, 1.0, Q_READY_L)
    if not hasattr(sim, "q_ready_jenga"):
        sim.q_ready_jenga = ready_pose(sim)
    sim.teleport(sim.q_ready_jenga, 1.0, Q_READY_L)
    SP.apply_profile(sim, profile, rng=rng, imperfect=imperfect)
    sim.yaw = 0.0
    sim.jenga_force = sim.jenga_peak = 0.0
    sim.hold(settle)
    return Tower(sim)


def run_jenga_policy(sim, tower, policy, k, b, duration=None, ensemble_k=0.05):
    """Learned push skill for block (k, b): approach, gentle push watching the finger force, pull back.
    duration: time budget per push (env JENGA_S, default 9.5 s)."""
    import os
    from .policy import K
    duration = float(os.environ.get("JENGA_S", "9.5")) if duration is None else duration
    n = f"blk_{k}_{b}"
    f = push_dir()
    face = tower.p0[n] - f * (BL / 2)
    tower.active = n
    sim.jenga_force = sim.jenga_peak = 0.0
    sim.events.append((sim.t, "learned policy"))
    preds = []
    for t in range(int(round(duration / sim.dt_ctrl))):
        obs = observe_jenga(sim, tower, n, face)
        chunk = policy.predict(obs)
        chunk[:, :6] += obs[:6]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), 1.0)
        sim.jenga_force = tower.finger_force(n)
        sim.jenga_peak = max(sim.jenga_peak, sim.jenga_force)
    if tower.removed(n):
        tower.out.add(n)
        return "removed"
    return "stuck" if sim.jenga_peak > F_STUCK and tower.disp_along(n) < 0.03 else "pushed"

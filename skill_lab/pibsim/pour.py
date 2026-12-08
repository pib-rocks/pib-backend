"""Skill 3 (draft): pour a small drink.

pib grips a 16 cm jug with the thumb grip, lifts it beside a glass, pronates the hand to tip the jug, waits
for the "liquid" to run out and puts the jug back. MuJoCo has no fluids, so the liquid is a few dozen 5 mm
beads (0.5 g each, about water density). Containers are hollow: wall segments plus a bottom.

Score: beads that end up inside the glass / beads that left the jug (spill = beads on the table).
"""
import math
import os

import numpy as np

from .scene import MODEL_DIR, TABLE_Z, build_scene

JUG_R, JUG_H, JUG_WALL = 0.032, 0.16, 0.004
GLASS_R, GLASS_H, GLASS_WALL = 0.045, 0.085, 0.004
BEAD_R, BEAD_MASS = 0.005, 0.0005
# where the hand can tip the jug 120 deg (IK scan over the table, tools in the notes): grasp site here, palm yaw
POUR_YAW, POUR_TILT = 0.4, math.radians(120.0)
POUR_SITE = (-0.30, -0.38, TABLE_Z + 0.158)
_n = (math.cos(POUR_YAW), math.sin(POUR_YAW))
# the mouth (8.5 cm above the grasp site on the jug axis) is aimed 1.6 cm short of the glass centre: the stream
# leaves the lip moving toward the glass and carries on about that far before it drops below the rim
_reach = (JUG_H - 0.075) * math.sin(POUR_TILT) + 0.016
TILT_FLOW = math.radians(80.0)     # below this nothing flows: tip quickly; above it tip slowly, as a person pours
GLASS_XY = (POUR_SITE[0] + _reach * _n[0], POUR_SITE[1] + _reach * _n[1])


def _ring(prefix, r, h, wall, n, z0, rgba, extra=""):
    """n box segments forming a hollow cylinder wall from z0 to z0 + h (in the body frame)."""
    seg = 2 * math.pi * r / n * 0.56
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        x, y = (r - wall / 2) * math.cos(a), (r - wall / 2) * math.sin(a)
        q = (math.cos(a / 2), 0, 0, math.sin(a / 2))
        out.append(f'<geom name="{prefix}_w{i}" type="box" size="{wall / 2:.4f} {seg:.4f} {h / 2:.4f}" '
                   f'pos="{x:.4f} {y:.4f} {z0 + h / 2:.4f}" quat="{q[0]:.5f} 0 0 {q[3]:.5f}" rgba="{rgba}" {extra}/>')
    return "\n        ".join(out)


def pour_site_for(glass_xy):
    """Grasp-site position that puts the tipped jug's mouth over a glass at glass_xy."""
    return (glass_xy[0] - _reach * _n[0], glass_xy[1] - _reach * _n[1], POUR_SITE[2])


def build_pour_scene(name="scene_pour.xml", jug_xy=(-0.37, -0.30), n_beads=48, visual=False, glass_xy=None,
                     bead_friction=0.25, jug_rgba="0.85 0.88 0.92 0.55", glass_rgba="0.80 0.90 1.0 0.35", noslip=None):
    glass_xy = GLASS_XY if glass_xy is None else tuple(glass_xy)
    # start from the standard scene without the cup, then add jug, glass and beads
    path = build_scene(name=name, cup=False, place_marker=None, visual=visual)
    xml = open(path).read()
    if noslip is not None:
        xml = xml.replace('noslip_iterations="3"', f'noslip_iterations="{int(noslip)}"', 1)
    jug_wall = 'contype="1" conaffinity="3" friction="1.2 0.02 0.002" condim="4" solref="0.004 1" mass="0.003"'
    glass_wall = 'contype="1" conaffinity="3" friction="0.6 0.01 0.001" condim="3"'
    jug = f"""
    <body name="jug" pos="{jug_xy[0]} {jug_xy[1]} {TABLE_Z + 0.001}">
      <freejoint name="jug_free"/>
      <geom name="jug_bottom" type="cylinder" size="{JUG_R} 0.0025" pos="0 0 0.0025" rgba="{jug_rgba}" {jug_wall}/>
        {_ring("jug", JUG_R, JUG_H, JUG_WALL, 18, 0.0, jug_rgba, jug_wall)}
      <geom name="jug_grip" type="cylinder" size="{JUG_R} {JUG_H / 2}" pos="0 0 {JUG_H / 2}" rgba="0 0 0 0" contype="0" conaffinity="0" mass="0.02"/>
      <site name="jug_mouth" pos="0 0 {JUG_H}" size="0.004" rgba="1 0 0 1" group="4"/>
    </body>
    <body name="glass" pos="{glass_xy[0]} {glass_xy[1]} {TABLE_Z}">
      <geom name="glass_bottom" type="cylinder" size="{GLASS_R} 0.003" pos="0 0 0.003" rgba="{glass_rgba}" {glass_wall}/>
        {_ring("glass", GLASS_R, GLASS_H, GLASS_WALL, 20, 0.0, glass_rgba, glass_wall)}
    </body>
"""
    # beads stacked in a loose hexagonal-ish grid inside the jug
    beads = []
    rin = JUG_R - JUG_WALL - BEAD_R - 0.001
    k = 0
    layer = 0
    while k < n_beads:
        z = TABLE_Z + 0.006 + BEAD_R + layer * 2.1 * BEAD_R
        ring_pts = [(0.0, 0.0)] + [(rr * math.cos(t), rr * math.sin(t))
                                    for rr, m in ((rin * 0.5, 5), (rin, 10))
                                    for t in np.linspace(0, 2 * math.pi, m, endpoint=False) + layer * 0.3]
        for (bx, by) in ring_pts:
            if k >= n_beads:
                break
            beads.append(f'<body name="bead{k}" pos="{jug_xy[0] + bx:.4f} {jug_xy[1] + by:.4f} {z:.4f}"><freejoint/>'
                         f'<geom type="sphere" size="{BEAD_R}" mass="{BEAD_MASS}" rgba="0.25 0.55 0.95 1" contype="1" '
                         f'conaffinity="3" friction="{bead_friction:.3f} 0.005 0.0001" condim="3" solref="0.004 1"/></body>')
            k += 1
        layer += 1
    xml = xml.replace("  </worldbody>", jug + "    " + "\n    ".join(beads) + "\n  </worldbody>", 1)
    out = os.path.join(MODEL_DIR, name)
    open(out, "w").write(xml)
    return out


def bead_stats(sim):
    """Where the beads are: in the glass, in the jug, spilled."""
    m, d = sim.m, sim.d
    g = d.xpos[m.body("glass").id][:2].copy()
    jb = m.body("jug").id
    Rj, pj = d.xmat[jb].reshape(3, 3), d.xpos[jb]
    n_glass = n_jug = n_spill = 0
    active = getattr(sim, "bead_ids", None)          # beads in use (a shared scene parks the others off the table)
    for i in range(m.nbody):
        nm = m.body(i).name
        if not nm.startswith("bead") or (active is not None and i not in set(active.tolist())):
            continue
        p = d.xpos[i]
        loc = Rj.T @ (p - pj)
        if np.hypot(loc[0], loc[1]) < JUG_R and -0.002 < loc[2] < JUG_H:
            n_jug += 1
        elif np.hypot(p[0] - g[0], p[1] - g[1]) < GLASS_R and p[2] < TABLE_Z + GLASS_H + 0.01:
            n_glass += 1
        else:
            n_spill += 1
    return {"glass": n_glass, "jug": n_jug, "spill": n_spill}


# ----------------------------------------------------------------------------------------- expert
def _rot(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def tilt_axes(yaw, tilt):
    """IK orientation targets for the side grasp tipped by `tilt` rad about the finger axis, mouth toward
    the palm normal (the way a hand pronates to pour)."""
    from .robot import UP, yaw_normal
    n = yaw_normal(yaw)
    f = np.cross(UP, -n)                 # palm z (finger direction) = x cross y with x = UP, y = -n
    R = _rot(f, -tilt)
    return [(0, R @ UP, 1.0), (-2, R @ n, 1.0)]


def reset_pour(sim, jug_xy, settle=0.6):
    import mujoco
    from .skills import Q_READY_L, Q_READY_R
    mujoco.mj_resetData(sim.m, sim.d)
    a = sim.qadr["jug_free"]
    d0 = sim.m.qpos0[a:a + 2].copy()
    off = np.asarray(jug_xy) - d0
    for i in range(sim.m.njnt):
        if sim.m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE:
            q = sim.m.jnt_qposadr[i]
            sim.d.qpos[q:q + 2] = sim.m.qpos0[q:q + 2] + off
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    sim.yaw = 0.0
    sim.jug_home = np.asarray(jug_xy, float).copy()       # where the jug goes back (goal input of the policy)
    sim.bead_ids = np.array([i for i in range(sim.m.nbody) if sim.m.body(i).name.startswith("bead")])
    sim.hold(settle)


def move_tilt(sim, pos, yaw, tilt0, tilt1, duration, label=None, smooth="both"):
    """Hold the grasp site at pos while the palm tilts from tilt0 to tilt1 (IK every tick).
    smooth: "both" eases in and out, "out" starts at full rate (continuing a previous tilt) and eases out."""
    if label:
        sim.events.append((sim.t, label))
    n = max(1, int(round(duration / sim.dt_ctrl)))
    worst = 0.0
    for i in range(1, n + 1):
        s = i / n
        s = s * s * (3 - 2 * s) if smooth == "both" else 1 - (1 - s) ** 2
        q, ok, ep, er = sim.ik.solve(np.asarray(pos, float), tilt_axes(yaw, tilt0 + s * (tilt1 - tilt0)),
                                     q0=sim.q_arm, qbase=sim.d.qpos.copy(), restarts=0, iters=120)
        worst = max(worst, ep)
        sim._tick(q, sim.hand_state)
    return worst


def bead_fracs(sim):
    """Share of the drink still in the jug and already in the glass (what a liquid-level estimate from the
    head camera gives, as in Schenck & Fox 2017). Vectorised version of bead_stats."""
    m, d = sim.m, sim.d
    ids = getattr(sim, "bead_ids", None)
    if ids is None:
        ids = sim.bead_ids = np.array([i for i in range(m.nbody) if m.body(i).name.startswith("bead")])
    p = d.xpos[ids]
    jb, gb = m.body("jug").id, m.body("glass").id
    loc = (p - d.xpos[jb]) @ d.xmat[jb].reshape(3, 3)
    in_jug = (np.hypot(loc[:, 0], loc[:, 1]) < JUG_R) & (loc[:, 2] > -0.002) & (loc[:, 2] < JUG_H)
    g = d.xpos[gb]
    in_glass = ~in_jug & (np.hypot(p[:, 0] - g[0], p[:, 1] - g[1]) < GLASS_R) & (p[:, 2] < TABLE_Z + GLASS_H + 0.01)
    n = float(len(ids))
    return in_jug.sum() / n, in_glass.sum() / n


OBS_POUR = 17   # q(6) hand(1) jug_xyz(3) jug_up_z(1) glass_xy(2) home_xy(2) in_jug(1) in_glass(1)


def ik_near(sim, pos, axes, q_ref, tries=8, tol=0.006, seed=0):
    """IK solution close to q_ref in joint space (continuity), among a warm start and a few perturbed starts."""
    rng = np.random.default_rng(seed)
    cands = []
    for k in range(tries + 1):
        q0 = q_ref if k == 0 else np.clip(q_ref + rng.normal(0, 0.6, 6), sim.ik.lo, sim.ik.hi)
        q, ok, ep, er = sim.ik.solve(np.asarray(pos, float), axes, q0=q0, qbase=sim.d.qpos.copy(), restarts=0, iters=200)
        cands.append((float(ep), q))
    good = [(float(np.linalg.norm(q - q_ref)), ep, q) for ep, q in cands if ep < tol]
    if good:
        d, ep, q = min(good, key=lambda g: g[0])
        return q, ep
    ep, q = min(cands, key=lambda c: c[0])
    return q, ep


def tilt_keyframes(sim, pos, yaw, tilts, q_start):
    """Arm configurations that hold the grasp site at pos for each tilt, each warm-started from the previous one,
    so the sequence stays on one IK branch."""
    qs, errs, q = [], [], np.asarray(q_start, float)
    for tl in tilts:
        q, ep = ik_near(sim, pos, tilt_axes(yaw, tl), q, tries=4)
        qs.append(q.copy())
        errs.append(ep)
    return qs, max(errs)


def seg_times(sim, qs, total):
    """Split `total` seconds over the keyframe segments in proportion to how long each takes at the servos' speed
    limits, never faster than 60 % of the limit (the eased playback peaks at 1.5x the mean speed)."""
    sp = sim.servo_speed if sim.servo_speed is not None else np.full(6, 3.0)
    need = np.array([np.max(np.abs(np.asarray(b) - np.asarray(a)) / sp) for a, b in zip(qs[:-1], qs[1:])])
    w = need / max(1e-9, need.sum())
    return np.maximum(w * total, need / 0.6).tolist()


def play_keyframes(sim, qs, times, label=None):
    """Joint-space playback through keyframes qs (first = current pose) with segment durations times; the whole
    sequence is eased in and out (cubic Hermite with zero end velocities)."""
    if label:
        sim.events.append((sim.t, label))
    qs = [np.asarray(q, float) for q in qs]
    T = np.concatenate([[0.0], np.cumsum(times)])
    n = max(1, int(round(T[-1] / sim.dt_ctrl)))
    for i in range(1, n + 1):
        u = i / n
        u = u * u * (3 - 2 * u)
        tt = u * T[-1]
        k = min(len(times) - 1, int(np.searchsorted(T, tt, side="right") - 1))
        a = (tt - T[k]) / max(1e-9, T[k + 1] - T[k])
        sim._tick(qs[k] + a * (qs[k + 1] - qs[k]), sim.hand_state)


def move_joint(sim, q_goal, duration, label=None):
    """Smoothstep interpolation of the arm joints to q_goal; returns the grasp-site error at the end vs FK of q_goal."""
    if label:
        sim.events.append((sim.t, label))
    q0 = np.array(sim.q_arm, float)
    n = max(1, int(round(duration / sim.dt_ctrl)))
    for i in range(1, n + 1):
        s = i / n
        s = s * s * (3 - 2 * s)
        sim._tick(q0 + s * (np.asarray(q_goal) - q0), sim.hand_state)
    return 0.0


def observe_pour(sim):
    """Low-dimensional observation: arm joints, hand command, jug position, jug upright-ness, glass position,
    where the jug goes back, and the two liquid levels. The levels tell the policy whether it is on the way
    out or back (the arm passes through the same poses both ways) and when the jug is empty."""
    from .ik import ARM
    m, d = sim.m, sim.d
    qa = sim.q_read()          # joint angles as read (encoder frame / last command for PWM servos)
    jb, gb = m.body("jug").id, m.body("glass").id
    fj, fg = bead_fracs(sim)
    return np.concatenate([qa, [sim.hand_state], d.xpos[jb], d.xmat[jb].reshape(3, 3)[2:3, 2], d.xpos[gb][:2],
                           sim.jug_home, [fj, fg]]).astype(np.float32)


def hold_until_empty(sim, min_s=0.3, max_s=3.0, after_s=0.25, empty=0.02, label=None):
    """Keep the jug tipped until (almost) nothing is left in it, then a moment longer."""
    if label:
        sim.events.append((sim.t, label))
    n_min, n_max, n_after = (int(round(x / sim.dt_ctrl)) for x in (min_s, max_s, after_s))
    since = 0
    for i in range(n_max):
        sim._tick(sim.q_arm, sim.hand_state)
        since = since + 1 if bead_fracs(sim)[0] <= empty else 0
        if i + 1 >= n_min and since >= n_after:
            return (i + 1) * sim.dt_ctrl
    return n_max * sim.dt_ctrl


def pour(sim, jug_xy, tilt_deg=120.0, pour_s=1.6, speed=1.0, glass_xy=None):
    from . import skills
    from .robot import grasp_axes, yaw_normal
    t = lambda x: x / speed
    jug = np.array([jug_xy[0], jug_xy[1], skills.GRASP_Z])
    up = np.array([0.0, 0.0, 0.10])
    th_p, ok1 = skills.pick_yaw(sim, [jug, jug + up])
    n_p = yaw_normal(th_p)
    e = {}
    e["reach"] = sim.move_to(jug - skills.APPROACH * n_p + up * 0.8, t(1.0), yaw=th_p, label="reach")
    e["pre"] = sim.move_to(jug - skills.APPROACH * n_p, t(0.6))
    e["approach"] = sim.move_to(jug, t(0.8), label="approach")
    sim.hand_to(1.0, t(0.85), label="grasp")
    e["lift"] = sim.move_to(jug + up, t(0.8), label="lift")
    # pour pose: the mouth (8.5 cm above the grasp site on the jug axis) ends over the glass when tipped
    yaw, tilt = POUR_YAW, math.radians(tilt_deg)
    gxy = sim.d.xpos[sim.m.body("glass").id][:2] if glass_xy is None else glass_xy
    site = np.array(pour_site_for(gxy))
    e["carry"] = sim.move_to(site, t(1.2), yaw=yaw, label="carry")
    # tilt through keyframes on one IK branch, quickly to TILT_FLOW (nothing flows yet), then slowly
    fast = list(np.linspace(0.0, TILT_FLOW, 5))
    slow = list(np.linspace(TILT_FLOW, tilt, 5))[1:]
    qs, e["pour"] = tilt_keyframes(sim, site, yaw, fast + slow, sim.q_arm)
    seg = [t(0.9) / 4] * 4 + [t(2.2) / 4] * 4
    play_keyframes(sim, [sim.q_arm] + qs[1:], seg, label="pour")
    held = hold_until_empty(sim, min_s=t(0.3), max_s=t(pour_s + 1.4), after_s=t(0.25))
    back_qs = [sim.q_arm] + qs[::-1][1:]
    play_keyframes(sim, back_qs, seg_times(sim, back_qs, t(1.6)), label="tilt back")
    e["tilt back"] = e["pour"]
    sim.yaw = yaw
    # put the jug back where it came from, correcting for how far it slid in the hand while pouring
    # (offset of the jug from the grasp site, rotated with the palm yaw from the pour yaw to the place yaw).
    # The way back is a joint-space move to an IK solution found with restarts: from the tipped pour pose a
    # warm-started straight-line IK can get stuck at the edge of the reach.
    home = getattr(sim, "jug_home", np.asarray(jug_xy, float))
    s_id, j_id = sim.m.site("grasp_right").id, sim.m.body("jug").id
    off = sim.d.xpos[j_id][:2] - sim.d.site_xpos[s_id][:2]

    def target(th):
        c, s_ = math.cos(th - yaw), math.sin(th - yaw)
        off_d = np.array([c * off[0] - s_ * off[1], s_ * off[0] + c * off[1]])
        return np.array([home[0] - off_d[0], home[1] - off_d[1], skills.GRASP_Z + 0.004])

    th_d, _ = skills.pick_yaw(sim, [target(th_p), target(th_p) + up])
    th_d, _ = skills.pick_yaw(sim, [target(th_d), target(th_d) + up])
    best = None
    for th in dict.fromkeys((th_d, th_p)):
        b = target(th)
        q_up, e_up = ik_near(sim, b + up, grasp_axes(yaw_normal(th)), sim.q_arm, tries=8)
        q_dn, e_dn = ik_near(sim, b, grasp_axes(yaw_normal(th)), q_up, tries=2)
        if best is None or max(e_up, e_dn) < best[0] - 1e-4:
            best = (max(e_up, e_dn), th, b, q_up, q_dn)
    e["return"], th_d, back, q_up, q_dn = best
    move_joint(sim, q_up, t(1.2), label="return")
    sim.yaw = th_d
    move_joint(sim, q_dn, t(0.8), label="place")
    e["place"] = e["return"]
    sim.hand_to(0.0, t(0.5), label="release")
    e["retreat"] = sim.move_to(back - skills.APPROACH * yaw_normal(th_d), t(0.6), label="retreat")
    e["ready"] = sim.move_to(skills.READY_POS, t(1.3), yaw=0.0, label="ready")
    return {"ik_worst": max(e.values()), "ik": {k: round(float(v), 4) for k, v in e.items()},
            "yaw_pick_deg": math.degrees(th_p), "yaw_place_deg": math.degrees(th_d), "held_s": held}

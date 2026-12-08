"""Skill 4: sort cubes by colour.

pib picks each 4.5 cm cube with a top grasp (palm down, fingers forward: the side grasp pronated 90 degrees, the way
people pick up a small block) and puts it on the pad of its colour. The learned part is a goal-conditioned
pick-and-place: told which cube and which pad, the policy moves that cube. A sorter calls it once per cube that is
not on its pad yet; that is the planner layer, the same place a language-model planner would sit (as in SayCan).
"""
import math
import os

import numpy as np

from .pour import move_joint, tilt_axes
from .scene import MODEL_DIR, TABLE_Z, build_scene

EDGE, CUBE_MASS = 0.045, 0.06
COLORS = {"red": (0.88, 0.22, 0.20), "green": (0.22, 0.64, 0.34), "blue": (0.20, 0.45, 0.86)}
ORDER = ("red", "green", "blue")
PADS = {"red": (-0.240, -0.412), "green": (-0.172, -0.322), "blue": (-0.218, -0.232)}
PAD_ORDER = ("blue", "green", "red")   # fill the pads from the robot outward: the open fingers reach forward
PAD_HALF = 0.036
CUBE_REGION = (np.array([-0.44, -0.39]), np.array([-0.30, -0.25]))
MIN_GAP = 0.10
TOP = math.pi / 2                 # pronation from the side grasp: palm down, fingers forward, thumb to the left
FINE = (0.010, 0.004, 0.0)   # measured best extra offset of the pinch centre (thumb side, up, along the fingers)
LIFT = 0.07
HIGH = 0.11
YAWS_TOP = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2]


def build_sort_scene(name="scene_sort.xml", visual=False, friction=1.0, mass=CUBE_MASS, edge=EDGE):
    path = build_scene(name=name, cup=False, place_marker=None, visual=visual)
    xml = open(path).read()
    world = []
    for c, (px, py) in PADS.items():
        r, g, b = COLORS[c]
        world.append(f'<geom name="pad_{c}" type="box" pos="{px} {py} {TABLE_Z + 0.0006}" size="{PAD_HALF} {PAD_HALF} 0.0006" '
                     f'rgba="{0.55 + 0.45 * r:.3f} {0.55 + 0.45 * g:.3f} {0.55 + 0.45 * b:.3f} 1" contype="0" conaffinity="0"/>')
    for k, c in enumerate(ORDER):
        r, g, b = COLORS[c]
        world.append(f'<body name="cube_{c}" pos="{-0.40 + 0.06 * k} -0.31 {TABLE_Z + edge / 2 + 0.001}">'
                     f'<freejoint name="cube_{c}_free"/>'
                     f'<geom name="cube_{c}" type="box" size="{edge / 2} {edge / 2} {edge / 2}" mass="{mass}" '
                     f'rgba="{r} {g} {b} 1" contype="1" conaffinity="3" friction="{friction:.3f} 0.02 0.002" condim="4" '
                     f'solref="0.004 1"/></body>')
    xml = xml.replace("  </worldbody>", "    " + "\n    ".join(world) + "\n  </worldbody>", 1)
    out = os.path.join(MODEL_DIR, name)
    open(out, "w").write(xml)
    return out


def sample_layout(rng, region=CUBE_REGION, gap=MIN_GAP):
    lo, hi = region
    while True:
        pts = [rng.uniform(lo, hi) for _ in ORDER]
        if all(np.linalg.norm(pts[i] - pts[j]) >= gap for i in range(3) for j in range(i + 1, 3)):
            return {c: (float(p[0]), float(p[1]), float(rng.uniform(-0.26, 0.26))) for c, p in zip(ORDER, pts)}


def reset_sort(sim, layout, settle=0.4):
    import mujoco
    from .skills import Q_READY_L, Q_READY_R
    mujoco.mj_resetData(sim.m, sim.d)
    for c, (x, y, yaw) in layout.items():
        a = sim.qadr[f"cube_{c}_free"]
        sim.d.qpos[a:a + 7] = [x, y, TABLE_Z + EDGE / 2 + 0.001, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    sim.grip = "pinch"
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    sim.yaw = 0.0
    sim.hold(settle)


def cube_pos(sim, c):
    return sim.d.xpos[sim.m.body(f"cube_{c}").id].copy()


def on_pad(sim, c, pad=None):
    p = cube_pos(sim, c)
    px, py = PADS[c] if pad is None else pad
    return bool(abs(p[0] - px) < PAD_HALF and abs(p[1] - py) < PAD_HALF and p[2] < TABLE_Z + EDGE * 0.75)


def _f(yaw):
    from .robot import yaw_normal
    return np.cross([0.0, 0.0, 1.0], -yaw_normal(yaw))      # finger direction for this palm yaw


def grasp_point(center, yaw, fine=FINE):
    """Grasp-site target that puts the pinch centre of the palm-down hand at the cube centre. In the palm frame the
    site is at (-3, -5, 7.2) cm and the pinch centre at PINCH_CENTER; palm down means palm x = n (thumb side),
    palm y = up, palm z = f (fingers). fine = extra (n, up, f) offsets."""
    from .robot import PINCH_CENTER, yaw_normal
    d = np.array([-0.030, -0.050, 0.072]) - PINCH_CENTER
    n, f = yaw_normal(yaw), _f(yaw)
    return (np.asarray(center, float) + (d[0] + fine[0]) * n + (d[1] + fine[1]) * np.array([0, 0, 1.0])
            + (d[2] + fine[2]) * f)


def arm_table_clearance(sim, q):
    """Smallest signed distance between the right arm's collision hulls and the table top for arm pose q
    (other joints as they are now). Negative = the arm would be pushed into the table."""
    import mujoco
    from .ik import ARM
    m = sim.m
    d = mujoco.MjData(m)
    d.qpos[:] = sim.d.qpos
    for n, v in zip(ARM["right"], q):
        d.qpos[sim.qadr[n]] = v
    mujoco.mj_forward(m, d)
    table = m.geom("table_top").id
    worst = 1.0
    for i in range(d.ncon):
        con = d.contact[i]
        if table in (con.geom1, con.geom2):
            other = con.geom2 if con.geom1 == table else con.geom1
            if m.geom_contype[other] == 2:
                worst = min(worst, float(con.dist))
    return worst


def top_yaw(sim, pts_of_yaw, tol=0.008, q_ref=None):
    """Smallest palm yaw at which a palm-down hand reaches every point (pts_of_yaw(yaw) -> list of points, the
    lowest first) without the arm touching the table; falls back to the smallest error."""
    from .pour import ik_near
    q_ref = sim.q_arm if q_ref is None else q_ref
    best = None
    for yaw in YAWS_TOP:
        pts = pts_of_yaw(yaw)
        q_lo, e_lo = ik_near(sim, pts[0], tilt_axes(yaw, TOP), q_ref, tries=4)
        worst = e_lo
        for p in pts[1:]:
            _, ep = ik_near(sim, p, tilt_axes(yaw, TOP), q_lo, tries=1)
            worst = max(worst, ep)
        if worst < tol and arm_table_clearance(sim, q_lo) > -0.001:
            return yaw, True
        if best is None or worst < best[0]:
            best = (worst, yaw)
    return best[1], False


def move_line(sim, p1, yaw, tilt, duration, label=None):
    """Straight line of the grasp site to p1 at a fixed tilted orientation (IK every tick, warm start)."""
    if label:
        sim.events.append((sim.t, label))
    p0, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    n = max(1, int(round(duration / sim.dt_ctrl)))
    worst = 0.0
    for i in range(1, n + 1):
        s = i / n
        s = s * s * (3 - 2 * s)
        q, ok, ep, er = sim.ik.solve(p0 + s * (np.asarray(p1) - p0), tilt_axes(yaw, tilt), q0=sim.q_arm,
                                     qbase=sim.d.qpos.copy(), restarts=0, iters=120)
        worst = max(worst, ep)
        sim._tick(q, sim.hand_state)
    return worst


def ik_top(sim, p, yaw, restarts=6):
    q, ok, ep, er = sim.ik.solve(np.asarray(p, float), tilt_axes(yaw, TOP), q0=sim.q_arm, qbase=sim.d.qpos.copy(),
                                 restarts=restarts, iters=200)
    return q, ep


OBS_CUBE = 12   # q(6) hand(1) target cube xyz(3) target pad xy(2)


def observe_cube(sim, c, pad):
    from .ik import ARM
    qa = sim.q_read()          # joint angles as read (encoder frame / last command for PWM servos)
    return np.concatenate([qa, [sim.hand_state], cube_pos(sim, c), np.asarray(pad, float)]).astype(np.float32)


def pick_place_cube(sim, c, pad=None, speed=1.0):
    """Expert: palm-down pinch of cube c, put it on its pad (or on `pad`), back to the ready pose.
    Every pose is an IK solution next to the previous one (one IK branch, no flips) played back in joint space;
    transit happens HIGH above the grasp height so the hanging thumb clears the other cubes."""
    from .pour import ik_near, play_keyframes
    from .skills import Q_READY_R
    t = lambda x: x / speed
    pad = PADS[c] if pad is None else pad
    up = np.array([0.0, 0.0, LIFT])
    hi = np.array([0.0, 0.0, HIGH])
    cen = cube_pos(sim, c)
    yaw, ok1 = top_yaw(sim, lambda y: [grasp_point(cen, y), grasp_point(cen, y) + hi])
    ax = tilt_axes(yaw, TOP)
    g = grasp_point(cen, yaw)
    e = {}
    q_g, e["grasp_pose"] = ik_near(sim, g, ax, sim.q_arm, tries=8)
    q_up, e["up"] = ik_near(sim, g + up, ax, q_g, tries=1)
    q_hi, e["high"] = ik_near(sim, g + hi, ax, q_up, tries=1)
    play_keyframes(sim, [sim.q_arm, q_hi], [t(1.2)], label="reach")
    sim.yaw = yaw
    play_keyframes(sim, [sim.q_arm, q_up, q_g], [t(0.5), t(0.7)], label="approach")
    sim.hand_to(1.0, t(0.85), label="grasp")
    play_keyframes(sim, [sim.q_arm, q_up, q_hi], [t(0.4), t(0.5)], label="lift")
    # where the cube sits in the hand (it can shift while the fingers close): keep that offset at the pad
    s_id = sim.m.site("grasp_right").id
    dst = np.array([pad[0], pad[1], TABLE_Z + EDGE / 2 + 0.006])

    def site_for(y, ref_yaw):
        off = cube_pos(sim, c) - sim.d.site_xpos[s_id]
        cth, sth = math.cos(y - ref_yaw), math.sin(y - ref_yaw)
        od = np.array([cth * off[0] - sth * off[1], sth * off[0] + cth * off[1], off[2]])
        gp = dst - od
        gp[2] = max(gp[2], grasp_point(dst, y)[2] - 0.004)   # never below the nominal grasp height at the pad
        return gp

    yaw_p, ok2 = top_yaw(sim, lambda y: [site_for(y, yaw), site_for(y, yaw) + hi], q_ref=q_hi)
    axp = tilt_axes(yaw_p, TOP)
    gp = site_for(yaw_p, yaw)
    q_phi, e["carry"] = ik_near(sim, gp + hi, axp, q_hi, tries=8)
    play_keyframes(sim, [sim.q_arm, q_phi], [t(1.2)], label="carry")
    sim.yaw = yaw_p
    if np.linalg.norm(cube_pos(sim, c) - sim.d.site_xpos[s_id]) > 0.06:    # dropped on the way: give up this try
        sim.hand_to(0.0, t(0.4), label="release")
        play_keyframes(sim, [sim.q_arm, Q_READY_R], [t(1.0)], label="ready")
        sim.yaw = 0.0
        return {"ik_worst": float(max(e.values())), "ik": {k: round(float(v), 4) for k, v in e.items()},
                "yaw_pick": yaw, "yaw_place": yaw_p, "reach_ok": False, "dropped": True,
                "pre_release_err_cm": -1.0, "pre_release_dz_cm": 0.0, "release_shift_cm": 0.0}
    gp = site_for(yaw_p, yaw_p)          # measure again above the pad: the cube can turn in the pinch on the way
    q_pup, e["lower"] = ik_near(sim, gp + up, axp, q_phi, tries=1)
    q_pg, e["place"] = ik_near(sim, gp, axp, q_pup, tries=1)
    play_keyframes(sim, [sim.q_arm, q_pup, q_pg], [t(0.4), t(0.6)], label="place")
    pre = cube_pos(sim, c)
    sim.hand_to(0.0, t(0.5), label="release")
    play_keyframes(sim, [sim.q_arm, q_pup, q_phi], [t(0.3), t(0.4)], label="retreat")
    play_keyframes(sim, [sim.q_arm, Q_READY_R], [t(1.0)], label="ready")
    sim.yaw = 0.0
    post = cube_pos(sim, c)
    return {"ik_worst": float(max(e.values())), "ik": {k: round(float(v), 4) for k, v in e.items()},
            "yaw_pick": yaw, "yaw_place": yaw_p, "reach_ok": bool(ok1 and ok2), "dropped": False,
            "pre_release_err_cm": round(float(np.hypot(*(pre[:2] - dst[:2]))) * 100, 1),
            "pre_release_dz_cm": round(float(pre[2] - dst[2]) * 100, 1),
            "release_shift_cm": round(float(np.hypot(*(post[:2] - pre[:2]))) * 100, 1)}


def to_ready(sim, lift=0.08):
    """Planner step between two skill calls: lift the hand straight up, then a joint-space move back to the ready pose,
    so the next call starts where every demonstration starts. An empty hand opens on the way; a held cube stays held."""
    from .pour import ik_near
    from .skills import Q_READY_R
    if np.abs(np.asarray(sim.q_arm) - Q_READY_R).max() < 0.03:
        return
    holding = any(cube_pos(sim, c)[2] > TABLE_Z + EDGE / 2 + 0.012 for c in ORDER)
    h = sim.hand_state if holding else 0.0
    p, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    q_up, _ = ik_near(sim, p + np.array([0.0, 0.0, lift]), (), sim.q_arm, tries=4)
    sim.events.append((sim.t, "back to ready"))
    for q_goal, T in ((q_up, 0.6), (Q_READY_R, 1.4)):
        q0 = np.array(sim.q_arm, float)
        n = max(1, int(round(T / sim.dt_ctrl)))
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            sim._tick(q0 + u * (np.asarray(q_goal) - q0), h)


def sort_cubes(sim, skill=None, max_calls=6, reset=False):
    """Planner layer: move every cube that is not on its pad yet, filling the pads from the robot outward.
    skill(sim, colour, pad) defaults to the scripted expert. With reset, the arm goes back to the ready pose between
    calls (a learned call that runs out of time can otherwise leave the arm anywhere)."""
    skill = skill or (lambda s, c, p: pick_place_cube(s, c, p))
    calls = 0
    while calls < max_calls:
        todo = [c for c in PAD_ORDER if not on_pad(sim, c)]
        if not todo:
            break
        c = todo[0]
        if reset and calls > 0:
            to_ready(sim)
        skill(sim, c, PADS[c])
        calls += 1
    if reset:
        to_ready(sim)
    return {"sorted": sum(on_pad(sim, c) for c in ORDER), "calls": calls}


def run_cube_policy(sim, policy, c, pad, duration=9.0, ensemble_k=0.05, label="learned policy"):
    """Learned goal-conditioned pick-and-place of cube c onto pad (temporal ensembling over action chunks)."""
    from .policy import K
    n = int(round(duration / sim.dt_ctrl))
    preds = []
    sim.events.append((sim.t, label))
    for t in range(n):
        obs = observe_cube(sim, c, pad)
        chunk = policy.predict(obs)
        chunk[:, :6] += obs[:6]
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))

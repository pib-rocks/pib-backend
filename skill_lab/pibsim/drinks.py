"""Drinks: pib pours two drinks into one glass and stirs them, three skills learned from demonstrations.

  A  right pour   the right hand takes jug 1 (blue drink), pours it into the glass in the middle of the table and puts
                  the jug back where it was
  B  left pour    the left hand takes jug 2 (red drink), pours it on top of the blue one and puts jug 2 back where it was
  C  swirl        the right hand takes the full glass (power grip, 8 cm up), lifts it 1.5 cm, swirls it three times in
                  place and sets it down

Everything is a real grasp: the hands hold the jugs and the glass with their fingers (no welds, no shortcuts). The
glass is a 12 cm tall tumbler, 6.4 cm wide (as the jugs), with the jugs' grippy walls, on a free joint: the hands can knock it
over. The drinks are 2 g beads (2 ml of liquid each), 25-40 per jug (50-80 g).

Each skill's network gets only what pib could have on the real robot: the head camera's estimates (pibsim.oak) of the
object it handles, of the glass (and the home coaster) and of two markers on the working hand, the arm's joints as
read and its six servo load readings. Servo flaws: drawn per episode from the measured ranges up to the worst case
(PIB_WORST=2, pibsim.realism.FEETECH_RANGE; tested at both ends, PIB_WORST=1 and 0).

Teachers (scripted, as for the other skills): privileged (true positions, liquid levels, hand corrections from the true
hand) for the demonstrations; camera-only (what the camera sees, corrections from the hand markers, fixed pouring
times) as the baseline.
"""
import math
import os

import mujoco
import numpy as np

from . import pour as P
from . import pour_cam as PC
from . import skills as K
from .scene import MODEL_DIR, TABLE_Z

# ------------------------------------------------------------------------------------------------------------ layout
GLASS_R, GLASS_H, GLASS_WALL = 0.032, 0.12, 0.004    # as wide as the jugs: the power grip that holds a jug holds it
GLASS_FRICTION = 1.2                                # the jugs' wall friction (tests in the notes)
GLASS_C = (-0.074, -0.33)           # in front of pib's torso: both pours and the swirl reach it (IK scan, notes)
GLASS_SPREAD = 0.012                # the glass stands within +-1.2 cm of that spot
GRASP_GLASS_Z = 0.08                # power grip 8 cm up the glass (thumb below the rim; lifts it, tests in the notes)
JUG1_START = (np.array([-0.44, -0.37]), np.array([-0.38, -0.33]))     # x, y ranges: right front, clear of the
                                                                    # right hand's path to the glass (swirl)
JUG2_START = (np.array([0.152, -0.30]), np.array([0.232, -0.24]))     # mirror image of jug 1's area (torso centre)
JUG2_X_MAX = 0.220                  # beyond ~22.2 cm the red jug stood inside the resting left hand (Q_READY_L) and fell
                                    # in the settle: 12 of 100 test setups (6 Nov); spots beyond are mirrored back inside
R_YAW, R_TILT = 0.6, 115.0          # right pour: palm heading, tilt (IK scan: worst keyframe error 10-15 mm)
L_BETA, L_TILT = 0.6, 115.0         # left pour: palm normal (-cos b, sin b, 0), tilt (IK scan: 8-11 mm)
POUR_Z = TABLE_Z + 0.19             # grasp-site height while pouring: the tipped jug's lip clears the 12 cm rim by 5 mm
B_TRACK = os.environ.get("DRINKS_B_TRACK", "0") == "1"          # left pour: joint-bias tracking (left_tilt_tracked)
# left pour, new pose (pibsim.left_pour, tools/make_left_pour.py): the hand turned about the jug's own axis so that every
# joint keeps >= 6 deg from its limits (9.4 at the glass's centre spot) from 45 deg of tilt to the full 114, the lip on
# the old pour's path (the pose above: 0 deg, so with v2's offsets no correction could act and the drink missed the
# glass); the carry tips the jug to 45 deg, the hand error is corrected there and at 60 deg (joint bias, as the right
# pour), then the flow; on placing, the hand turns the jug upright as far as it reaches. On in the v2 modes
# (DRINKS_B_POSE=1 / 0)
B_POSE = os.environ.get("DRINKS_B_POSE", "1" if PC.POUR_TRACK else "0") == "1"
# right pour, the same (pibsim.right_pour, tools/make_right_pour.py; 10 Nov): its planned pose also had 0 deg of margin
A_POSE = os.environ.get("DRINKS_A_POSE", "1" if PC.POUR_TRACK else "0") == "1"
# swirl option: line the glass up over its spot before setting it down (teacher_C, DRINKS_C_PLACE=1). Off: on the 20
# development setups at the v2 worst corner it made things worse (11 -> 8 of 20; the glass still ended 3-9 cm away)
C_PLACE = os.environ.get("DRINKS_C_PLACE", "0") == "1"
# swirl: palm lined up in position and orientation before the grip closes (teacher_C, joint bias from the 6D error);
# on in the v2 modes (DRINKS_C_GRIP=1 / 0)
C_GRIP = os.environ.get("DRINKS_C_GRIP", "1" if PC.POUR_TRACK else "0") == "1"
C_PLACE_CAP = 0.06
POUR_CAP = float(os.environ.get("DRINKS_POUR_CAP", "0"))   # left pour: hand correction at the pour pose (off: with it
# the corrected pose left the arm's reach at the worst corner, 3/4 against 4/4 without on development setups)
N_DRINK = (25, 41)                  # beads per jug (rng.integers bounds)
NB_MAX = 40
BEAD_MASS = 0.002                   # 2 ml per bead: with 4 g beads the full glass (450 g) slid out of the
                                    # power grip when lifted; at 2 g (290 g) it is held
SW_YAW, SW_DEPTH, SW_LIFT, SW_R, SW_TURNS, SW_PERIOD = 0.2, 0.0, 0.03, 0.02, 3, 1.1   # commanded lift 3 cm: the
                                    # loaded arm sags and the glass slips, it comes up about 1 cm
SW_HIGH_Z = TABLE_Z + 0.24          # (DRINKS_C_HIGH=1) the swirl's way to the glass and back over the blue jug: the
                                    # ready hand sits 13.5 cm up behind it (the jug is 16 cm tall), and the straight
                                    # reach from there knocked it over in every teacher and network run (6 Nov)
HEAD_TILT = math.radians(40.0)
HEAD_TURN = {"A": math.radians(25.0), "B": math.radians(-25.0), "C": 0.0}
TIME_S = {"A": 26.0, "B": 26.0, "C": 20.0}       # policy time budgets (teachers: up to 24, 21, 17 s)
MARKERS = {"A": ["marker_r", "marker_rs"], "B": ["marker_l", "marker_ls"], "C": ["marker_r", "marker_rs"]}
OBS = {"A": 34, "B": 34, "C": 31}
ACT = 7
RED = "0.86 0.16 0.22 1"
# marker on the left palm's side the head camera sees in the left side grasp (the counterpart of marker_rs)
MARKER_LS = dict(pos=[-0.02516, -0.0195, 0.01853], quat=[0.68899, 0.69029, -0.2209, 0.0])   # ray cast from
# the head camera onto the left palm in the side grasp of jug 2 (the patch nearest the centre of what it sees)


def patch_pour():
    """pibsim.pour's module constants for this scene: the tumbler, 4 g beads, the right pour's heading/tilt/height."""
    P.GLASS_R, P.GLASS_H, P.GLASS_WALL = GLASS_R, GLASS_H, GLASS_WALL
    P.BEAD_MASS = BEAD_MASS
    PC.BEAD_MASS = BEAD_MASS
    P.POUR_YAW, P.POUR_TILT = R_YAW, math.radians(R_TILT)
    P._n = (math.cos(R_YAW), math.sin(R_YAW))
    P._reach = (P.JUG_H - 0.075) * math.sin(P.POUR_TILT) + 0.016
    P.POUR_SITE = (0.0, 0.0, POUR_Z)


patch_pour()


# ------------------------------------------------------------------------------------------------------------- scene
def _jug_xml(name, xy, rgba):
    wall = 'contype="1" conaffinity="3" friction="1.2 0.02 0.002" condim="4" solref="0.004 1" mass="0.003"'
    return f"""
    <body name="{name}" pos="{xy[0]} {xy[1]} {TABLE_Z + 0.001}">
      <freejoint name="{name}_free"/>
      <geom name="{name}_bottom" type="cylinder" size="{P.JUG_R} 0.0025" pos="0 0 0.0025" rgba="{rgba}" {wall}/>
        {P._ring(name, P.JUG_R, P.JUG_H, P.JUG_WALL, 18, 0.0, rgba, wall)}
      <geom name="{name}_grip" type="cylinder" size="{P.JUG_R} {P.JUG_H / 2}" pos="0 0 {P.JUG_H / 2}" rgba="0 0 0 0" contype="0" conaffinity="0" mass="0.02"/>
    </body>"""


def _beads_xml(prefix, n, rgba, y):
    return "\n    ".join(
        f'<body name="{prefix}{k}" pos="{2.0 + 0.03 * k:.3f} {y} 0.006"><freejoint/>'
        f'<geom type="sphere" size="{P.BEAD_R}" mass="{BEAD_MASS}" rgba="{rgba}" contype="1" conaffinity="3" '
        f'friction="0.25 0.005 0.0001" condim="3" solref="0.004 1"/></body>' for k in range(n))


def build_scene(name, visual=False):
    """Standard pour scene (jug 1, glass, blue beads) plus jug 2 with red beads, the home coaster of jug 1, the glass on
    a free joint with grippy walls, and marker_ls on the left palm."""
    patch_pour()
    path = P.build_pour_scene(name=name, jug_xy=(-0.34, -0.27), n_beads=NB_MAX, visual=visual, glass_xy=GLASS_C,
                              bead_friction=0.25, noslip=0)
    xml = open(path).read()
    tag = f'<body name="glass" pos="{GLASS_C[0]} {GLASS_C[1]} {TABLE_Z}">'
    assert tag in xml
    xml = xml.replace(tag, f'<body name="glass" pos="{GLASS_C[0]} {GLASS_C[1]} {TABLE_Z + 0.0005}">\n'
                           f'      <freejoint name="glass_free"/>', 1)
    xml = xml.replace('contype="1" conaffinity="3" friction="0.6 0.01 0.001" condim="3"',
                      f'contype="1" conaffinity="3" friction="{GLASS_FRICTION} 0.02 0.002" condim="4" solref="0.004 1"')
    extra = _jug_xml("jug2", (0.19, -0.27), "0.95 0.86 0.78 0.5") + "\n    " + _beads_xml("rbead", NB_MAX, RED, 2.3)
    xml = xml.replace("  </worldbody>", extra + "\n  </worldbody>", 1)
    # marker on the side of the left palm (camera sees it in the side grasp of jug 2)
    t = '<body name="marker_l" '
    i = xml.find(t)
    assert i > 0
    j = xml.find("</body>", i) + len("</body>")
    x, y, z = MARKER_LS["pos"]
    w, a, b, c = MARKER_LS["quat"]
    xml = xml[:j] + (f'<body name="marker_ls" pos="{x} {y} {z}" quat="{w} {a} {b} {c}"><geom name="marker_ls" '
                     f'type="box" size="0.012 0.012 0.0015" rgba="0.15 0.85 0.35 1" contype="0" conaffinity="0" '
                     f'mass="0.0001"/></body>') + xml[j:]
    out = os.path.join(MODEL_DIR, name)
    open(out, "w").write(xml)
    return out


# ---------------------------------------------------------------------------------------------------- left power grip
class BimanualPower:
    """pibsim.bimanual.Bimanual with the left hand on the power schedule (jug grip, mirrored right hand)."""

    @staticmethod
    def targets(s):
        from .bimanual import FINGERS_L, THUMB_L
        from .robot import FINGER_SPAN, HAND_CLOSED, HAND_OPEN, THUMB_SPAN
        ramp = lambda span: min(1.0, max(0.0, (s - span[0]) / (span[1] - span[0])))
        sf, st = ramp(FINGER_SPAN), ramp(THUMB_SPAN)
        o, c = HAND_OPEN, HAND_CLOSED
        tg = {f: o["fingers"] + sf * (c["fingers"] - o["fingers"]) for f in FINGERS_L}
        tg[THUMB_L[0]] = -(o["thumb_opp"] + st * (c["thumb_opp"] - o["thumb_opp"]))
        tg[THUMB_L[1]] = o["thumb_str"] + st * (c["thumb_str"] - o["thumb_str"])
        return tg


def make_bimanual(sim):
    from . import bimanual as B
    bi = B.Bimanual(sim)
    # left hand on the power schedule: swap the module function the class calls
    B_targets = BimanualPower.targets

    def tick(q_r, h_r, q_l, h_l, _bi=bi):
        s = _bi.sim
        _bi.q_l, _bi.hand_l = np.array(q_l, float), float(h_l)
        q_exec = _bi.q_l if _bi.action_noise_l is None else _bi.q_l + _bi.action_noise_l()
        if _bi.speed_l is not None and _bi.q_cmd_prev_l is not None:
            step = _bi.speed_l * s.dt_ctrl
            q_exec = _bi.q_cmd_prev_l + np.clip(q_exec - _bi.q_cmd_prev_l, -step, step)
        _bi.q_cmd_prev_l = np.array(q_exec, float)
        if _bi.imp_l is not None:
            q_exec = _bi._imperfect_left(q_exec)
        s.set_arm_ctrl(q_exec, "left")
        for mo, v in B_targets(_bi.hand_l).items():
            s.d.ctrl[s.act[mo]] = v
        s._tick(q_r, h_r)

    def teleport_left(q_l, hand=0.0, _bi=bi):
        s = _bi.sim
        for a, v in zip(_bi.qadr_l, q_l):
            s.d.qpos[a] = v
        for mo, v in B_targets(hand).items():
            s.d.qpos[s.qadr[_bi._hand_l_jn[mo]]] = v
            s.d.ctrl[s.act[mo]] = v
        m = s.m
        for e in range(m.neq):
            j1, j2 = m.eq_obj1id[e], m.eq_obj2id[e]
            s.d.qpos[m.jnt_qposadr[j1]] = m.eq_data[e, 1] * s.d.qpos[m.jnt_qposadr[j2]]
        s.set_arm_ctrl(q_l, "left")
        _bi.q_l, _bi.hand_l = np.array(q_l, float), hand
        _bi.q_cmd_prev_l = np.array(q_l, float)
        _bi.reset_imperfections_left(q_l)
        mujoco.mj_forward(s.m, s.d)

    bi.tick, bi.teleport_left = tick, teleport_left
    return bi


# ------------------------------------------------------------------------------------------------------------ objects
def body_ids(m, prefix):
    return [i for i in range(m.nbody) if m.body(i).name.startswith(prefix) and m.body(i).name[len(prefix):].isdigit()]


def _set_free(sim, body, xyz, quat=(1.0, 0.0, 0.0, 0.0)):
    m, d = sim.m, sim.d
    j = m.body_jntadr[m.body(body).id] if isinstance(body, str) else m.body_jntadr[body]
    a, v = m.jnt_qposadr[j], m.jnt_dofadr[j]
    d.qpos[a:a + 3] = xyz
    d.qpos[a + 3:a + 7] = quat
    d.qvel[v:v + 6] = 0.0


def _grid(n, r_in, z0):
    """n bead centres in loose layers inside a container of inner radius r_in whose floor is at z0."""
    out, layer = [], 0
    rr = r_in - P.BEAD_R - 0.001
    while len(out) < n:
        z = z0 + P.BEAD_R + 0.001 + layer * 2.1 * P.BEAD_R
        pts = [(0.0, 0.0)] + [(f * rr * math.cos(t), f * rr * math.sin(t)) for f, k in ((0.5, 5), (1.0, 10))
                              for t in np.linspace(0, 2 * math.pi, k, endpoint=False) + layer * 0.3]
        for p in pts:
            if len(out) < n:
                out.append((p[0], p[1], z))
        layer += 1
    return out


def fill(sim, ids, where, xy):
    """Put beads `ids` into the jug ("jug") or the glass ("glass") standing at xy."""
    if where == "jug":
        r_in, z0 = P.JUG_R - P.JUG_WALL, TABLE_Z + 0.001 + 0.005
    else:
        r_in, z0 = GLASS_R - GLASS_WALL, TABLE_Z + 0.0005 + 0.006
    for i, (x, y, z) in zip(ids, _grid(len(ids), r_in, z0)):
        _set_free(sim, i, (xy[0] + x, xy[1] + y, z))


def park(sim, ids, y):
    for k, i in enumerate(ids):
        _set_free(sim, i, (2.0 + 0.03 * k, y, 0.006))


def drink_stats(sim, ids, jug="jug"):
    """(in its jug, in the glass, elsewhere) for beads `ids`."""
    m, d = sim.m, sim.d
    if len(ids) == 0:
        return 0, 0, 0
    p = d.xpos[ids]
    jb, gb = m.body(jug).id, m.body("glass").id
    loc = (p - d.xpos[jb]) @ d.xmat[jb].reshape(3, 3)
    in_jug = (np.hypot(loc[:, 0], loc[:, 1]) < P.JUG_R) & (loc[:, 2] > -0.002) & (loc[:, 2] < P.JUG_H)
    lg = (p - d.xpos[gb]) @ d.xmat[gb].reshape(3, 3)
    in_glass = ~in_jug & (np.hypot(lg[:, 0], lg[:, 1]) < GLASS_R) & (lg[:, 2] > -0.002) & (lg[:, 2] < GLASS_H + 0.01)
    return int(in_jug.sum()), int(in_glass.sum()), int(len(ids) - in_jug.sum() - in_glass.sum())


def frac_in(sim, ids, jug):
    a, b, _ = drink_stats(sim, ids, jug)
    n = max(1, len(ids))
    return a / n, b / n


# ------------------------------------------------------------------------------------------------------------- setup
def sample_layout(rng):
    """Every spot of one setup, in a fixed order. A red-jug spot beyond JUG2_X_MAX is mirrored back inside it (same
    draws, so every other setup stays as it was)."""
    jug1 = rng.uniform(*JUG1_START)
    jug2 = rng.uniform(*JUG2_START)
    if jug2[0] > JUG2_X_MAX:
        jug2[0] = 2 * JUG2_X_MAX - jug2[0]
    return dict(jug1=jug1, jug2=jug2,
                glass=np.array(GLASS_C) + rng.uniform(-GLASS_SPREAD, GLASS_SPREAD, 2),
                n_blue=int(rng.integers(*N_DRINK)), n_red=int(rng.integers(*N_DRINK)),
                friction=float(rng.uniform(0.15, 0.35)))


def set_solver(m, stage):
    """Newton (MuJoCo's default) for the pours. The swirl holds up to 80 beads touching each other in the glass in the
    hand, and Newton's factorisation ran it 8x slower than real time: there conjugate gradient with 300 iterations and
    a 1e-10 tolerance, 3x faster with the same outcome (same setups, notes). CG at its default 100 iterations / 1e-8
    did not converge: the glass crept over the table by itself and the jug slipped in the hand."""
    if stage == "C":
        m.opt.solver, m.opt.iterations, m.opt.tolerance = mujoco.mjtSolver.mjSOL_CG, 300, 1e-10
    else:
        m.opt.solver, m.opt.iterations, m.opt.tolerance = mujoco.mjtSolver.mjSOL_NEWTON, 100, 1e-8


def setup_stage(sim, bi, stage, L, settle=0.5):
    """Objects for the start of stage A, B or C (what the earlier stages leave behind, done by the teacher)."""
    from .skills import Q_READY_L, Q_READY_R
    m, d = sim.m, sim.d
    set_solver(m, stage)
    mujoco.mj_resetData(m, d)
    blue, red = body_ids(m, "bead"), body_ids(m, "rbead")
    for i in blue + red:
        for g in range(m.body_geomadr[i], m.body_geomadr[i] + m.body_geomnum[i]):
            m.geom_friction[g, 0] = L["friction"]
    jug1 = L["jug1"]
    _set_free(sim, "jug", (jug1[0], jug1[1], TABLE_Z + 0.001))
    _set_free(sim, "jug2", (L["jug2"][0], L["jug2"][1], TABLE_Z + 0.001))
    _set_free(sim, "glass", (L["glass"][0], L["glass"][1], TABLE_Z + 0.0005))
    nb, nr = L["n_blue"], L["n_red"]
    use_b, use_r = blue[:nb], red[:nr]
    park(sim, blue[nb:], 2.0)
    park(sim, red[nr:], 2.3)
    if stage == "A":
        fill(sim, use_b, "jug", jug1)
        park(sim, use_r, 2.3)            # jug 2 waits (its drink is not touched in this step)
    elif stage == "chain":               # all three steps in a row (tools/eval_drinks_chain.py)
        fill(sim, use_b, "jug", jug1)
        fill(sim, use_r, "jug", L["jug2"])
    elif stage == "B":
        fill(sim, use_b, "glass", L["glass"])
        fill(sim, use_r, "jug", L["jug2"])
    else:
        fill(sim, use_b + use_r, "glass", L["glass"])
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    bi.teleport_left(Q_READY_L, 0.0)
    sim.yaw = 0.0
    sim.bead_ids = np.array(use_b)
    sim.red_ids = np.array(use_r)
    sim.jug_home = np.asarray(L["jug1"] if stage in ("A", "chain") else L["jug2"], float).copy()
    mujoco.mj_forward(m, d)
    bi.hold(settle)
    sim.reset_imperfections(sim.q_arm)
    bi.reset_imperfections_left(bi.q_l)


def attach_camera(sim, rng, stage, params=None):
    from .oak import OakDLite
    targets = ["jug", "jug2", "glass", "marker_r", "marker_rs", "marker_l", "marker_ls"]
    cam = OakDLite(sim, rng, params, targets=targets, turn=HEAD_TURN[stage], tilt=HEAD_TILT)
    jug_box = (np.array([0, 0, P.JUG_H / 2]), np.array([P.JUG_R, P.JUG_R, P.JUG_H / 2]))
    cam.box_override = {"jug": jug_box, "jug2": jug_box,
                        "glass": (np.array([0, 0, GLASS_H / 2]), np.array([GLASS_R, GLASS_R, GLASS_H / 2]))}
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    cam.watch = [{"A": "jug", "B": "jug2", "C": "glass"}[stage]] + MARKERS[stage]
    return cam


def look(cam, stage):
    """Planner snapshot with the arms at rest: (object to handle, glass, its home = where it stands) as the camera
    sees them."""
    obj = {"A": "jug", "B": "jug2", "C": "glass"}[stage]
    names = [obj] + (["glass"] if stage in ("A", "B") else [])
    got = cam.look(names, 5)
    r = GLASS_R if obj == "glass" else P.JUG_R
    o = None if got[obj] is None else PC.axis_estimate(cam, got[obj], r)
    g = o if stage == "C" else (None if got["glass"] is None else PC.axis_estimate(cam, got["glass"], GLASS_R))
    return o, g, o


# ------------------------------------------------------------------------------------------------------ observations
_LOAD = {}


def servo_load_left(sim, bi):
    """Left-arm servos' load readings, as pibsim.realism.servo_load (own noise stream and one-tick delay)."""
    from .realism import LOAD_NOISE
    from .robot import LEFT_ARM_MOTORS
    from .servo_profiles import JOINTS, MOTORS, PROFILES
    if not hasattr(sim, "_load_last_l"):
        sim._stall_l = np.array([MOTORS[PROFILES["advanced"][j]]["stall"] for j in JOINTS])
        sim._load_rng_l = np.random.default_rng(int(getattr(sim, "load_seed", 0)) + 1)
        sim._load_last_l = np.zeros(6)
    f = np.array([sim.d.actuator_force[sim.act[mo]] for mo in LEFT_ARM_MOTORS])
    now = np.clip(f / sim._stall_l, -1, 1) + sim._load_rng_l.normal(0, LOAD_NOISE, 6)
    now = np.round(now * 1000) / 1000
    out, sim._load_last_l = sim._load_last_l, now
    return out


def servo_current_left(sim, bi):
    """Left-arm servos' current readings (A), as pibsim.realism.servo_current (own random stream)."""
    from .realism import current_reading
    from .robot import LEFT_ARM_MOTORS
    return current_reading(sim, "l", LEFT_ARM_MOTORS, float(getattr(bi, "read_drop_l", 0.0)), 1001)


def servo_effort_left(sim, bi):
    from .realism import EFFORT
    return servo_current_left(sim, bi) if EFFORT == "current" else servo_load_left(sim, bi)


def observe(sim, bi, cam, stage, glass_est, home_est):
    """A: pibsim.pour_cam.observe (34). B: the same for the left arm and jug 2 (34). C: right arm, glass (31).
    The last six numbers are the working arm's servo effort: loads (older modes) or currents (servo model v2)."""
    from .realism import q_read_noisy, servo_effort
    g = np.zeros(3) if glass_est is None else np.asarray(glass_est, float)
    h = np.zeros(3) if home_est is None else np.asarray(home_est, float)
    if stage == "A":
        return PC.observe(sim, cam, glass_est, home_est)
    if stage == "B":
        e, a, v = cam.estimate("jug2")
        if v:
            e = PC.axis_estimate(cam, e, P.JUG_R)
        parts = [bi.q_read_left(), [bi.hand_l], e, [a, v], g, h]
        for mk in MARKERS["B"]:
            em, am, vm = cam.estimate(mk)
            parts += [em, [am, vm]]
        parts.append(servo_effort_left(sim, bi))
        return np.concatenate(parts).astype(np.float32)
    e, a, v = cam.estimate("glass")
    if v:
        e = PC.axis_estimate(cam, e, GLASS_R)
    parts = [q_read_noisy(sim), [sim.hand_state], e, [a, v], h]
    for mk in MARKERS["C"]:
        em, am, vm = cam.estimate(mk)
        parts += [em, [am, vm]]
    parts.append(servo_effort(sim))
    return np.concatenate(parts).astype(np.float32)


# ------------------------------------------------------------------------------------------------- hand estimates
def left_site_true(sim, bi=None):
    return sim.d.site_xpos[sim.ikl.site].copy()


def left_site_from_markers(sim, bi, names=("marker_ls", "marker_l")):
    """Left grasp site from the camera's estimate of a left-hand marker plus the CAD offset, turned by the left
    hand's orientation from its joint readings (as pibsim.transfer.site_from_marker for the right hand)."""
    cam = getattr(sim, "cam", None)
    m, d = sim.m, sim.d
    for name in names:
        if cam is None or name not in cam.half:
            continue
        est, age, valid = cam.estimate(name)
        if not valid or age > 0.3:
            continue
        cache = sim.__dict__.setdefault("_mk_in_site_l", {})
        if name not in cache:
            Rs = d.site_xmat[sim.ikl.site].reshape(3, 3)
            cache[name] = Rs.T @ (d.xpos[m.body(name).id] - d.site_xpos[sim.ikl.site])
        _, R_fk = sim.ikl.fk(bi.q_read_left(), d.qpos.copy())
        return np.asarray(est, float) - R_fk @ cache[name]
    return None


# --------------------------------------------------------------------------------------------------- left helpers
def left_axes(n, tilt=0.0):
    from .robot import UP
    n = np.array([n[0], n[1], 0.0])
    n /= np.linalg.norm(n)
    f = np.cross(UP, n)
    return [(2, f, 1.0), (-2, P._rot(f, tilt) @ n, 1.0)]


def nl_of(beta):
    return np.array([-math.cos(beta), math.sin(beta), 0.0])


def ik_left(sim, pos, ax, q_ref, tries=6, seed=0):
    """Left IK solution near q_ref (warm start and a few perturbed starts; position error, then closeness)."""
    rng = np.random.default_rng(seed)
    ik = sim.ikl
    best = None
    for k in range(tries + 1):
        q0 = q_ref if k == 0 else np.clip(q_ref + rng.normal(0, 0.5, 6), ik.lo, ik.hi)
        q, ok, ep, er = ik.solve(np.asarray(pos, float), ax, q0=q0, qbase=sim.d.qpos.copy(), restarts=0, iters=200)
        score = ep + 0.05 * er + 0.01 * np.linalg.norm(q - q_ref)
        if best is None or score < best[0]:
            best = (score, q, ep)
    return best[1], best[2]


class Left:
    """Left-arm motions of a teacher: joint-space moves between IK poses, gravity feed-forward on every command;
    self.q is the planner's (uncorrected) pose."""

    def __init__(self, sim, bi, ff=True):
        self.sim, self.bi, self.ff = sim, bi, ff
        self.q = np.array(bi.q_l, float)

    def cmd(self, q):
        return self.bi.gravity_ff_left(q) if self.ff else np.asarray(q, float)

    def play(self, qs, times, h=None):
        sim, bi = self.sim, self.bi
        qs = [self.q] + [np.asarray(q, float) for q in qs]
        T = np.concatenate([[0.0], np.cumsum(times)])
        n = max(1, int(round(T[-1] / sim.dt_ctrl)))
        h0 = bi.hand_l
        cmds = [self.cmd(q) for q in qs]
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            tt = u * T[-1]
            k = min(len(times) - 1, int(np.searchsorted(T, tt, side="right") - 1))
            a = (tt - T[k]) / max(1e-9, T[k + 1] - T[k])
            hl = h0 if h is None else h[0] + (h[1] - h[0]) * i / n
            bi.tick(sim.q_arm, sim.hand_state, cmds[k] + a * (cmds[k + 1] - cmds[k]), hl)
        self.q = qs[-1]

    def to(self, pos, n, tilt=0.0, T=0.6, tries=3):
        """Joint-space move to an IK pose (for long moves through free space)."""
        q, ep = ik_left(self.sim, pos, left_axes(n, tilt), self.q, tries=tries)
        self.play([q], [T])
        return ep

    def line(self, pos, n, T=0.6, tilt=0.0, axes=None):
        """Straight-line move of the grasp site (IK every tick, warm start), as Pib.move_to does for the right arm:
        near the jug a joint-space move can swing the hand into it. axes: orientation targets other than
        left_axes(n, tilt)."""
        sim, bi = self.sim, self.bi
        p0, _ = sim.ikl.fk(self.q, sim.d.qpos.copy())
        steps = max(1, int(round(T / sim.dt_ctrl)))
        q, worst = self.q.copy(), 0.0
        ax = left_axes(n, tilt) if axes is None else axes
        for i in range(1, steps + 1):
            u = i / steps
            u = u * u * (3 - 2 * u)
            q, ok, ep, er = sim.ikl.solve(p0 + u * (np.asarray(pos) - p0), ax, q0=q, qbase=sim.d.qpos.copy(),
                                          restarts=0, iters=80)
            worst = max(worst, ep)
            bi.tick(sim.q_arm, sim.hand_state, self.cmd(q), bi.hand_l)
        self.q = q
        return worst

    def hand(self, h1, T):
        self.play([self.q], [T], h=(self.bi.hand_l, h1))

    def hold(self, T):
        self.play([self.q], [T])


def left_tilt_tracked(L, site, nb, tilts_deg, times, site_now, n_corr, gain=0.8, lam=0.01,
                      max_bias=math.radians(6.0), check_deg=60.0, q_noms=None):
    """pibsim.pour_cam._tilt_tracked for the left pour: the hand error seen at the pour spot becomes a joint bias
    (damped pseudo-inverse of the left arm's position Jacobian), corrected at the first keyframe (upright over the
    glass; the new pose: tipped 45 deg) and again tipped to check_deg (before anything flows), then the tilt and the
    pour run smoothly with it. q_noms: the keyframes given (pibsim.left_pour), each corrected toward its own grasp site;
    else IK at site with the palm along nb. Returns the keyframes as played (the tilt back reverses them)."""
    sim, bi = L.sim, L.bi
    dbg = getattr(sim, "dbg", None)
    if q_noms is None:
        q_noms, q = [], np.array(L.q, float)
        for tl in tilts_deg:
            q, _ = ik_left(sim, site, left_axes(nb, math.radians(tl)), q, tries=6)
            q_noms.append(q.copy())
        sites = [np.asarray(site, float)] * len(q_noms)
    else:
        q_noms = [np.array(q, float) for q in q_noms]
        sites = [sim.ikl.fk(q, sim.d.qpos.copy())[0] for q in q_noms]
    bias = np.zeros(6)

    def clip(q):
        return np.clip(q, sim.ikl.lo, sim.ikl.hi)

    def correct(k, n):
        nonlocal bias
        for _ in range(n):
            L.hold(0.2)
            q_cmd = clip(q_noms[k] + bias)
            now = site_now(sim, bi)
            if now is None:
                return
            e = sites[k] - now
            if dbg is not None:
                dbg.append(dict(tilt=round(float(tilts_deg[k]), 1), err_mm=[round(float(-v) * 1000, 1) for v in e],
                                bias_deg=[round(float(v), 2) for v in np.degrees(bias)]))
            if np.linalg.norm(e) < 0.003:
                return
            J = PC.jac_pos(sim.ikl, q_cmd, sim.d.qpos.copy())
            bias = np.clip(bias + gain * PC.bias_step(J, e, lam), -max_bias, max_bias)
            L.play([clip(q_noms[k] + bias)], [0.3])

    correct(0, n_corr)                           # at the first keyframe (upright over the glass, or tipped 45 deg)
    sim.events.append((sim.t, "pour"))
    kc = int(np.argmin([abs(t - check_deg) for t in tilts_deg]))
    L.play([clip(q + bias) for q in q_noms[1:kc + 1]], list(times[:kc]))
    correct(kc, 2)                               # tipped, nothing flowing yet
    qs = [np.array(L.q, float) if k == kc else clip(q + bias) for k, q in enumerate(q_noms)]
    L.play(qs[kc + 1:], list(times[kc:]))
    return qs


def left_correct(L, target, n, site_now, k=4, settle=0.2, tol=0.003, cap=0.03, corr0=None, axes=None):
    """pibsim.pour_cam._correct for the left arm (axes: orientation targets for the moves, as Left.line)."""
    c0 = np.zeros(3) if corr0 is None else np.array(corr0, float)
    corr = c0.copy()
    for _ in range(k):
        L.hold(settle)
        now = site_now(L.sim, L.bi)
        if now is None:
            break
        e = np.asarray(target) - now
        if np.linalg.norm(e) < tol:
            break
        new = corr + e
        if np.linalg.norm(new - c0) > cap:
            new = c0 + (new - c0) * cap / np.linalg.norm(new - c0)
        if np.allclose(new, corr):
            break
        corr = new
        L.line(np.asarray(target) + corr, n, 0.25, axes=axes)
    return corr


def jug_correct(L, target_xy, n, jug_now, k=4, settle=0.25, tol=0.003, cap=0.04, z=None):
    """Move the hand until the held jug's axis is over target_xy: jug_now() is the jug's true axis (privileged) or
    the camera's estimate (None when it has none fresh). The hand's own position is not needed, so the arm's offsets,
    sag and where the jug sits in the hand are all corrected at once. Returns the xy correction."""
    p0, _ = L.sim.ikl.fk(L.q, L.sim.d.qpos.copy())
    corr = np.zeros(3)
    for _ in range(k):
        L.hold(settle)
        j = jug_now()
        if j is None:
            break
        e = np.zeros(3)
        e[:2] = np.asarray(target_xy)[:2] - np.asarray(j)[:2]
        if np.linalg.norm(e) < tol:
            break
        new = corr + e
        if np.linalg.norm(new) > cap:
            new = new * cap / np.linalg.norm(new)
        if np.allclose(new, corr):
            break
        corr = new
        L.line(p0 + corr, n, 0.3)
    return corr


def left_pick_beta(sim, g, up, q_ref):
    """Palm normal for the left side grasp of jug 2: the heading whose grasp and lift poses the arm reaches best."""
    best = None
    for b in (0.3, 0.45, 0.6, 0.75, 0.9):
        n = nl_of(b)
        q1, e1 = ik_left(sim, g - K.APPROACH * n + 0.8 * up, left_axes(n), q_ref, tries=4)
        q2, e2 = ik_left(sim, g, left_axes(n), q1, tries=2)
        q3, e3 = ik_left(sim, g + up, left_axes(n), q2, tries=1)
        e = max(e1, e2, e3)
        if best is None or e < best[0] - 1e-4 or (abs(e - best[0]) < 1e-4 and abs(b - L_BETA) < abs(best[1] - L_BETA)):
            best = (e, b)
    return best[1], best[0]


# ---------------------------------------------------------------------------------------------------------- teachers
def teacher_A(sim, jug_xy, glass_xy, home_xy, privileged=True):
    """Right pour: pibsim.pour_cam.teacher in this layout (tilt 115 deg at the raised pour height; in the v2 modes
    the pour pose with the hand turned about the jug, pibsim.right_pour)."""
    from .transfer import right_site_from_markers, right_site_true
    site_now = right_site_true if privileged else right_site_from_markers
    kf = None
    if A_POSE:
        from .right_pour import keyframes as kf
    return PC.teacher(sim, jug_xy, glass_xy, home_xy, site_now, privileged=privileged, tilt_deg=R_TILT,
                      fixed_hold_s=2.2, pose_keyframes=kf)


def jug2_true(sim):
    return sim.d.xpos[sim.m.body("jug2").id].copy()


def jug2_seen(sim):
    e, age, valid = sim.cam.estimate("jug2")
    if not valid or age > 0.3:
        return None
    return PC.axis_estimate(sim.cam, e, P.JUG_R)


def teacher_B(sim, bi, jug_xy, glass_xy, home_xy, privileged=True, corrections=4):
    """Left pour, the mirror image of the right one: side grasp of jug 2 with corrections (above the rim, 1.5 cm
    before and at the grasp; straight-line moves near the jug), lift, carry to the pour pose over the glass, line the
    jug up over its pour spot (true jug or the camera's estimate), tip quickly to 80 deg and slowly to 115, hold until
    empty (privileged) or for a fixed time (camera), tip back, carry back, line the jug up over its home 3 cm up, put
    it down straight, let go, lift the hand clear, back to rest."""
    from .skills import Q_READY_L
    site_now = left_site_true if privileged else left_site_from_markers
    jug_now = (lambda: jug2_true(sim)) if privileged else (lambda: jug2_seen(sim))
    Lh = Left(sim, bi)
    g = np.array([jug_xy[0], jug_xy[1], K.GRASP_Z])
    up = np.array([0.0, 0.0, 0.10])
    beta, _ = left_pick_beta(sim, g, up, Lh.q)
    n = nl_of(beta)
    sim.events.append((sim.t, "reach"))
    Lh.to(g - K.APPROACH * n + 0.8 * up, n, 0.0, 1.0)
    corr = np.zeros(3)
    if corrections:
        hi = g - K.APPROACH * n + np.array([0.0, 0.0, 0.10])
        Lh.line(hi, n, 0.4)
        corr = left_correct(Lh, hi, n, site_now, corrections, cap=0.06)
        Lh.line(g - K.APPROACH * n + corr, n, 0.6)
        if PC.STANDOFF:         # v2 option: correct again at the stand-off, at grasp height (as the right pour)
            corr = left_correct(Lh, g - K.APPROACH * n, n, site_now, corrections, corr0=corr, cap=0.04)
        near = g - PC.PICK_NEAR * n
        sim.events.append((sim.t, "approach"))
        Lh.line(near + corr, n, 0.5)
        corr = left_correct(Lh, near, n, site_now, corrections, corr0=corr)
        Lh.line(g + corr, n, 0.4)
        corr = left_correct(Lh, g, n, site_now, corrections, corr0=corr)
        Lh.hold(0.1)
    else:
        Lh.line(g - K.APPROACH * n, n, 0.5)
        Lh.line(g, n, 0.8)
    sim.events.append((sim.t, "grasp"))
    Lh.hand(1.0, 0.85)
    sim.events.append((sim.t, "lift"))
    Lh.line(g + corr + up, n, 0.8)
    q_lift = Lh.q.copy()
    c_pour, kf_err = np.zeros(3), 0.0
    if B_POSE:
        # new pose (pibsim.left_pour): keyframes from 45 to 115 deg for this glass spot, the jug tipped to 45 on the
        # way (nothing flows below ~80), corrected there and at 60 (joint bias), then quickly to 80 and slowly on
        from .left_pour import keyframes
        tilts, q_noms = keyframes(glass_xy)
        times = [0.3, 0.2, 0.2] + [2.2 / 4] * 4
        sim.events.append((sim.t, "carry"))
        Lh.play([q_noms[0]], [1.6])
        if corrections:
            qs = left_tilt_tracked(Lh, None, None, tilts, times, site_now, corrections, q_noms=q_noms)
        else:
            sim.events.append((sim.t, "pour"))
            Lh.play(q_noms[1:], times)
            qs = q_noms
    elif corrections and B_TRACK:   # option: joint-bias tracking through the tilt as the right pour (off: on
        # development setups 330000-330003 at the v2 worst corner it poured beside the glass where the plain pour did not)
        nb = nl_of(L_BETA)
        reach = (P.JUG_H - 0.075) * math.sin(math.radians(L_TILT)) + 0.016
        site = np.array([glass_xy[0] - reach * nb[0], glass_xy[1] - reach * nb[1], POUR_Z])
        q0, _ = ik_left(sim, site, left_axes(nb), q_lift, tries=10)
        sim.events.append((sim.t, "carry"))
        Lh.play([q0], [1.3])
        tilts = list(np.linspace(0.0, 80.0, 5)) + list(np.linspace(80.0, L_TILT, 5))[1:]
        qs = left_tilt_tracked(Lh, site, nb, tilts, [0.9 / 4] * 4 + [2.2 / 4] * 4, site_now, corrections)
    else:
        # pour pose: mouth over the glass (as the right pour, mirrored); line the jug up over its pour spot first
        nb = nl_of(L_BETA)
        reach = (P.JUG_H - 0.075) * math.sin(math.radians(L_TILT)) + 0.016
        site = np.array([glass_xy[0] - reach * nb[0], glass_xy[1] - reach * nb[1], POUR_Z])
        q0, _ = ik_left(sim, site, left_axes(nb), q_lift, tries=10)
        sim.events.append((sim.t, "carry"))
        Lh.play([q0], [1.3])
        tilts = list(np.linspace(0.0, 80.0, 5)) + list(np.linspace(80.0, L_TILT, 5))[1:]
        # the arm's error at the pour pose (sag with the full jug, offsets), corrected like the pick (hand position)
        c_pour = (left_correct(Lh, site, nb, site_now, corrections, cap=POUR_CAP) if corrections and POUR_CAP > 0
                  else np.zeros(3))
        site_c = site + c_pour
        qs = []
        q = Lh.q
        for tl in tilts:
            q, ep = ik_left(sim, site_c, left_axes(nb, math.radians(tl)), q, tries=6)
            qs.append(q)
            kf_err = max(kf_err, ep)
        sim.events.append((sim.t, "pour"))
        Lh.play(qs[1:], [0.9 / 4] * 4 + [2.2 / 4] * 4)
    t0 = sim.t
    if privileged:
        since = 0
        while sim.t - t0 < 3.0:
            Lh.hold(0.02)
            since = since + 1 if frac_in(sim, sim.red_ids, "jug2")[0] <= 0.02 else 0
            if sim.t - t0 > 0.3 and since >= 12:
                break
    else:
        Lh.hold(2.2)
    held = sim.t - t0
    sim.events.append((sim.t, "tilt back"))
    Lh.play(qs[::-1][1:], [0.25] * (len(qs) - 1))
    if B_POSE:   # the jug is still tipped 45 deg here: upright first, then see where it sits in the hand (tipped, its
        # base is ~5 cm sideways of the grasp site and the jug was put down 5-6 cm off its spot)
        sim.events.append((sim.t, "return"))
        Lh.play([q_lift], [0.8])
        Lh.hold(0.2)
    # back over the home spot (jug 2's own spot), 3 cm up, the jug lined up over it, then straight down
    home = np.asarray(home_xy, float)
    j_id = sim.m.body("jug2").id
    off = sim.d.xpos[j_id][:2] - sim.d.site_xpos[sim.ikl.site][:2] if privileged else np.zeros(2)
    back = np.array([home[0] - off[0], home[1] - off[1], K.GRASP_Z + 0.004])
    if not B_POSE:
        sim.events.append((sim.t, "return"))
    q_up, _ = ik_left(sim, back + up, left_axes(n), q_lift, tries=8)
    if B_POSE:
        Lh.play([q_up], [0.6])
    else:
        Lh.play([q_lift, q_up], [0.8, 0.6])
    pre = back + np.array([0.0, 0.0, 0.015])
    Lh.line(pre, n, 0.8)
    pax, lean, frac, n_out = None, 0.0, 0.0, n
    if B_POSE and privileged:
        # the jug leans in the hand after the pour (it turns in the grip while tipped: 18-24 deg toward the fingers at
        # the v2 worst corner, against 2-9 at the pick) and fell over when set down; turn the hand back by as much of
        # that lean as the arm reaches there (the wrist is the limit: all of it pinned the wrist, the hand ended 1-3
        # cm off and the retreat swept the jug over), then put the jug's base on its spot
        from .robot import UP
        Lh.hold(0.2)
        a_j = sim.d.xmat[j_id].reshape(3, 3)[:, 2].copy()
        lean = math.acos(float(np.clip(a_j @ UP, -1.0, 1.0)))
        if lean > math.radians(2.0):
            ax = np.cross(a_j, UP)
            ax /= np.linalg.norm(ax)
            f = np.cross(UP, n)
            f /= np.linalg.norm(f)
            o = sim.d.xpos[j_id] - sim.d.site_xpos[sim.ikl.site]
            for frac in (1.0, 0.8, 0.6, 0.4, 0.2, 0.0):
                if frac == 0.0:
                    break
                Rf = P._rot(ax, frac * lean)
                axes_f = [(2, Rf @ f, 1.0), (-2, Rf @ n, 1.0)]           # left_axes(n) turned by Rf
                o2 = Rf @ o                                               # the jug's base from the site, turned
                rest = math.sin((1.0 - frac) * lean) * P.JUG_R           # its low edge below the base centre
                back_f = np.array([home[0] - o2[0], home[1] - o2[1], TABLE_Z - o2[2] + 0.004 + rest])
                n_f = Rf @ n
                q_try, ok = np.array(Lh.q, float), True
                for target, tol in ((back_f + np.array([0.0, 0.0, 0.015]), 0.003), (back_f, 0.003),
                                    (back_f - K.APPROACH * n_f + np.array([0.0, 0.0, 0.01]), 0.008)):
                    q_try, _, ep, _ = sim.ikl.solve(target, axes_f, q0=q_try, qbase=sim.d.qpos.copy(), restarts=0,
                                                   iters=200)
                    if ep > tol:                                          # the retreat as reached unturned: 2-8 mm
                        ok = False
                        break
                if ok:
                    pax, back, n_out = axes_f, back_f, n_f
                    pre = back + np.array([0.0, 0.0, 0.015])
                    Lh.line(pre, n, 0.6, axes=pax)
                    break
    if not corrections:
        corr2 = np.zeros(3)
    elif privileged:
        corr2 = left_correct(Lh, pre, n, site_now, corrections, cap=PC.POUR_TRACK_CAP if B_TRACK else 0.04, axes=pax)
    else:                                         # line up the jug the camera sees with its home spot
        corr2 = jug_correct(Lh, home, n, jug_now, corrections)
    sim.events.append((sim.t, "place"))
    Lh.line(back + corr2, n, 0.5, axes=pax)
    sim.events.append((sim.t, "release"))
    Lh.hand(0.0, 0.5)
    Lh.hold(0.4)                                  # the fingers open fully before the hand moves
    sim.events.append((sim.t, "retreat"))
    Lh.line(back + corr2 - K.APPROACH * n_out + np.array([0.0, 0.0, 0.01]), n, 0.6, axes=pax)
    Lh.play([np.array(Q_READY_L)], [1.3])
    out = dict(held_s=round(float(held), 2), corr_pick_mm=round(float(np.linalg.norm(corr)) * 1000, 1),
               corr_pour_mm=round(float(np.linalg.norm(c_pour)) * 1000, 1),
               corr_place_mm=round(float(np.linalg.norm(corr2)) * 1000, 1), beta_pick=beta,
               kf_err_mm=round(kf_err * 1000, 1))
    if B_POSE:
        out["lean_place_deg"] = round(math.degrees(lean), 1)
        out["lean_fixed_frac"] = frac if pax is not None else 0.0
    return out


def teacher_C(sim, glass_xy, privileged=True, corrections=4):
    """Swirl: power grip on the glass from its right (palm heading SW_YAW), approached like the jug in the pour (from
    10 cm above the stand-off, corrections there, 1.5 cm before and at the grip), close, lift 1.5 cm, three circles of
    2 cm radius in 3.3 s, set down, let go, back to rest."""
    from .robot import yaw_normal
    from .transfer import right_site_from_markers, right_site_true
    site_now = right_site_true if privileged else right_site_from_markers
    g_id = sim.m.body("glass").id

    def glass_now(sim_):
        if privileged:
            return sim_.d.xpos[g_id].copy()
        e, age, valid = sim_.cam.estimate("glass")
        if not valid or age > 0.3:
            return None
        return PC.axis_estimate(sim_.cam, e, GLASS_R)
    th = SW_YAW
    n = yaw_normal(th)
    c = np.array([glass_xy[0], glass_xy[1], TABLE_Z + GRASP_GLASS_Z])
    up = np.array([0.0, 0.0, 0.10])
    app = K.APPROACH + (GLASS_R - P.JUG_R)
    high = os.environ.get("DRINKS_C_HIGH", "0") == "1"
    reach = c - app * n + 0.8 * up
    if high:                                  # up, over the blue jug, then down to the reach pose
        site0, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
        sim.move_to(np.array([site0[0], site0[1], SW_HIGH_Z]), 0.5, label="reach")
        sim.move_to(np.array([reach[0], reach[1], SW_HIGH_Z]), 0.8, yaw=th)
        sim.move_to(reach, 0.4)
    else:
        sim.move_to(reach, 1.0, yaw=th, label="reach")
    corr = np.zeros(3)
    grip = c - SW_DEPTH * n
    if corrections:
        hi = c - app * n + up
        sim.move_to(hi, 0.4)
        corr = PC._correct(sim, hi, site_now, corrections, cap=0.06)
        sim.move_to(c - app * n + corr, 0.6)
        if PC.STANDOFF:         # v2 option: correct again at the stand-off, at grip height (as the pours)
            corr = PC._correct(sim, c - app * n, site_now, corrections, corr0=corr, cap=0.04)
        near = grip - PC.PICK_NEAR * n
        sim.move_to(near + corr, 0.5, label="approach")
        corr = PC._correct(sim, near, site_now, corrections, corr0=corr)
        sim.move_to(grip + corr, 0.4)
        corr = PC._correct(sim, grip, site_now, corrections, corr0=corr)
        sim.hold(0.1)
    else:
        sim.move_to(c - app * n, 0.6)
        sim.move_to(grip, 0.8, label="approach")
    bias = None
    if corrections and C_GRIP and privileged:
        # servo model v2: line the palm up in position and orientation before closing. The grip's correction above
        # moves only the grasp site; with 3 deg calibration offsets in the wrist the palm stays turned, the fingers
        # close on the glass off-centre and push it (development setups 330008, 330016 at the v2 worst corner: the
        # glass slid 1 cm while the hand closed, was lifted 2-10 mm instead of 15 and dragged 6-8 cm out of the hand
        # by the swirl). Joint bias from the hand's 6D error (true pose against the planned one), damped
        # pseudo-inverse of the arm's 6D Jacobian; the lift, the swirl and the set-down keep it.
        q_plan, _, _, _ = sim.solve(grip, normal=n, q0=sim.q_arm)
        p_des, R_des = sim.ik.fk(q_plan, sim.d.qpos.copy())
        p_des = np.array(grip, float)
        bias = np.array(sim.q_arm, float) - q_plan          # the command as it is now: no jump
        for _ in range(corrections):
            sim.hold(0.2)
            e6 = PC.pose_error6(p_des, R_des, sim.d.site_xpos[sim.ik.site].copy(),
                                sim.d.site_xmat[sim.ik.site].reshape(3, 3).copy())
            if np.linalg.norm(e6[:3]) < 0.003 and np.linalg.norm(e6[3:]) < 0.1 * math.radians(1.0):
                break
            J = PC.jac6(sim.ik, q_plan + bias, sim.d.qpos.copy())
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e6)
            bias = np.clip(bias + 0.8 * dq, -math.radians(8.0), math.radians(8.0))
            P.move_joint(sim, np.clip(q_plan + bias, sim.ik.lo, sim.ik.hi), 0.3)
        corr = np.zeros(3)                                  # from here the bias carries the correction

    def go(p_target, dur, label=None):                     # straight-line move with the joint bias (if any)
        if bias is None:
            sim.move_to(p_target, dur, label=label)
            return
        if label:
            sim.events.append((sim.t, label))
        start, _ = sim.ik.fk(sim.q_arm - bias, sim.d.qpos.copy())
        k_n = max(1, int(round(dur / sim.dt_ctrl)))
        q_ = sim.q_arm - bias
        for k in range(1, k_n + 1):
            u = k / k_n
            u = u * u * (3 - 2 * u)
            q_, _, _, _ = sim.solve(start + u * (np.asarray(p_target) - start), normal=n, q0=q_)
            sim._tick(np.clip(q_ + bias, sim.ik.lo, sim.ik.hi), sim.hand_state)

    sim.hand_to(1.0, 0.85, label="grasp")
    base = grip + corr + np.array([0.0, 0.0, SW_LIFT])
    go(base, 0.5, label="lift")
    sim.events.append((sim.t, "swirl"))
    steps = int(SW_TURNS * SW_PERIOD / sim.dt_ctrl)
    q = sim.q_arm if bias is None else sim.q_arm - bias
    worst = 0.0
    for i in range(1, steps + 1):
        a = 2 * math.pi * i * sim.dt_ctrl / SW_PERIOD
        ramp = min(1.0, i / 25.0, (steps - i) / 25.0)
        p = base + ramp * SW_R * np.array([math.cos(a), math.sin(a), 0.0])
        q, ok, ep, er = sim.solve(p, normal=n, q0=q)
        worst = max(worst, ep)
        sim._tick(q if bias is None else np.clip(q + bias, sim.ik.lo, sim.ik.hi), sim.hand_state)
    c_set = np.zeros(3)
    if corrections and C_PLACE:
        # servo model v2: line the glass up over its own spot before setting it down. The hand error changes over the
        # swirl's circle (3 deg offsets) and the glass can turn in the grip, so the grip's correction no longer
        # holds there (development setups 330000-330019 at the v2 worst corner: the glass was set down 39-83 mm
        # from its spot in 7 of 20). Privileged: where the glass is; camera: its estimate.
        sim.move_to(base + c_set, 0.4)
        for _ in range(corrections):
            sim.hold(0.2)
            now = glass_now(sim)
            if now is None:
                break
            e = np.array([c[0] - now[0], c[1] - now[1], 0.0])
            if np.linalg.norm(e) < 0.003:
                break
            new = c_set + e
            if np.linalg.norm(new) > C_PLACE_CAP:
                new = new * C_PLACE_CAP / np.linalg.norm(new)
            if np.allclose(new, c_set):
                break
            c_set = new
            sim.move_to(base + c_set, 0.25)
    go(grip + corr + c_set + np.array([0, 0, 0.002]), 0.6, label="set down")
    sim.hand_to(0.0, 0.5, label="release")
    sim.hold(0.3)
    go(grip + corr + c_set - app * n + np.array([0, 0, 0.01]), 0.6, label="back")
    if bias is not None:                          # clear of the glass: back to the plain arm model, smoothly
        P.move_joint(sim, np.clip(sim.q_arm - bias, sim.ik.lo, sim.ik.hi), 0.4)
    if high:                                  # back over the blue jug, then down to rest
        back = grip + corr + c_set - app * n
        sim.move_to(np.array([back[0], back[1], SW_HIGH_Z]), 0.4)
        sim.move_to(np.array([K.READY_POS[0], K.READY_POS[1], SW_HIGH_Z]), 0.8, yaw=0.0)
        sim.move_to(K.READY_POS, 0.5, label="ready")
    else:
        sim.move_to(K.READY_POS, 1.3, yaw=0.0, label="ready")
    return dict(corr_mm=round(float(np.linalg.norm(corr)) * 1000, 1), swirl_ik_mm=round(worst * 1000, 1))


# ---------------------------------------------------------------------------------------------------------- outcomes
class Tracker:
    """Glass height and swirl extent over an episode (on_tick hook)."""

    def __init__(self, sim):
        self.sim = sim
        gb = sim.m.body("glass").id
        self.gb = gb
        self.z0 = float(sim.d.xpos[gb][2])
        self.xy0 = sim.d.xpos[gb][:2].copy()
        self.lift = 0.0
        self.xy_lift = None
        self.ext = 0.0
        self.min_up = 1.0
        prev = sim.on_tick

        def on_tick():
            p = sim.d.xpos[gb]
            dz = float(p[2] - self.z0)
            self.lift = max(self.lift, dz)
            if dz > 0.004:
                if self.xy_lift is None:
                    self.xy_lift = p[:2].copy()
                self.ext = max(self.ext, float(np.linalg.norm(p[:2] - self.xy_lift)))
            self.min_up = min(self.min_up, float(sim.d.xmat[gb].reshape(3, 3)[2, 2]))
            if prev is not None:
                prev()
        sim.on_tick = on_tick


def outcome(sim, stage, L, tracker=None):
    m, d = sim.m, sim.d
    gb = m.body("glass").id
    g_up = float(d.xmat[gb].reshape(3, 3)[2, 2])
    g_moved = float(np.linalg.norm(d.xpos[gb][:2] - L["glass"]))
    res = dict(glass_up=round(g_up, 3), glass_moved_mm=round(g_moved * 1000, 1))
    # the jugs this step does not handle: still up? (reported, not part of success; 6 Nov: the swirl's reach knocked
    # the blue jug over in every run, and no step's test looked)
    others = {"A": ("jug2",), "B": ("jug",), "C": ("jug", "jug2")}.get(stage, ())
    res["others_up"] = {o: round(float(d.xmat[m.body(o).id].reshape(3, 3)[2, 2]), 3) for o in others}
    if stage in ("A", "B"):
        jug, ids, home = ("jug", sim.bead_ids, L["jug1"]) if stage == "A" else ("jug2", sim.red_ids, L["jug2"])
        n_j, n_g, n_s = drink_stats(sim, ids, jug)
        jb = m.body(jug).id
        back = float(np.linalg.norm(d.xpos[jb][:2] - np.asarray(home)))
        up = float(d.xmat[jb].reshape(3, 3)[2, 2])
        res.update(beads_glass=n_g, beads_jug=n_j, beads_spill=n_s, jug_back_mm=round(back * 1000, 1),
                   jug_up=round(up, 3))
        ok = n_g >= 0.8 * len(ids) and back < 0.03 and up > 0.97 and g_up > 0.97
        if stage == "B":                     # the blue drink already in the glass stays there
            _, nb_g, nb_s = drink_stats(sim, sim.bead_ids, "jug")
            res.update(blue_kept=nb_g)
            ok = ok and nb_g >= 0.95 * getattr(sim, "blue0", len(sim.bead_ids))
        res["success"] = bool(ok)
        return res
    ids = np.concatenate([sim.bead_ids, sim.red_ids]).astype(int)
    _, n_g, n_s = drink_stats(sim, ids, "jug")
    res.update(beads_glass=n_g, beads_spill=n_s, n_beads=len(ids))
    if tracker is not None:
        res.update(lift_mm=round(tracker.lift * 1000, 1), swirl_mm=round(tracker.ext * 1000, 1),
                   min_up=round(tracker.min_up, 3))
    swirled = tracker is not None and tracker.lift > 0.005 and tracker.ext > 0.010
    res["success"] = bool(swirled and g_up > 0.97 and g_moved < 0.03 and n_g >= 0.95 * getattr(sim, "c0", len(ids)))
    return res


# ----------------------------------------------------------------------------------------------------------- student
class StopRule:
    """When a learned skill is finished (on by default; DRINKS_STOP=0 turns it off): the termination condition of an option (Sutton, Precup & Singh
    1999), from the robot's own signals only (its hand command and the hand position from its joints): the hand stayed
    closed (command >= 0.9) for at least 1 s while it travelled at least 10 cm (it carried something), then opened
    (<= 0.1), then moved 8 cm away from where it opened, or turned back after at least 6 cm. From then on the arm
    holds its last command with the hand open. Without it the networks reach for the object again once their
    demonstrations would have ended (tools/diag_drinks.py: the left-pour network grabbed the jug it had just put back
    in 10 of 14 finished reruns). 8 cm, not 6: at 6 cm the open thumb still touched the left jug in some setups and
    the held hand propped it at a 17-18 deg lean (fails the 0.97 upright test); at 8 cm the jug stood upright in all
    14 left-pour and all right-pour reruns, and the left hand had not yet turned back in any (its retreat: 9-15 cm)."""

    def __init__(self, dt, hold_s=1.0, carry_m=0.10, away_m=0.08, turn_m=0.06, smooth_n=1, moved_m=0.0):
        self.hold_n, self.carry_m, self.away_m, self.turn_m = int(round(hold_s / dt)), carry_m, away_m, turn_m
        self.phase, self.n_closed, self.travel, self.p_rel, self.prev, self.t_done = 0, 0, 0.0, None, None, None
        self.dmax = 0.0
        # servo model v2 (StopRule.v2): the hand position is pib's own estimate (forward kinematics of the joints as
        # read), which shakes with the servos. smooth_n: average it over that many ticks; moved_m: the closed hand
        # must also have got that far from where it closed (a shaking still hand adds path length, not distance).
        # Defaults (1, 0): the rule as it was.
        self.smooth_n, self.moved_m = int(smooth_n), float(moved_m)
        self._buf, self.p_close, self.moved = [], None, 0.0

    @classmethod
    def v2(cls, dt):
        return cls(dt, smooth_n=10, moved_m=0.02)

    def update(self, t, h, p):
        if self.smooth_n > 1:
            self._buf.append(np.array(p, float))
            if len(self._buf) > self.smooth_n:
                self._buf.pop(0)
            p = np.mean(self._buf, axis=0)
        if self.phase == 0:                       # waiting for a carry
            if h >= 0.9:
                if self.n_closed == 0:
                    self.travel, self.p_close, self.moved = 0.0, np.array(p, float), 0.0
                else:
                    self.travel = self.travel + float(np.linalg.norm(p - self.prev))
                    self.moved = max(self.moved, float(np.linalg.norm(p - self.p_close)))
                self.n_closed += 1
                if self.n_closed >= self.hold_n and self.travel >= self.carry_m and self.moved >= self.moved_m:
                    self.phase = 1
            else:
                self.n_closed = 0
        elif self.phase == 1:                     # carrying: until the hand opens
            if h <= 0.1:
                self.phase, self.p_rel, self.dmax = 2, p.copy(), 0.0
        elif self.phase == 2:                     # let go: until the hand has moved away (or turns back)
            dist = float(np.linalg.norm(p - self.p_rel))
            self.dmax = max(self.dmax, dist)
            if h >= 0.5:
                self.phase = 1                    # closed again before leaving: still holding
            elif dist >= self.away_m or (self.dmax >= self.turn_m and dist <= self.dmax - 0.01):
                self.phase, self.t_done = 3, t
        self.prev = p.copy()
        return self.phase == 3


def return_to_ready(sim, bi, stage, dur=1.5, settle=0.3):
    """The working arm (A, C: right; B: left) back to its ready pose with the hand open, as every teacher ends a step:
    joint-space cosine interpolation from its last command over dur s, then a short hold. Between the steps of a chain
    (tools/eval_drinks_chain.py), so that each network starts where its demonstrations started: without it the swirl
    network began wherever the right pour had left the right arm and lifted the glass in 23 of 50 chains."""
    from .skills import Q_READY_L, Q_READY_R
    left = stage == "B"
    q0 = np.array(bi.q_l if left else sim.q_arm, float)
    q1 = np.array(Q_READY_L if left else Q_READY_R, float)
    q_rest_r = np.array(sim.q_arm, float)
    n, m = max(1, int(round(dur / sim.dt_ctrl))), int(round(settle / sim.dt_ctrl))
    for k in range(n + m):
        w = 0.5 - 0.5 * math.cos(math.pi * min(1.0, (k + 1) / n))
        q = q0 + w * (q1 - q0)
        if left:
            bi.tick(q_rest_r, 0.0, q, 0.0)
        else:
            sim._tick(q, 0.0)


def run_policy(sim, bi, cam, stage, policy, glass_est, home_est, duration=None, ensemble_k=0.05, stop=None):
    """The network drives the working arm (A, C: right; B: left) for the stage's time budget; the other arm stays
    at rest. Same ensembling as pibsim.pour_cam.run_policy; ACT_REL=cmd networks see their previous command.
    stop (default on since 6 Nov; env DRINKS_STOP=0 runs without it): hold still once the skill is finished
    (StopRule); sim.stop_t is the time."""
    duration = TIME_S[stage] if duration is None else duration
    stop = os.environ.get("DRINKS_STOP", "1") == "1" if stop is None else stop
    K_ = policy.K
    n = int(round(duration / sim.dt_ctrl))
    n_obs = getattr(policy, "obs_keep", None) or OBS[stage]          # inputs per frame the network was trained on
    cmd = policy.x_mu.size == policy.hist_n * (n_obs + 6)
    left = stage == "B"
    seq, preds = [], []
    q_rest_r = np.array(sim.q_arm, float)
    from . import realism as R
    # servo model v2: the stop rule works from pib's own hand estimate (forward kinematics of the joints as read in
    # this tick's observation), as on the real robot; DRINKS_STOP_V2=1 / 0 forces it on or off in any mode
    rule_v2 = os.environ.get("DRINKS_STOP_V2", "1" if R.V2 else "0") == "1"
    rule = (StopRule.v2(sim.dt_ctrl) if rule_v2 else StopRule(sim.dt_ctrl)) if stop else None
    ik_rule = sim.ikl if left else sim.ik
    sim.stop_t = None
    sim.stop_rule = rule                          # for the tests' records (phase reached, farthest retreat)
    q_hold = None
    # a fresh servo-load reading, as at the start of every demonstration (the reading lags one tick, so its first value
    # is 0 and the network's history repeats that first frame for 0.7 s): in a chain the right arm's reading carried
    # over from the right pour, and the swirl network then did not lift the glass (chains 310000 and 310003)
    for attr in ("_load_last", "_load_last_l"):
        if hasattr(sim, attr):
            setattr(sim, attr, np.zeros_like(getattr(sim, attr)))
    R.reset_current(sim)
    for t in range(n):
        if q_hold is not None:                    # finished: hold the arm, hand open
            if left:
                bi.tick(q_rest_r, 0.0, q_hold, 0.0)
            else:
                sim._tick(q_hold, 0.0)
            continue
        o = observe(sim, bi, cam, stage, glass_est, home_est)
        if rule is not None and rule_v2:
            p_own = ik_rule.fk(o[0:6].astype(float), sim.d.qpos.copy())[0]
        q_cmd = np.asarray(bi.q_l if left else sim.q_arm, np.float32)
        o_in = o[:policy.obs_keep] if getattr(policy, "obs_keep", None) else o   # a network without the effort input
        seq.append(np.concatenate([o_in, q_cmd]).astype(np.float32) if cmd else o_in)
        x = PC.stack_history(seq, t, policy.hist_n, policy.hist_stride)
        chunk = policy.predict(x)
        chunk[:, 0:6] += (q_cmd if cmd else seq[-1][0:6])
        preds.append((t, chunk))
        preds = [(t0, ch) for (t0, ch) in preds if t - t0 < K_]
        acts = np.array([ch[t - t0] for t0, ch in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        if left:
            bi.tick(q_rest_r, 0.0, np.clip(a[0:6], sim.ikl.lo, sim.ikl.hi), float(np.clip(a[6], 0, 1)))
        else:                     # as in the demonstrations, the idle left arm keeps its last command untouched
            sim._tick(np.clip(a[0:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0, 1)))
        if rule is not None and rule.update(sim.t, float(np.clip(a[6], 0, 1)),
                                            p_own if rule_v2 else sim.d.site_xpos[(sim.ikl if left else sim.ik).site]):
            q_hold = np.array(bi.q_l if left else sim.q_arm, float)
            sim.stop_t = round(float(sim.t), 2)

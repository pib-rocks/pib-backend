"""Scene for the mug-stacking teacher (draft, 13 Nov): pib, the table and two identical Isento stacking mugs
(pibsim/drafts/mug_model.py) on free joints. 'mug' is the one pib picks up, 'mug_base' the one it goes on.

The mugs' geoms get the contact bits every pibsim object uses (contype 1, conaffinity 3: pib's collision meshes are
contype 2), otherwise the hand would pass through them. Friction pairs take the larger value (MuJoCo default): hand
on mug 1.2 (pib's TPU skin), mug on mug 0.45 (glaze on glaze), mug on table 0.8 (the table's).

Layout (sample_layout): both mugs within the right hand's reach, handles at random headings. The moving mug stands
on the right of the table (where the cup and jug 1 stand in the other skills), the lower mug nearer the middle, at
least 13 cm apart (centres; the mugs are 8.5 cm across plus a 2.6 cm handle)."""
import math
import os

import mujoco
import numpy as np

from ..scene import MODEL_DIR, TABLE_Z, build_scene
from . import mug_model as MM

# spots (x, y ranges) the side power grip reaches from pib's right side, both for the pick at 5 cm and for the carry
# and the set-down over the other mug (IK scan in tools/smoke_stack_mugs.py --scan, 13 Nov)
MOVE_REGION = (np.array([-0.44, -0.37]), np.array([-0.34, -0.27]))
BASE_REGION = (np.array([-0.27, -0.38]), np.array([-0.15, -0.28]))
MIN_GAP = 0.13
MOVE_RGBA, BASE_RGBA = "0.14 0.17 0.30 1", "0.12 0.15 0.27 1"


def _contacts(xml):
    """pibsim's object contact bits on every mug geom (mug_model leaves them at MuJoCo's defaults)."""
    return xml.replace('condim="4" solref="0.004 1"', 'contype="1" conaffinity="3" condim="4" solref="0.004 1"')


def build_mug_scene(name="scene_mugs.xml", visual=False):
    b0, m0 = MM.mug_body("mug_base", (-0.21, -0.33, TABLE_Z + 0.0005), rgba=BASE_RGBA)
    b1, m1 = MM.mug_body("mug", (-0.39, -0.32, TABLE_Z + 0.0005), rgba=MOVE_RGBA)
    path = build_scene(name=name, cup=False, place_marker=None, visual=visual, extra_assets=f"    {m0}\n    {m1}\n",
                       extra_world="    " + _contacts(b0) + "\n    " + _contacts(b1) + "\n")
    xml = open(path).read()
    assert xml.count('conaffinity="3" condim="4" solref="0.004 1"') >= 2 * 29
    return path


def sample_layout(rng, mass=None, friction=None):
    """Both mugs' spots and handle headings (rad, world frame: 0 = handle toward +x, pib's left)."""
    while True:
        a = rng.uniform(*MOVE_REGION)
        b = rng.uniform(*BASE_REGION)
        if np.linalg.norm(a - b) >= MIN_GAP:
            break
    return dict(move=a, base=b, yaw_move=float(rng.uniform(-math.pi, math.pi)),
                yaw_base=float(rng.uniform(-math.pi, math.pi)),
                mass=MM.MASS if mass is None else mass, friction=MM.FRICTION if friction is None else friction)


def _set_free(sim, body, xyz, yaw):
    j = sim.m.body(body).jntadr[0]
    a, v = sim.m.jnt_qposadr[j], sim.m.jnt_dofadr[j]
    sim.d.qpos[a:a + 3] = xyz
    sim.d.qpos[a + 3:a + 7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    sim.d.qvel[v:v + 6] = 0.0


def set_mug_props(sim, mass, friction):
    """Scale both mugs' geom masses to `mass` (kg) and set their friction (the hand's 1.2 still wins on the hand)."""
    m = sim.m
    for body in ("mug", "mug_base"):
        b = m.body(body).id
        gs = range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b])
        if not hasattr(sim, "_mug_mass0"):
            sim._mug_mass0 = {}
        if body not in sim._mug_mass0:
            sim._mug_mass0[body] = (float(m.body_mass[b]), m.body_inertia[b].copy())
        m0, I0 = sim._mug_mass0[body]
        m.body_mass[b] = mass
        m.body_inertia[b] = I0 * (mass / m0)
        for g in gs:
            m.geom_friction[g, 0] = friction


def shoulder_r(sim):
    """World position of pib's right shoulder: the anchor of the first right-arm joint (rotation_inner_shoulder_1)."""
    from ..ik import ARM
    return sim.d.xanchor[sim.m.joint(ARM["right"][0]).id].copy()


def reset_mugs(sim, L, settle=0.5):
    """Mugs on their spots, pib at the ready pose (call after realism.apply_measured, as skills.reset)."""
    from ..skills import Q_READY_L, Q_READY_R
    m, d = sim.m, sim.d
    mujoco.mj_resetData(m, d)
    set_mug_props(sim, L["mass"], L["friction"])
    _set_free(sim, "mug", (L["move"][0], L["move"][1], TABLE_Z + 0.0005), L["yaw_move"])
    _set_free(sim, "mug_base", (L["base"][0], L["base"][1], TABLE_Z + 0.0005), L["yaw_base"])
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    sim.yaw = 0.0
    sim.grip = "power"
    mujoco.mj_forward(m, d)
    sim.shoulder_r = shoulder_r(sim)
    sim.hold(settle)
    sim.reset_imperfections(sim.q_arm)


def mug_state(sim, name):
    """(bottom centre, axis) of a mug, true."""
    b = sim.m.body(name).id
    return sim.d.xpos[b].copy(), sim.d.xmat[b].reshape(3, 3)[:, 2].copy()


def scene_path(tag=""):
    p = os.path.join(MODEL_DIR, f"scene_mugs{tag}_{os.getpid()}.xml")
    if not os.path.exists(p):
        build_mug_scene(os.path.basename(p))
    return p

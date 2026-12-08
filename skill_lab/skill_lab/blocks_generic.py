"""Building blocks for scenes described in words (scene_spec): the cube teacher's palm-down pinch and the
cup teacher's side grasp, for any object of the scene.

The motions are the tested teachers' own: the pinch plays IK keyframes in joint space with transit high
above the grasp (pibsim/sort.py pick_place_cube), the side grasp moves the grasp site in straight lines
with the palm yaw chosen per position (pibsim/skills.py pick_and_place). What changes per object is
where the hand goes: the pinch closes near the object's top (2.25 cm below it, the cube's centre on a
4.5 cm cube), the side grasp 7.5 cm above the object's bottom and further back for wide objects.
Places are pads, coasters, the top of another object or the inside of a cup or bowl.

Each block takes the twin and its checked step and returns {"ok", "reason", "info"}; what later
blocks need is kept in tw.ctx (held object, grip, keyframes, the object's offset in the hand).
"""

from __future__ import annotations

import math

import numpy as np

from . import scene_spec as SS
from .scenes import Twin, yaw_deg

PINCH_BELOW_TOP = 0.0225      # the pinch centre sits this far below the object's top (the cube's centre)
# Narrower than the 4.5 cm cube the pinch was measured on, the closing fingertips push the object toward the wrist
# past the thumb, and below 2 cm the hanging thumb meets the table before the hand is down (22 Nov, cloud: the
# teacher lifted a 3 cm block in 2 of 20 layouts). The hand now goes up to PINCH_FLOOR above the object's bottom
# and shifts so the object sits nearer the thumb: SMALL_SHIFT (thumb side, along the fingers) at SMALL_WIDTH and
# below, none at CUBE_WIDTH, in between in proportion (searched on 24 layouts per setting: 21 of 24 at -19, -4 mm).
PINCH_FLOOR = 0.020
CUBE_WIDTH, SMALL_WIDTH = 0.045, 0.030
SMALL_SHIFT = (-0.019, -0.004)
# A correction round's teacher takes over from wherever the network got the hand (tw.ctx["resume"]): already on
# its final approach (within this distance of the line and this angle of the grasp's hand orientation) it goes on
# from there instead of backing off to start the approach again.
RESUME_LAT, RESUME_ANG = 0.015, math.radians(12.0)
POWER_ABOVE_BOTTOM = 0.075    # side-grasp height above the object's bottom (skills.GRASP_Z on the 16 cm cup)
CUP_R = 0.033                 # the side grasp's grasp site was set for this cup radius
DROP_MOVE = 0.03              # the held object moved this far in the hand: dropped
CLEAR_RIM = 0.015             # an object put into a cup or bowl is let go this far above the rim


def _mods():
    from pibsim import sort as S
    from pibsim.pour import ik_near, play_keyframes, tilt_axes
    from pibsim.skills import Q_READY_R
    return S, ik_near, play_keyframes, tilt_axes, Q_READY_R


def _t(step: dict, seconds: float) -> float:
    return seconds / float(step.get("speed") or 1.0)


def _fail(reason: str, **info) -> dict:
    return {"ok": False, "reason": reason, "info": info}


def _ok(**info) -> dict:
    return {"ok": True, "reason": "", "info": info}


def _site(tw: Twin) -> np.ndarray:
    return tw.sim.d.site_xpos[tw.sim.m.site("grasp_right").id].copy()


def _site_R(tw: Twin) -> np.ndarray:
    return tw.sim.d.site_xmat[tw.sim.m.site("grasp_right").id].reshape(3, 3).copy()


def _rot_angle(Ra: np.ndarray, Rb: np.ndarray) -> float:
    return float(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1.0) / 2.0, -1.0, 1.0)))


def _near_segment(h, a, b, lat: float = RESUME_LAT) -> bool:
    """h within `lat` of the segment a-b (1 cm before a, 5 mm past b allowed)."""
    h, a, b = (np.asarray(v, float) for v in (h, a, b))
    ab = b - a
    L = float(np.linalg.norm(ab))
    if L < 1e-6:
        return float(np.linalg.norm(h - a)) < lat
    u = ab / L
    t = float((h - a) @ u)
    return -0.01 <= t <= L + 0.005 and float(np.linalg.norm((h - a) - t * u)) < lat


def _R(tw: Twin, oid: str) -> np.ndarray:
    return tw.sim.d.xmat[tw.sim.m.body(oid).id].reshape(3, 3).copy()


def lies(tw: Twin, oid: str) -> str:
    """upright, upside_down, on_side or tilted, from the object's axis now."""
    z = _R(tw, oid)[2, 2]
    if z > 0.9:
        return "upright"
    if z < -0.9:
        return "upside_down"
    if abs(z) < 0.3:
        return "on_side"
    return "tilted"


def grasps_now(tw: Twin, oid: str) -> list[str]:
    o = dict(SS.object_spec(tw, oid))
    state = lies(tw, oid)
    if state == "tilted":
        return []
    o["start"] = state
    return SS.grasps_for(o)


def _choose_grasp(tw: Twin, oid: str, asked: str | None) -> tuple[str | None, str]:
    fits = grasps_now(tw, oid)
    o = SS.object_spec(tw, oid)
    if o["fixed"]:
        return None, f"{oid} is fixed to the table"
    if asked in (None, "auto"):
        if fits:
            return fits[0], ""
    elif asked in fits:
        return asked, ""
    w = 2 * min(o["half"][0], o["half"][1]) * 100
    if not fits:
        return None, (f"no grasp of pib's hand fits {oid} as it lies now ({lies(tw, oid).replace('_', ' ')}, "
                      f"{w:.1f} cm wide)")
    return None, f"the {asked} grasp does not fit {oid} ({w:.1f} cm wide, {lies(tw, oid).replace('_', ' ')}); it fits: {', '.join(fits)}"


# ---- places ------------------------------------------------------------------------------------------------
def place_target(tw: Twin, place_id: str, oid: str, clearance: float = 0.006) -> np.ndarray:
    """Where the held object's centre goes for a place (true positions: the teacher is privileged)."""
    p = SS.place_spec(tw, place_id)
    h = SS.half_now(tw, oid)
    if p["kind"] in ("pad", "coaster"):
        return np.array([p["xy"][0], p["xy"][1], SS.TABLE_Z + h + clearance])
    ref = p["object"]
    c = tw.object_pos(ref)
    top = c[2] + SS.half_now(tw, ref)
    if p["kind"] == "on_object":
        return np.array([c[0], c[1], top + h + clearance])
    return np.array([c[0], c[1], top + h + CLEAR_RIM + clearance])          # in_object: let go above the rim


def place_xy(tw: Twin, place_id: str | None) -> np.ndarray:
    """The place as the network is told it: a pad or coaster is a fixture (known), an object is where
    the head camera saw it at the start (never the simulator's truth)."""
    if not place_id:
        return np.zeros(2)
    p = SS.place_spec(tw, place_id)
    if p["kind"] in ("pad", "coaster"):
        return np.asarray(p["xy"], float)
    est = (tw.ctx.get("look") or {}).get(p["object"])
    if est is None:
        raw, _, valid = tw.cam.estimate(p["object"])
        est = centre_estimate(tw, p["object"], raw) if valid else np.zeros(3)
    return np.asarray(est, float)[:2]


# How a camera point becomes an object's centre. A network keeps the rule it was trained with (policy.json
# "camera_centre"; networks from before 21 Nov have none: "push"), so a better rule never shifts its inputs.
CAMERA_CENTRE = "offset_20261121"


def centre_estimate(tw: Twin, oid: str, est) -> np.ndarray:
    """The camera's point lies on the visible surface: move it to the object's centre by the offset measured for
    this object (scene_spec.camera_offset: along the ray's horizontal direction, and up), else push it back along
    the ray by the radius or half width. A point on the floor inside a bowl or cup is put on the ray at the height
    of the container's centre (scene_spec.inside_hit). With tw.ctx["camera_centre"] == "push" (a network trained
    before 21 Nov): the push back by the radius or half width only, as then."""
    pb, _ = tw.cam.believed
    est = np.asarray(est, float)
    ray = est - pb
    o = SS.object_spec(tw, oid)
    if tw.ctx.get("camera_centre", CAMERA_CENTRE) == "push":
        return est + ray / max(1e-9, float(np.linalg.norm(ray))) * SS.centre_push(o)
    if SS.inside_hit(o, est, tw.table_z()) and ray[2] < -1e-6:
        # the camera looked into an open container (the floor inside it): the ray at the height of its centre
        t = (tw.table_z() + float(o["half"][2]) - pb[2]) / ray[2]
        if t > 0:
            return pb + t * ray
    off = SS.camera_offset(tw, oid)
    if off is None:
        return est + ray / max(1e-9, float(np.linalg.norm(ray))) * SS.centre_push(o)
    e1 = np.array([ray[0], ray[1], 0.0]) / max(1e-9, float(np.linalg.norm(ray[:2])))
    return est + off[0] * e1 + np.array([0.0, 0.0, off[1]])


# ---- perception -----------------------------------------------------------------------------------------------
def look(tw: Twin, step: dict) -> dict:
    sim = tw.sim
    if tw.ctx.get("held"):
        return _fail(f"look needs the arm out of the camera's view; the hand holds {tw.ctx['held']}")
    if sim.hand_state > 0.05:
        sim.hand_to(0.0, _t(step, 0.4))
    _home(tw, step, label="look")
    ids = [o["id"] for o in tw.scene["objects"]]
    raw = tw.cam.look(ids, int(step.get("frames") or 5))
    tw.ctx["look"] = {k: (None if v is None else centre_estimate(tw, k, v)) for k, v in raw.items()}
    tw.ctx.update(reached=None, to=None, grip=None)
    seen = [k for k, v in tw.ctx["look"].items() if v is not None]
    return _ok(seen=seen)


# ---- palm-down pinch (sort.py) --------------------------------------------------------------------------------
def _pinch_centre(tw: Twin, oid: str) -> np.ndarray:
    c = tw.object_pos(oid)
    h = SS.half_now(tw, oid)
    top, bottom = c[2] + h, c[2] - h
    return np.array([c[0], c[1], min(top, max(c[2], top - PINCH_BELOW_TOP, bottom + PINCH_FLOOR))])


def _width_now(tw: Twin, oid: str) -> float:
    """The object's narrowest width across its vertical axis as it lies now (m)."""
    o = SS.object_spec(tw, oid)
    half = np.asarray(o["half"], float)
    up = int(np.argmax(np.abs(_R(tw, oid)[2, :])))
    return float(2 * min(half[i] for i in range(3) if i != up))


def _pinch_fine(tw: Twin, oid: str) -> tuple[float, float, float]:
    """sort.FINE plus the small-object shift (see SMALL_SHIFT) for this object."""
    S = _mods()[0]
    t = min(1.0, max(0.0, (CUBE_WIDTH - _width_now(tw, oid)) / (CUBE_WIDTH - SMALL_WIDTH)))
    return (S.FINE[0] + t * SMALL_SHIFT[0], S.FINE[1], S.FINE[2] + t * SMALL_SHIFT[1])


def _robot_geoms(tw: Twin) -> set:
    """Geoms of pib itself (every body under the robot's root), cached per twin."""
    if "robot_geoms" not in tw.ctx:
        m = tw.sim.m
        root = m.body("root").id

        def in_robot(b: int) -> bool:
            while b > 0:
                if b == root:
                    return True
                b = int(m.body_parentid[b])
            return False
        tw.ctx["robot_geoms"] = {g for g in range(m.ngeom) if in_robot(int(m.geom_bodyid[g]))}
    return tw.ctx["robot_geoms"]


def hand_overlap(tw: Twin, q, skip=()) -> float:
    """Deepest overlap (m, 0 if none) of pib's right arm and hand, posed at arm angles q with the fingers as they
    are now, with any object not in `skip`."""
    import mujoco
    from pibsim.ik import ARM
    sim = tw.sim
    m = sim.m
    d = mujoco.MjData(m)
    d.qpos[:] = sim.d.qpos
    for n, v in zip(ARM["right"], q):
        d.qpos[sim.qadr[n]] = v
    mujoco.mj_forward(m, d)
    robot = _robot_geoms(tw)
    others = set()
    for o in tw.scene["objects"]:
        if o["id"] in skip:
            continue
        b = m.body(o["id"]).id
        others.update(range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]))
    worst = 0.0
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in robot and g2 in others) or (g2 in robot and g1 in others):
            worst = max(worst, -float(c.dist))
    return worst


# 22 Nov, cloud fit over 81 spots of the anywhere polygon (max 3.9 deg off): the one palm yaw (deg) that a palm-down
# pinch of a foam die reaches at (x, y): 90.42 + 134.79 x + 5.19 y + 325.46 xy - 164.36 x^2 - 376.08 y^2.
YAW_PRIOR = (90.42, 134.79, 5.19, 325.46, -164.36, -376.08)
PLAN_MARGIN = 0.01          # m: plan_order wants pib's arm and hand this far from every other object
MOVE_MARGIN = 0.005         # m: _keyframes_around goes round when a joint-space move comes nearer than this
MOVE_SAG = 0.015            # m: on a move the objects are checked this much higher: the arm sags and lags on the
# way (22 Nov, cloud: fingertips 0.3 mm into a die a check of the planned joint-space move had kept 5 mm away)


def _yaw_prior(x: float, y: float) -> float:
    a = YAW_PRIOR
    return math.radians(a[0] + a[1] * x + a[2] * y + a[3] * x * y + a[4] * x * x + a[5] * y * y)


def _arm_geoms(tw: Twin) -> list[int]:
    """Collision geoms of pib's right arm and hand (every body from the first shoulder joint out), cached."""
    if "arm_geoms" not in tw.ctx:
        from pibsim.ik import ARM
        m = tw.sim.m
        root = int(m.jnt_bodyid[m.joint(ARM["right"][0]).id])

        def under(b: int) -> bool:
            while b > 0:
                if b == root:
                    return True
                b = int(m.body_parentid[b])
            return False
        tw.ctx["arm_geoms"] = [g for g in range(m.ngeom) if under(int(m.geom_bodyid[g]))
                               and (m.geom_contype[g] or m.geom_conaffinity[g])]
    return tw.ctx["arm_geoms"]


def _object_geoms(tw: Twin, oid: str) -> list[int]:
    m = tw.sim.m
    b = m.body(oid).id
    return [g for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b])
            if m.geom_contype[g] or m.geom_conaffinity[g]]


def _clearances(tw: Twin, q, ids, poses: dict | None = None, cap: float = PLAN_MARGIN, lift: float = 0.0,
                held: tuple | None = None) -> dict:
    """{id: how far (m, at most cap) pib's right arm and hand at arm angles q stay from that object}, the objects at
    `poses` ({id: (x, y, yaw)}, standing as they lie now) or where they are, raised by `lift`, the fingers as they
    are now. held: (object id, its position and rotation in the grasp site's frame): it moves with the hand and
    counts as part of it."""
    import mujoco
    from pibsim.ik import ARM
    sim = tw.sim
    m = sim.m
    d = tw.ctx.get("plan_data")
    if d is None:
        d = tw.ctx["plan_data"] = mujoco.MjData(m)
    d.qpos[:] = sim.d.qpos
    for n, v in zip(ARM["right"], q):
        d.qpos[sim.qadr[n]] = v
    for oid in ids:
        if oid not in (poses or {}):
            a = m.jnt_qposadr[m.joint(f"{oid}_free").id]
            d.qpos[a + 2] = sim.d.qpos[a + 2] + lift
    for oid, (x, y, yaw) in (poses or {}).items():
        a = m.jnt_qposadr[m.joint(f"{oid}_free").id]
        R = _R(tw, oid)
        turn = yaw - math.atan2(R[1, 0], R[0, 0])
        cz, sz = math.cos(turn / 2), math.sin(turn / 2)
        w, qx, qy, qz = sim.d.qpos[a + 3:a + 7]
        d.qpos[a:a + 3] = [x, y, tw.object_pos(oid)[2] + 0.002 + lift]
        d.qpos[a + 3:a + 7] = [cz * w - sz * qz, cz * qx - sz * qy, cz * qy + sz * qx, cz * qz + sz * w]
    mujoco.mj_kinematics(m, d)
    arm = list(_arm_geoms(tw))
    if held:
        hid, rp, rR = held
        site = m.site("grasp_right").id
        sp, sR = d.site_xpos[site].copy(), d.site_xmat[site].reshape(3, 3).copy()
        a = m.jnt_qposadr[m.joint(f"{hid}_free").id]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, (sR @ rR).flatten())
        d.qpos[a:a + 3] = sp + sR @ rp
        d.qpos[a + 3:a + 7] = quat
        mujoco.mj_kinematics(m, d)
        arm += _object_geoms(tw, hid)
        ids = [o for o in ids if o != hid]
    ft = np.zeros(6)
    out = {}
    for oid in ids:
        best = cap
        for h in _object_geoms(tw, oid):
            for g in arm:
                best = min(best, float(mujoco.mj_geomDistance(m, d, g, h, cap, ft)))
        out[oid] = best
    return out


def _pinch_pose(tw: Twin, gc: np.ndarray, fine, faces=(), q_ref=None) -> tuple[float, float, list]:
    """The palm-down pinch at gc: (IK error m, palm yaw, [arm angles at the grasp, 7 and 11 cm up]). At every spot
    only a few degrees of yaw reach (22 Nov, cloud: from 8 deg on the far right to 68 deg near the middle; tipping
    the palm does not widen it), so the search starts at YAW_PRIOR. A yaw that closes on a pair of a box's faces
    (`faces`) and reaches within 8 mm comes first; else, among the yaws that reach (8 mm, arm off the table), the
    one nearest a pair of faces; else the one that reaches best. The IK starts from q_ref (default: the arm now).
    22 Nov, cloud: a die alone is lifted at every heading (36 of 36 at 4 spots, its faces 0-45 deg off the palm
    yaw: the pinch turns it), so the yaw is set by the spot, not the die."""
    S, ik_near, _, tilt_axes, _ = _mods()
    sim = tw.sim
    q_ref = np.asarray(sim.q_arm if q_ref is None else q_ref, float)
    seen: dict = {}

    def pose(yaw):
        key = round(float(yaw), 4)
        if key not in seen:
            ax = tilt_axes(yaw, S.TOP)
            g = S.grasp_point(gc, yaw, fine)
            q_lo, e_lo = ik_near(sim, g, ax, q_ref, tries=4)
            q_up, _ = ik_near(sim, g + np.array([0.0, 0.0, S.LIFT]), ax, q_lo, tries=1)
            q_hi, e_hi = ik_near(sim, g + np.array([0.0, 0.0, 0.11]), ax, q_up, tries=1)
            e = max(e_lo, e_hi)
            if S.arm_table_clearance(sim, q_lo) <= -0.001:
                e = max(e, 0.0081)
            seen[key] = (e, float(yaw), [q_lo, q_up, q_hi])
        return seen[key]

    def off_faces(yaw) -> float:
        if not faces:
            return 0.0
        return min(abs((yaw - f + math.pi / 4) % (math.pi / 2) - math.pi / 4) for f in faces)
    y0 = _yaw_prior(float(gc[0]), float(gc[1]))
    near = sorted({round(f + k * math.pi / 2, 4) for f in faces for k in (-1, 0, 1)
                   if abs(f + k * math.pi / 2 - y0) <= math.radians(12)}, key=lambda f: abs(f - y0))
    good = [p for p in (pose(f) for f in near) if p[0] < 0.008]
    if good:
        return min(good, key=lambda p: (off_faces(p[1]), p[0]))
    for dd in (0, -5, 5, -10, 10):
        pose(y0 + math.radians(dd))
    good = [p for p in seen.values() if p[0] < 0.008]
    if not good:                                     # off the fitted polygon: the whole range
        for v in range(-15, 90, 10):
            pose(math.radians(v))
        best = min(seen.values(), key=lambda p: p[0])
        for dy in (-0.07, 0.07, -0.035, 0.035, -0.0175, 0.0175):
            pose(best[1] + dy)
        good = [p for p in seen.values() if p[0] < 0.008]
    if good:
        return min(good, key=lambda p: (off_faces(p[1]), p[0]))
    return min(seen.values(), key=lambda p: p[0])


def plan_order(tw: Twin, parts: list) -> list[int]:
    """The order of a program's parts ([(object, place)], each picks its object, puts it on its place and goes
    back to the ready pose) in which pib's arm and hand come least near the other objects (PLAN_MARGIN): at the
    pick (grasp, 7 and 11 cm up) and place poses and on the joint-space moves ready -> above the object -> above the
    place -> ready, every other object where it is at that moment (at its start, or on its place). 22 Nov, cloud:
    the forearm lies along the table when the hand works far out and swept dice between the hand and pib; 22 of 40
    random layouts of the anywhere scene had an order without any touch, the program's own order 5. Ties keep the
    given order."""
    import itertools
    _, _, _, _, Q_READY_R = _mods()
    if len(parts) > 5:
        return list(range(len(parts)))
    ids = [o["id"] for o in tw.scene["objects"]]
    mine = {oid for oid, _ in parts}

    def moves(a, b, n: int = 6):
        a, b = np.asarray(a, float), np.asarray(b, float)
        return [a + s * (b - a) for s in np.linspace(0.0, 1.0, n + 2)[1:-1]]
    on_place = {}
    groups = []                    # per part: ([(arm angles, lift, held)] there, the same on the way back)
    for oid, place in parts:
        gc = _pinch_centre(tw, oid)
        fine = _pinch_fine(tw, oid)
        box = SS.object_spec(tw, oid)["shape"] == "box"
        _, yaw, qs = _pinch_pose(tw, gc, fine, _box_yaws(tw, oid) if box else ())
        pxy = place_xy(tw, place)
        _, pyaw, pqs = _pinch_pose(tw, np.array([pxy[0], pxy[1], gc[2] + 0.006]), fine, q_ref=qs[2])
        R = _R(tw, oid)
        h = math.atan2(R[1, 0], R[0, 0])
        h_held = yaw + round((h - yaw) / (math.pi / 2)) * (math.pi / 2) if box else h   # the pinch squares it up
        sp, sR = tw.sim.ik.fk(qs[0], tw.sim.d.qpos.copy())
        turn = h_held - h
        Rz = np.array([[math.cos(turn), -math.sin(turn), 0.0], [math.sin(turn), math.cos(turn), 0.0], [0.0, 0.0, 1.0]])
        held = (oid, sR.T @ (tw.object_pos(oid) - sp), sR.T @ (Rz @ R))
        on_place[oid] = (float(pxy[0]), float(pxy[1]), h_held + pyaw - yaw)
        groups.append(([(q, 0.0, None) for q in qs] + [(q, MOVE_SAG, None) for q in moves(Q_READY_R, qs[2])]
                       + [(q, MOVE_SAG, held) for q in moves(qs[2], pqs[2])] + [(q, 0.0, held) for q in pqs],
                       [(q, MOVE_SAG, None) for q in moves(pqs[2], Q_READY_R)]))
    # how near each object comes, at its start and on its place, for every part's way there and back (the order
    # only decides which of the two an object is at)
    near = []
    for k, (there, back) in enumerate(groups):
        row = {}
        for name, qs in (("there", there), ("back", back)):
            at_start = {o: PLAN_MARGIN for o in ids}
            at_place = {o: PLAN_MARGIN for o in mine}
            for q, lift, held in qs:
                for o, v in _clearances(tw, q, ids, lift=lift, held=held).items():
                    at_start[o] = min(at_start[o], v)
                others = [o for o in mine if not held or o != held[0]]
                for o, v in _clearances(tw, q, others, poses={o: on_place[o] for o in others}, lift=lift,
                                        held=held).items():
                    at_place[o] = min(at_place[o], v)
            row[name] = (at_start, at_place)
        near.append(row)

    def short(v: float) -> float:
        return (PLAN_MARGIN - v) + 0.01 if v < PLAN_MARGIN - 1e-6 else 0.0

    def cost(order) -> float:
        done, c = set(), 0.0
        for k in order:
            oid = parts[k][0]
            at_start, at_place = near[k]["there"]
            c += sum(short(at_place[o] if o in done else at_start[o]) for o in ids if o != oid)
            done.add(oid)
            at_start, at_place = near[k]["back"]
            c += sum(short(at_place[o] if o in done else at_start[o]) for o in ids)
        return c
    best, best_c = list(range(len(parts))), None
    for order in itertools.permutations(range(len(parts))):
        c = cost(order)
        if best_c is None or c < best_c - 1e-9:
            best, best_c = list(order), c
    tw.ctx["order_cost"] = round(best_c or 0.0, 4)
    return best


def _box_yaws(tw: Twin, oid: str) -> list[float]:
    """Palm yaws that close a palm-down pinch on a pair of a box's faces as it lies (a box repeats every 90 deg), the
    one nearer the usual palm yaw first. A die turned 45 deg is otherwise taken across its corners."""
    R = _R(tw, oid)
    heading = math.atan2(R[1, 0], R[0, 0])
    c = heading % (math.pi / 2)
    return sorted({round(c, 4), round(c - math.pi / 2, 4)}, key=lambda y: abs(y - 0.3))


def _pinch_yaw_clear(tw: Twin, oid: str, gc: np.ndarray, fine, hi: np.ndarray) -> tuple[float, bool]:
    """The pinch's palm yaw on the dice table: the smallest yaw (sort.YAWS_TOP) that reaches the grasp and the
    transit height without the arm touching the table, as sort.top_yaw, and whose open hand at the grasp and 7 cm
    above it touches no other object. The open fingers reach several cm past a 7.3 cm die at the height of the
    neighbours' tops (22 Nov, cloud: a second die 10-16 cm away in the fingers' direction spoilt the pick). With
    no such yaw, sort.top_yaw's choice."""
    S, ik_near, _, tilt_axes, _ = _mods()
    sim = tw.sim
    up = np.array([0.0, 0.0, S.LIFT])
    first = None
    for yaw in S.YAWS_TOP:
        ax = tilt_axes(yaw, S.TOP)
        g = S.grasp_point(gc, yaw, fine)
        q_lo, e_lo = ik_near(sim, g, ax, sim.q_arm, tries=4)
        _, e_hi = ik_near(sim, g + hi, ax, q_lo, tries=1)
        if max(e_lo, e_hi) >= 0.008 or S.arm_table_clearance(sim, q_lo) <= -0.001:
            continue
        if first is None:
            first = yaw
        q_up, _ = ik_near(sim, g + up, ax, q_lo, tries=1)
        if hand_overlap(tw, q_lo, skip={oid}) < 0.001 and hand_overlap(tw, q_up, skip={oid}) < 0.001:
            return float(yaw), True
    if first is not None:
        return float(first), True
    return S.top_yaw(sim, lambda y: [S.grasp_point(gc, y, fine), S.grasp_point(gc, y, fine) + hi])


def _reach_pinch(tw: Twin, step: dict, oid: str) -> dict:
    S, ik_near, play_keyframes, tilt_axes, _ = _mods()
    sim = tw.sim
    hi = np.array([0.0, 0.0, float(step.get("height_cm") or 11) / 100])
    up = np.array([0.0, 0.0, S.LIFT])
    gc = _pinch_centre(tw, oid)
    fine = _pinch_fine(tw, oid)
    sim.grip = "pinch"
    if step.get("turn_deg") is None and (tw.scene or {}).get("table") == "reach":
        e, yaw, _ = _pinch_pose(tw, gc, fine, _box_yaws(tw, oid) if SS.object_spec(tw, oid)["shape"] == "box" else ())
        found = e < 0.008                            # the yaw plan_order counted on: one yaw works at every spot
    elif step.get("turn_deg") is None and (tw.scene or {}).get("table") == "wide" and len(tw.scene["objects"]) > 1:
        yaw, found = _pinch_yaw_clear(tw, oid, gc, fine, hi)
    elif step.get("turn_deg") is None:
        yaw, found = S.top_yaw(sim, lambda y: [S.grasp_point(gc, y, fine), S.grasp_point(gc, y, fine) + hi])
    else:
        yaw, found = math.radians(float(step["turn_deg"])), True
    ax = tilt_axes(yaw, S.TOP)
    g = S.grasp_point(gc, yaw, fine)
    q_g, e_g = ik_near(sim, g, ax, sim.q_arm, tries=8)
    q_up, e_up = ik_near(sim, g + up, ax, q_g, tries=1)
    q_hi, e_hi = ik_near(sim, g + hi, ax, q_up, tries=1)
    on_way = False
    if tw.ctx.pop("resume", False):                  # a correction round: already above the object, on the way down?
        _, R_g = sim.ik.fk(q_g, sim.d.qpos.copy())
        on_way = _rot_angle(_site_R(tw), R_g) < RESUME_ANG and _near_segment(_site(tw), g + hi, g)
    if on_way:
        if _site(tw)[2] < (g + up)[2]:
            q_up = sim.q_arm.copy()                  # below the approach height: straight on down
    else:
        _keyframes_over(tw, step, q_hi, 1.2, label="reach", skip={oid})
    sim.yaw = yaw
    c = tw.object_pos(oid)
    tw.ctx.update(reached=oid, grip="pinch", yaw=yaw, ax=ax, g=g, q_g=q_g, q_up=q_up, q_hi=q_hi, hi=hi,
                  z_rest=float(c[2]), dz_grip=float(gc[2] - c[2]))
    worst = float(max(e_g, e_up, e_hi))
    if worst > 0.02:
        return _fail(f"cannot reach {oid}: IK {worst * 1000:.0f} mm short", yaw_deg=yaw_deg(yaw))
    return _ok(grasp="pinch", yaw_deg=yaw_deg(yaw), ik_mm=round(worst * 1000, 1), heading_found=bool(found),
               **({"resumed": "down"} if on_way else {}))


def _grasp_pinch(tw: Twin, step: dict, oid: str) -> dict:
    _, _, play_keyframes, _, _ = _mods()
    sim = tw.sim
    play_keyframes(sim, [sim.q_arm, tw.ctx["q_up"], tw.ctx["q_g"]], [_t(step, 0.5), _t(step, 0.7)], label="approach")
    sim.hand_to(float(step.get("close") or 1.0), _t(step, 0.85), label="grasp")
    tw.ctx["held"] = oid
    gap = float(np.linalg.norm(_pinch_centre(tw, oid) - _site(tw)))
    return _ok(grasp="pinch", object_to_site_mm=round(gap * 1000, 1))


def _lift_pinch(tw: Twin, step: dict, oid: str) -> dict:
    S, ik_near, play_keyframes, _, _ = _mods()
    sim = tw.sim
    h = float(step.get("height_cm") or 11) / 100
    g, ax, q_up = tw.ctx["g"], tw.ctx["ax"], tw.ctx["q_up"]
    if abs(h - float(tw.ctx["hi"][2])) < 1e-6:
        q_l = tw.ctx["q_hi"]
    else:
        q_l, _ = ik_near(sim, g + np.array([0.0, 0.0, h]), ax, q_up, tries=1)
        tw.ctx.update(q_hi=q_l, hi=np.array([0.0, 0.0, h]))
    play_keyframes(sim, [sim.q_arm, q_up, q_l], [_t(step, 0.4), _t(step, 0.5)], label="lift")
    return _after_lift(tw, step, oid)


# ---- side grasp (skills.py) ----------------------------------------------------------------------------------
def _power_point(tw: Twin, oid: str, th: float) -> np.ndarray:
    o = SS.object_spec(tw, oid)
    c = tw.object_pos(oid)
    h = SS.half_now(tw, oid)
    bottom, top = c[2] - h, c[2] + h
    z = min(bottom + POWER_ABOVE_BOTTOM, top - 0.015)
    r = o["radius"] or min(o["half"][0], o["half"][1])
    from pibsim.robot import yaw_normal
    return np.array([c[0], c[1], z]) - (r - CUP_R) * yaw_normal(th)


TRANSIT_TOL = 0.035   # side grasp: IK error allowed on the way over the objects; the stops stay at 20 mm
HAND_BELOW_SITE = 0.07       # the side-grasp hand reaches this far below its grasp site (pinky tip, measured)


def _top_all(tw: Twin, skip=()) -> float:
    """Highest point of the objects on the table (those in `skip` left out)."""
    tops = [float(tw.object_pos(o["id"])[2] + SS.half_now(tw, o["id"])) for o in tw.scene["objects"] if o["id"] not in skip]
    return max(tops) if tops else SS.TABLE_Z


def _power_transit(tw: Twin, step: dict, goal: np.ndarray, yaw: float, skip=(), label: str | None = None) -> float:
    """Side-grasp hand to `goal` over the objects: straight up, across at a height where the hand (and what it
    holds) clears every object not in `skip` by 2 cm, then down. Returns the worst IK error."""
    sim = tw.sim
    p, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
    below = HAND_BELOW_SITE
    held = tw.ctx.get("held")
    if held:
        below = max(below, float(_site(tw)[2] - (tw.object_pos(held)[2] - SS.half_now(tw, held))))
    z_safe = max(float(goal[2]), _top_all(tw, skip=set(skip) | ({held} if held else set())) + below + 0.02)
    e = [0.0]
    if p[2] < z_safe - 0.005:
        e.append(sim.move_to(np.array([p[0], p[1], z_safe]), _t(step, 0.5), label=label))
        label = None
    far = float(np.linalg.norm(np.asarray(goal[:2]) - p[:2]))
    e.append(sim.move_to(np.array([goal[0], goal[1], z_safe]), _t(step, min(1.4, max(0.6, far / 0.25))), yaw=yaw, label=label))
    if goal[2] < z_safe - 0.005:
        e.append(sim.move_to(np.asarray(goal, float), _t(step, 0.6)))
    return float(max(e))


def _obstacles(tw: Twin, skip=()) -> list[tuple[np.ndarray, float, float]]:
    """(centre, half height, radius on the table) of every object not in `skip`."""
    out = []
    for o in tw.scene["objects"]:
        if o["id"] in skip:
            continue
        out.append((tw.object_pos(o["id"]), SS.half_now(tw, o["id"]), SS.footprint(o)))
    return out


def _path_hits(tw: Twin, qs: list, skip=(), below: float = HAND_BELOW_SITE) -> bool:
    """Would the hand (down to `below` under its grasp site) pass through an object on this joint-space path?"""
    sim = tw.sim
    base = sim.d.qpos.copy()
    obs = _obstacles(tw, skip)
    if not obs:
        return False
    for a, b in zip(qs[:-1], qs[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        for s in np.linspace(0.0, 1.0, 9)[1:]:
            p, _ = sim.ik.fk(a + s * (b - a), base)
            for c, h, r in obs:
                if math.hypot(p[0] - c[0], p[1] - c[1]) < r + 0.07 and p[2] - below < c[2] + h + 0.01:
                    return True
    return False


def _keyframes_over(tw: Twin, step: dict, q_goal, seconds: float, label: str | None = None, skip=()) -> None:
    """Joint-space move to q_goal (as the teachers play their keyframes); when that path would sweep the hand
    through an object, go straight up first, across above everything and down onto q_goal."""
    _, ik_near, play_keyframes, _, _ = _mods()
    sim = tw.sim
    held = tw.ctx.get("held")
    skip = set(skip) | ({held} if held else set())
    below = HAND_BELOW_SITE
    if held:
        below = max(below, float(_site(tw)[2] - (tw.object_pos(held)[2] - SS.half_now(tw, held))))
    if (tw.scene or {}).get("table") == "reach":
        _keyframes_around(tw, step, q_goal, seconds, label, skip, below)
        return
    if not _path_hits(tw, [sim.q_arm, q_goal], skip, below):
        play_keyframes(sim, [sim.q_arm, q_goal], [_t(step, seconds)], label=label)
        return
    base = sim.d.qpos.copy()
    p0, _ = sim.ik.fk(sim.q_arm, base)
    p1, _ = sim.ik.fk(np.asarray(q_goal, float), base)
    z = max(p0[2], p1[2], max(c[2] + h for c, h, _ in _obstacles(tw, skip)) + below + 0.03)
    q_up, _ = ik_near(sim, np.array([p0[0], p0[1], z]), (), sim.q_arm, tries=4)
    q_over, _ = ik_near(sim, np.array([p1[0], p1[1], z]), (), q_up, tries=4)
    play_keyframes(sim, [sim.q_arm, q_up, q_over, q_goal], [_t(step, 0.5), _t(step, seconds), _t(step, 0.6)],
                   label=label)


def _arm_touch(tw: Twin, qs: list, skip, n: int = 8) -> float:
    """How far (m) pib's arm and hand come inside MOVE_MARGIN of an object not in `skip` on the joint-space moves
    through qs (n samples a move, the start of the first left out); 0 when they keep that far everywhere."""
    ids = [o["id"] for o in tw.scene["objects"] if o["id"] not in skip]
    if not ids:
        return 0.0
    held = None
    if tw.ctx.get("held"):                           # the object in the hand moves with it
        hid = tw.ctx["held"]
        sp, sR = _site(tw), _site_R(tw)
        held = (hid, sR.T @ (tw.object_pos(hid) - sp), sR.T @ _R(tw, hid))
    worst = 0.0
    for a, b in zip(qs[:-1], qs[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        for t in np.linspace(0.0, 1.0, n + 1)[1:]:
            near = min(_clearances(tw, a + t * (b - a), ids, cap=MOVE_MARGIN, lift=MOVE_SAG, held=held).values())
            worst = max(worst, MOVE_MARGIN - near)
    return worst


def _keyframes_around(tw: Twin, step: dict, q_goal, seconds: float, label, skip, below: float) -> None:
    """_keyframes_over in a "layout": "anywhere" scene: the joint-space move if the whole arm and hand stay off every
    other object on it (checked densely); else straight up, across in short Cartesian steps with the hand's
    heading turning from start to goal, and down, checked the same way and higher until it is clear. 22 Nov,
    cloud: the way round planned on the grasp site alone, with free orientation and two far-apart keyframes, sagged
    over the dice (fingertips 1 cm into a die's top) and knocked them off their pads."""
    _, ik_near, play_keyframes, _, _ = _mods()
    sim = tw.sim
    q0, q1 = np.asarray(sim.q_arm, float).copy(), np.asarray(q_goal, float)
    direct = _arm_touch(tw, [q0, q1], skip, n=16)
    if direct < 1e-4:
        play_keyframes(sim, [q0, q1], [_t(step, seconds)], label=label)
        return
    base = sim.d.qpos.copy()
    p0, R0 = sim.ik.fk(q0, base)
    p1, R1 = sim.ik.fk(q1, base)
    tops = [c[2] + h for c, h, _ in _obstacles(tw, skip)]
    z0 = max(p0[2], p1[2], (max(tops) + below + 0.03) if tops else 0.0)
    best = None
    for extra in (0.0, 0.04, 0.08, 0.12):
        z = z0 + extra
        n = max(2, int(math.ceil(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / 0.04)))
        qs, q, err = [q0], q0, 0.0
        for k in range(n + 1):
            t = k / n
            x = R0[:, 0] * (1 - t) + R1[:, 0] * t
            zz = R0[:, 2] * (1 - t) + R1[:, 2] * t
            axes = [(0, x / np.linalg.norm(x), 1.0), (2, zz / np.linalg.norm(zz), 1.0)]
            q, e = ik_near(sim, np.array([p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), z]), axes, q,
                           tries=2)
            err = max(err, e)
            qs.append(q)
        qs.append(q1)
        touch = _arm_touch(tw, qs, skip, n=6)
        if best is None or (touch, err) < (best[0], best[1]):
            best = (touch, err, qs)
        if touch < 1e-4 and err < 0.015:
            break
    touch, err, qs = best
    if touch >= direct:                              # no better than the direct move: take that
        play_keyframes(sim, [q0, q1], [_t(step, seconds)], label=label)
        return
    n = len(qs) - 3
    times = [_t(step, 0.5)] + [_t(step, seconds / max(1, n))] * n + [_t(step, 0.6)]
    play_keyframes(sim, qs, times, label=label)


def _power_yaw(tw: Twin, points_for) -> tuple[float, bool]:
    """Smallest palm yaw (skills.YAWS order, as skills.pick_yaw) at which IK reaches every point that
    points_for(yaw) returns with the side-grasp orientation: the points may move with the yaw."""
    from pibsim import skills as SK
    from pibsim.robot import yaw_normal
    sim = tw.sim
    for th in SK.YAWS:
        axes = SK.grasp_axes(yaw_normal(th))
        if all(sim.ik.solve(np.asarray(p, float), axes, restarts=4, iters=150, qbase=sim.d.qpos.copy())[1]
               for p in points_for(th)):
            return float(th), True
    return 0.0, False


def _reach_power(tw: Twin, step: dict, oid: str) -> dict:
    from pibsim import skills as SK
    from pibsim.robot import yaw_normal
    sim = tw.sim
    up = np.array([0.0, 0.0, min(0.10, float(step.get("height_cm") or 11) / 100)])
    c0 = _power_point(tw, oid, 0.0)
    if step.get("turn_deg") is None:
        # a yaw at which the approach beside the object is reachable too, not only the grasp point (20 Nov:
        # 67 of the mug's 3000 demonstrations failed at "cannot reach beside mug"); else as before
        def pts(th):
            c, n = _power_point(tw, oid, th), yaw_normal(th)
            return [c - SK.APPROACH * n + up, c - SK.APPROACH * n, c, c + up]
        th, found = _power_yaw(tw, pts)
        if not found:
            th, found = SK.pick_yaw(sim, [c0, c0 + up])
    else:
        th, found = math.radians(float(step["turn_deg"])), True
    c = _power_point(tw, oid, th)
    n = yaw_normal(th)
    sim.grip = "power"
    beside = c - SK.APPROACH * n
    on_way = None
    if tw.ctx.pop("resume", False):                  # a correction round: already on the final approach?
        q_c, *_ = sim.solve(c, normal=n)
        _, R_c = sim.ik.fk(q_c, sim.d.qpos.copy())
        if _rot_angle(_site_R(tw), R_c) < RESUME_ANG:
            h = _site(tw)
            on_way = "in" if _near_segment(h, beside, c) else ("down" if _near_segment(h, beside + up, beside) else None)
    if on_way:
        sim.yaw = th
        e1 = 0.0
        e2 = 0.0 if on_way == "in" else sim.move_to(beside, _t(step, 0.6))
    else:
        e1 = _power_transit(tw, step, beside + up, th, skip={oid}, label="reach")
        e2 = sim.move_to(beside, _t(step, 0.6))
    cz = tw.object_pos(oid)[2]
    tw.ctx.update(reached=oid, grip="power", th=th, n=n, c=c, up=up, z_rest=float(cz),
                  site_above_bottom=float(c[2] - (cz - SS.half_now(tw, oid))))
    worst = float(max(e1, e2))
    if e2 > 0.02 or e1 > TRANSIT_TOL:            # beside the object exactly; on the way over, as carry
        return _fail(f"cannot reach beside {oid}: IK {worst * 1000:.0f} mm short", yaw_deg=yaw_deg(th))
    return _ok(grasp="power", yaw_deg=yaw_deg(th), ik_mm=round(worst * 1000, 1), heading_found=bool(found),
               **({"resumed": on_way} if on_way else {}))


def _grasp_power(tw: Twin, step: dict, oid: str) -> dict:
    sim = tw.sim
    e = sim.move_to(tw.ctx["c"], _t(step, 0.8), label="approach")
    sim.hand_to(float(step.get("close") or 1.0), _t(step, 0.85), label="grasp")
    tw.ctx["held"] = oid
    if e > 0.02:
        return _fail(f"cannot reach around {oid}: IK {e * 1000:.0f} mm short")
    return _ok(grasp="power")


def _lift_power(tw: Twin, step: dict, oid: str) -> dict:
    sim = tw.sim
    h = float(step.get("height_cm") or 8) / 100
    e = tw.sim.move_to(tw.ctx["c"] + np.array([0.0, 0.0, h]), _t(step, 0.8), label="lift")
    tw.ctx["lift_h"] = h
    if e > 0.02:
        return _fail(f"cannot lift {oid} that high: IK {e * 1000:.0f} mm short")
    return _after_lift(tw, step, oid)


def _after_lift(tw: Twin, step: dict, oid: str) -> dict:
    p = tw.object_pos(oid)
    rise = float(p[2] - tw.ctx["z_rest"])
    off = p - _site(tw)
    tw.ctx["off"] = off
    tw.ctx["off_R"] = _site_R(tw)
    if rise < 0.02:
        tw.ctx["held"] = None
        return _fail(f"{oid} stayed where it was (lifted {rise * 1000:.0f} mm): the grasp missed or slipped",
                     lifted_mm=round(rise * 1000, 1))
    return _ok(lifted_mm=round(rise * 1000, 1), in_hand_mm=round(float(np.linalg.norm(off)) * 1000, 1),
               tilt_deg=round(math.degrees(math.acos(max(-1.0, min(1.0, abs(_R(tw, oid)[2, 2]))))), 1))


def _dropped(tw: Twin, oid: str) -> bool:
    """Whether the held object moved more than DROP_MOVE in the hand since the lift, measured in the hand's frame:
    a hand that turns on the way turns what it holds with it (22 Nov: a 7.3 cm die held 4-6 cm from the grasp site
    and turned 35 degrees toward its pad counted as dropped while still in the hand)."""
    off = tw.ctx.get("off")
    if off is None:
        return False
    now = tw.object_pos(oid) - _site(tw)
    R0 = tw.ctx.get("off_R")
    if R0 is not None:
        return float(np.linalg.norm(_site_R(tw).T @ now - R0.T @ off)) > DROP_MOVE
    return float(np.linalg.norm(now - off)) > DROP_MOVE


# ---- blocks ----------------------------------------------------------------------------------------------------
def reach(tw: Twin, step: dict) -> dict:
    oid = step["object"]
    if tw.ctx.get("held"):
        return _fail(f"the hand still holds {tw.ctx['held']}")
    grip, why = _choose_grasp(tw, oid, step.get("grasp"))
    if grip is None:
        return _fail(why)
    return (_reach_pinch if grip == "pinch" else _reach_power)(tw, step, oid)


def grasp(tw: Twin, step: dict) -> dict:
    oid = step["object"]
    if tw.ctx.get("reached") != oid:
        r = reach(tw, {"object": oid, "grasp": step.get("grasp"), "height_cm": 11, "turn_deg": None,
                       "speed": step.get("speed")})
        if not r["ok"]:
            return r
    asked = step.get("grasp")
    if asked not in (None, "auto") and asked != tw.ctx["grip"]:
        return _fail(f"reached {oid} for the {tw.ctx['grip']} grasp, not {asked}")
    return (_grasp_pinch if tw.ctx["grip"] == "pinch" else _grasp_power)(tw, step, oid)


def lift(tw: Twin, step: dict) -> dict:
    oid = tw.ctx.get("held")
    if oid is None:
        return _fail("lift: the hand holds nothing")
    return (_lift_pinch if tw.ctx["grip"] == "pinch" else _lift_power)(tw, step, oid)


def pick(tw: Twin, step: dict) -> dict:
    """reach + grasp + lift."""
    r = reach(tw, {"object": step["object"], "grasp": step.get("grasp"), "height_cm": step.get("lift_cm", 11),
                   "turn_deg": step.get("turn_deg"), "speed": step.get("speed")})
    if not r["ok"]:
        return r
    g = grasp(tw, {"object": step["object"], "grasp": step.get("grasp"), "close": 1.0, "speed": step.get("speed")})
    if not g["ok"]:
        return g
    li = lift(tw, {"height_cm": step.get("lift_cm", 11 if tw.ctx["grip"] == "pinch" else 8), "speed": step.get("speed")})
    return {"ok": li["ok"], "reason": li["reason"], "info": {**r["info"], **g["info"], **li["info"]}}


def _site_for(tw: Twin, dst: np.ndarray, y: float, ref_yaw: float) -> np.ndarray:
    """Pinch: the grasp-site target that puts the held object's centre on dst when the hand heads y (the
    object's offset in the hand measured now, turned with the hand), as in sort.pick_place_cube."""
    S, *_ = _mods()
    off = tw.object_pos(tw.ctx["held"]) - _site(tw)
    cth, sth = math.cos(y - ref_yaw), math.sin(y - ref_yaw)
    od = np.array([cth * off[0] - sth * off[1], sth * off[0] + cth * off[1], off[2]])
    gp = dst - od
    gp[2] = max(gp[2], S.grasp_point(dst + np.array([0.0, 0.0, tw.ctx.get("dz_grip", 0.0)]), y)[2] - 0.004)
    return gp


def _power_place(tw: Twin, dst: np.ndarray, hi: np.ndarray | None = None,
                 th_fixed: float | None = None) -> tuple[float, np.ndarray]:
    """Side grasp: palm yaw and grasp-site target that put the held object's centre on dst (skills.py:
    the object's offset from the site, turned with the palm yaw, taken out of the target). The yaw must reach
    the place, the lift height above it and, when given, the carry height `hi` above it: on 20 Nov 267 of the
    mug's 3000 demonstrations chose a yaw that reached 8 cm above the coaster but not the 11 cm the carry goes
    to ("cannot reach above coaster", 2 cm short) while another yaw reached both. th_fixed keeps a yaw."""
    from pibsim import skills as SK
    oid = tw.ctx["held"]
    site = _site(tw)
    off = tw.object_pos(oid) - site
    th_p = tw.ctx["th"]
    up = np.array([0.0, 0.0, SK.LIFT])

    def at(th: float) -> np.ndarray:
        c, s = math.cos(th - th_p), math.sin(th - th_p)
        od = np.array([c * off[0] - s * off[1], s * off[0] + c * off[1]])
        return np.array([dst[0] - od[0], dst[1] - od[1], dst[2] - off[2]])

    if th_fixed is not None:
        return float(th_fixed), at(float(th_fixed))
    th_d, found = _power_yaw(tw, lambda th: [at(th), at(th) + up] + ([at(th) + hi] if hi is not None else []))
    if found:
        return th_d, at(th_d)
    place = np.array([dst[0], dst[1], dst[2] - off[2]])           # as before 20 Nov
    th_d, _ = SK.pick_yaw(tw.sim, [place, place + up])
    for _ in range(2):
        place = at(th_d)
        th_d, _ = SK.pick_yaw(tw.sim, [place, place + up])
    return th_d, place


def carry(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, tilt_axes, _ = _mods()
    sim, oid = tw.sim, tw.ctx.get("held")
    if oid is None:
        return _fail("carry: the hand holds nothing")
    if SS.place_spec(tw, step["to"]).get("object") == oid:
        return _fail(f"{step['to']} belongs to {oid} itself")
    hi = np.array([0.0, 0.0, float(step.get("height_cm") or 11) / 100])
    dst = place_target(tw, step["to"], oid, 0.006)
    if tw.ctx["grip"] == "power":
        from pibsim.robot import yaw_normal
        th_d, place = _power_place(tw, dst, hi)
        e = _power_transit(tw, step, place + hi, th_d, label="carry")
        tw.ctx.update(to=step["to"], th_d=th_d, n_d=yaw_normal(th_d), place=place, hi_p=hi)
        if _dropped(tw, oid):
            tw.ctx["held"] = None
            return _fail(f"{oid} dropped on the way to {step['to']}")
        # the worst IK error is on the way over (the hand dips up to ~2 cm below z_safe, which keeps 2 cm over
        # every object); 20 Nov: the mug's 267 "cannot reach above coaster" refusals at 20-23 mm short were
        # placed fine when let through (5 of 5). The place step and the success test decide.
        if e > TRANSIT_TOL:
            return _fail(f"cannot reach above {step['to']}: IK {e * 1000:.0f} mm short")
        return _ok(yaw_deg=yaw_deg(th_d), ik_mm=round(e * 1000, 1))
    yaw = tw.ctx["yaw"]
    if (tw.scene or {}).get("table") == "reach":     # the yaw plan_order counted on above the place
        pxy = place_xy(tw, step["to"])
        gz = tw.ctx.get("z_rest", float(dst[2])) + tw.ctx.get("dz_grip", 0.0) + 0.006
        e_p, yaw_p, _ = _pinch_pose(tw, np.array([pxy[0], pxy[1], gz]), _pinch_fine(tw, oid), q_ref=tw.ctx["q_hi"])
        found = e_p < 0.008
    else:
        yaw_p, found = S.top_yaw(sim, lambda y: [_site_for(tw, dst, y, yaw), _site_for(tw, dst, y, yaw) + hi],
                                 q_ref=tw.ctx["q_hi"])
    axp = tilt_axes(yaw_p, S.TOP)
    gp = _site_for(tw, dst, yaw_p, yaw)
    q_phi, err = ik_near(sim, gp + hi, axp, tw.ctx["q_hi"], tries=8)
    ref = SS.place_spec(tw, step["to"]).get("object")
    _keyframes_over(tw, step, q_phi, 1.2, label="carry", skip={ref} if ref else ())
    sim.yaw = yaw_p
    tw.ctx.update(to=step["to"], dst=dst, yaw_p=yaw_p, axp=axp, q_phi=q_phi, hi_p=hi)
    if _dropped(tw, oid):
        tw.ctx["held"] = None
        return _fail(f"{oid} dropped on the way to {step['to']}")
    if err > 0.02:
        return _fail(f"cannot reach above {step['to']}: IK {err * 1000:.0f} mm short")
    return _ok(yaw_deg=yaw_deg(yaw_p), heading_found=bool(found))


def place(tw: Twin, step: dict) -> dict:
    S, ik_near, play_keyframes, _, _ = _mods()
    sim, oid = tw.sim, tw.ctx.get("held")
    if oid is None:
        return _fail("place: the hand holds nothing")
    if tw.ctx.get("to") != step["to"]:
        r = carry(tw, {"to": step["to"], "height_cm": 11, "speed": step.get("speed")})
        if not r["ok"]:
            return r
    clearance = float(step.get("clearance_mm", 6)) / 1000
    dst = place_target(tw, step["to"], oid, clearance)
    if tw.ctx["grip"] == "power":
        th_d, pl = _power_place(tw, dst, th_fixed=tw.ctx.get("th_d") if tw.ctx.get("to") == step["to"] else None)
        e = sim.move_to(pl, _t(step, 0.8), yaw=th_d, label="place")
        tw.ctx.update(place=pl, th_d=th_d, pre=tw.object_pos(oid), dst=dst)
        pre = tw.ctx["pre"]
        return _ok(above_place_mm=round(float(np.hypot(*(pre[:2] - dst[:2]))) * 1000, 1),
                   height_gap_mm=round(float(pre[2] - dst[2]) * 1000, 1), ik_mm=round(float(e) * 1000, 1))
    up = np.array([0.0, 0.0, S.LIFT])
    yaw_p, axp = tw.ctx["yaw_p"], tw.ctx["axp"]
    gp = _site_for(tw, dst, yaw_p, yaw_p)           # measure again above the place
    q_pup, _ = ik_near(sim, gp + up, axp, tw.ctx["q_phi"], tries=1)
    q_pg, err = ik_near(sim, gp, axp, q_pup, tries=1)
    play_keyframes(sim, [sim.q_arm, q_pup, q_pg], [_t(step, 0.4), _t(step, 0.6)], label="place")
    pre = tw.object_pos(oid)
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
    if tw.ctx.get("grip") == "power" and tw.ctx.get("place") is not None:
        from pibsim import skills as SK
        n_d = tw.ctx.get("n_d")
        back = tw.ctx["place"] - SK.APPROACH * n_d
        sim.move_to(back, _t(step, 0.6), label="retreat")
        sim.move_to(back + np.array([0.0, 0.0, h]), _t(step, 0.5))
        tw.ctx.update(place=None)
        return _ok()
    if tw.ctx.get("q_pup") is not None and tw.ctx.get("q_phi") is not None and abs(h - float(tw.ctx["hi_p"][2])) < 1e-6:
        play_keyframes(sim, [sim.q_arm, tw.ctx["q_pup"], tw.ctx["q_phi"]], [_t(step, 0.3), _t(step, 0.4)], label="retreat")
    else:
        p, _ = sim.ik.fk(sim.q_arm, sim.d.qpos.copy())
        q_up, _ = ik_near(sim, p + np.array([0.0, 0.0, h]), (), sim.q_arm, tries=4)
        play_keyframes(sim, [sim.q_arm, q_up], [_t(step, 0.6)], label="retreat")
    tw.ctx.update(q_pup=None, q_pg=None)
    return _ok()


def hold(tw: Twin, step: dict) -> dict:
    tw.sim.hold(float(step.get("seconds") or 1.0), label="hold")
    oid = tw.ctx.get("held")
    if oid and _dropped(tw, oid):
        tw.ctx["held"] = None
        return _fail(f"{oid} slipped out of the hand while holding")
    return _ok()


def _home(tw: Twin, step: dict, label: str = "ready") -> None:
    """Back to the ready pose every demonstration starts from, over the objects (never through them)."""
    _, _, _, _, Q_READY_R = _mods()
    if np.abs(np.asarray(tw.sim.q_arm) - Q_READY_R).max() > 0.03:
        _keyframes_over(tw, step, Q_READY_R, 1.0, label=label)
    tw.sim.yaw = 0.0
    tw.ctx.update(reached=None, to=None)


def ready(tw: Twin, step: dict) -> dict:
    _home(tw, step)
    return _ok()


# ---- pushing -------------------------------------------------------------------------------------------------
PALM_LEAD = -0.040            # the open hand's finger faces are 4 cm behind the side-grasp site (measured)
BACK_LEAD = 0.073             # the back of the hand is 7.3 cm ahead of the site when it leads (measured)
PUSH_GAP = 0.03               # the hand comes down this far from the object before a stroke
PUSH_SPEED = 0.08             # m/s along the stroke
PUSH_MAX_DEG = 45.0           # strokes within this angle of pib's left or right (side-grasp palm yaws)


def _push_dir(target_xy, c) -> tuple[np.ndarray, float]:
    d = np.asarray(target_xy, float) - np.asarray(c[:2], float)
    dist = float(np.linalg.norm(d))
    return (d / dist if dist > 1e-9 else np.array([1.0, 0.0])), dist


def _reach_out(o: dict, u: np.ndarray, R: np.ndarray) -> float:
    """How far the object reaches from its centre along u (table plane)."""
    if o["shape"] == "sphere" or (o["radius"] and abs(R[2, 2]) > 0.9):
        return float(o["radius"] or o["half"][0])
    half = np.asarray(o["half"], float)
    return float(sum(abs(float(np.dot(R[:2, i], u))) * half[i] for i in range(3)))


def _stroke_plan(tw: Twin, oid: str, target_xy, ang_deg: float) -> dict | None:
    """Start and end of the grasp site for a stroke along ang_deg, or None when pib cannot hold the hand so."""
    from pibsim import skills as SK
    from pibsim.robot import grasp_axes, yaw_normal
    o = SS.object_spec(tw, oid)
    c = tw.object_pos(oid)
    u = np.array([math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))])
    if abs(ang_deg) <= PUSH_MAX_DEG:
        th, lead, face = math.radians(ang_deg), PALM_LEAD, "palm"
    elif abs(ang_deg) >= 180 - PUSH_MAX_DEG:
        th, lead, face = math.radians(ang_deg - math.copysign(180, ang_deg)), BACK_LEAD, "back"
    else:
        return None
    r_o = _reach_out(o, u, _R(tw, oid))
    z = c[2] - SS.half_now(tw, oid) + HAND_BELOW_SITE + 0.002
    u3 = np.r_[u, 0.0]
    start = np.array([c[0], c[1], z]) - (r_o + lead + PUSH_GAP) * u3
    along = float(np.dot(np.asarray(target_xy) - c[:2], u))
    end = np.array([c[0], c[1], z]) + (along - r_o - lead) * u3
    worst = 0.0
    for pt in (start, end):
        _, _, ep, _ = tw.sim.ik.solve(pt, grasp_axes(yaw_normal(th)), restarts=4, iters=150, qbase=tw.sim.d.qpos.copy())
        worst = max(worst, float(ep))
    return {"th": th, "u": u3, "start": start, "end": end, "face": face, "ik": worst, "ang": ang_deg}


def _stroke(tw: Twin, step: dict, oid: str, target_xy) -> dict:
    """One straight push toward target_xy with the open hand held like the side grasp: the palm leads toward
    pib's left, the back of the hand toward its right. When pib cannot hold its hand along the exact line it
    pushes along the nearest line it can (the next stroke re-aims)."""
    sim = tw.sim
    c = tw.object_pos(oid)
    u, _ = _push_dir(target_xy, c)
    ang = math.degrees(math.atan2(u[1], u[0]))
    plan = None
    for k in range(0, 3):                     # the exact line, else at most 15 degrees off it (re-aimed next stroke)
        for a in ((ang,) if k == 0 else (ang - 7.5 * k, ang + 7.5 * k)):
            a = (a + 180) % 360 - 180
            pl = _stroke_plan(tw, oid, target_xy, a)
            if pl and pl["ik"] < 0.01:
                plan = pl
                break
        if plan:
            break
    if plan is None:
        side = "away from" if u[1] < 0 else "toward"
        return _fail(f"pib's right hand cannot push {oid} that way here ({ang:.0f} degrees, {side} pib): held like the "
                     f"side grasp it pushes toward its left with the palm (about -20 to +45 degrees, less on the left of "
                     f"the table) or toward its right with the back of the hand")
    sim.grip = "power"
    if sim.hand_state > 0.05:
        sim.hand_to(0.0, _t(step, 0.4))
    up = np.array([0.0, 0.0, 0.08])
    e = [_power_transit(tw, step, plan["start"] + up, plan["th"], label="push: over")]
    e.append(sim.move_to(plan["start"], _t(step, 0.6)))
    stroke = float(np.linalg.norm(plan["end"][:2] - plan["start"][:2]))
    e.append(sim.move_to(plan["end"], _t(step, max(0.6, stroke / PUSH_SPEED)), label="push"))
    back = plan["end"] - 0.03 * plan["u"]
    sim.move_to(back, _t(step, 0.4))
    sim.move_to(back + up, _t(step, 0.5))
    tw.ctx.update(grip="power", reached=None, place=None)
    return _ok(direction_deg=round(plan["ang"], 1), wanted_deg=round(ang, 1), ik_mm=round(float(max(e)) * 1000, 1),
               face=plan["face"])


def push(tw: Twin, step: dict) -> dict:
    """Push an object across the table onto a place (pad or coaster) or by a distance in a direction, in up
    to `strokes` straight strokes, re-aiming between them (the teacher sees the true position)."""
    oid = step["object"]
    if tw.ctx.get("held"):
        return _fail(f"the hand still holds {tw.ctx['held']}")
    if SS.object_spec(tw, oid)["fixed"]:
        return _fail(f"{oid} is fixed to the table")
    c0 = tw.object_pos(oid)
    if step.get("to"):
        p = SS.place_spec(tw, step["to"])
        if p["kind"] not in ("pad", "coaster"):
            return _fail(f"push goes onto a pad or coaster, not {p['kind'].replace('_', ' ')}")
        target = np.asarray(p["xy"], float)
        tol = p["size"] / 2 * 0.6
    else:
        a = math.radians(float(step.get("direction_deg") or 0.0))
        target = c0[:2] + float(step.get("distance_cm") or 10) / 100 * np.array([math.cos(a), math.sin(a)])
        tol = 0.015
    info: dict = {}
    for k in range(int(step.get("strokes") or 3)):
        r = _stroke(tw, step, oid, target)
        info[f"stroke_{k + 1}"] = r["info"]
        if not r["ok"]:
            return {"ok": False, "reason": r["reason"], "info": info}
        err = float(np.linalg.norm(tw.object_pos(oid)[:2] - target))
        info["error_mm"] = round(err * 1000, 1)
        if err < tol:
            break
    tw.ctx["pushed"] = oid
    return _ok(**info)


# ---- turning over --------------------------------------------------------------------------------------------
# Hand poses where pib's right arm turns a side-held object over in one continuous motion, found offline by IK
# over a grid of positions, heights and palm yaws (every 10 degrees warm-started, no joint jumping more than
# 0.6 rad), with the lowest height the turned-over hand then reaches at the same spot (18 Nov 2026; pib's arm
# does not change, so the search does not run per layout). (x, y, height above the table, palm yaw in degrees,
# tilt sign, lowest set-down height of the grasp site.)
FLIP_POSES = [
    (-0.44, -0.36, 0.14, 7.5, 1, 0.07), (-0.44, -0.36, 0.16, 7.5, 1, 0.07), (-0.4, -0.36, 0.14, 15.0, 1, 0.09),
    (-0.46, -0.34, 0.14, 7.5, 1, 0.09), (-0.3, -0.36, 0.14, 30.0, 1, 0.09), (-0.4, -0.36, 0.16, 15.0, 1, 0.09),
    (-0.46, -0.34, 0.16, 7.5, 1, 0.09), (-0.36, -0.36, 0.16, 22.5, 1, 0.09), (-0.3, -0.36, 0.16, 30.0, 1, 0.09),
    (-0.44, -0.32, 0.14, 15.0, 1, 0.1), (-0.42, -0.34, 0.14, 15.0, 1, 0.1), (-0.34, -0.36, 0.14, 22.5, 1, 0.1),
    (-0.28, -0.36, 0.14, 30.0, 1, 0.1), (-0.44, -0.32, 0.16, 15.0, 1, 0.1), (-0.42, -0.34, 0.16, 15.0, 1, 0.1),
    (-0.38, -0.34, 0.16, 22.5, 1, 0.1), (-0.34, -0.36, 0.16, 22.5, 1, 0.1), (-0.28, -0.36, 0.16, 30.0, 1, 0.1),
    (-0.4, -0.3, 0.14, 22.5, 1, 0.11), (-0.38, -0.32, 0.14, 22.5, 1, 0.11), (-0.42, -0.28, 0.14, 22.5, 1, 0.11),
    (-0.44, -0.3, 0.14, 15.0, 1, 0.11), (-0.34, -0.32, 0.14, 30.0, 1, 0.11), (-0.36, -0.34, 0.14, 22.5, 1, 0.11),
]
FLIP_STEP_DEG = 10.0
FLIP_DROP_MAX = 0.035         # let a turned object go at most this high above the table (a cup lands on its rim)
# Where the turned-over hand gets lowest (3 cm site height, same search): (x, y, palm yaw deg). After the turn the
# hand carries the object there at the turning height, turning its palm yaw on the way, then goes straight down.
SET_DOWN_SPOTS = [(-0.40, -0.30, 30.0), (-0.42, -0.26, 30.0), (-0.40, -0.36, 22.5), (-0.36, -0.32, 37.5)]


def _flip_keyframes(tw: Twin, pose) -> list | None:
    """IK keyframes of the turn at one of FLIP_POSES (checked again here), or None."""
    from pibsim.pour import tilt_axes
    sim = tw.sim
    x, y, h, yd, sign, _ = pose
    pos, yaw = np.array([x, y, SS.TABLE_Z + h]), math.radians(yd)
    q, ok, ep, _ = sim.ik.solve(pos, tilt_axes(yaw, 0.0), q0=sim.q_arm, qbase=sim.d.qpos.copy(), restarts=8, iters=200)
    if ep > 0.006:
        return None
    qs = [q]
    for k in range(1, int(180 / FLIP_STEP_DEG) + 1):
        q2, ok2, ep2, _ = sim.ik.solve(pos, tilt_axes(yaw, sign * math.radians(k * FLIP_STEP_DEG)), q0=qs[-1],
                                       qbase=sim.d.qpos.copy(), restarts=0, iters=200)
        if ep2 > 0.008 or np.max(np.abs(q2 - qs[-1])) > 0.6:
            return None
        qs.append(q2)
    return qs


def turn_over(tw: Twin, step: dict) -> dict:
    """Turn the held object upside down (side grasp: a cup, bottle or tall box) and set it down on the table
    where it was turned. pib has one wrist axis, so the turn happens at one of the hand poses where the whole
    180 degrees fit in the joints' ranges (FLIP_POSES); the block takes the one that turns the object clear of
    the table and sets it down lowest."""
    _, _, play_keyframes, _, _ = _mods()
    from pibsim.pour import tilt_axes
    from pibsim.robot import yaw_normal
    sim, oid = tw.sim, tw.ctx.get("held")
    if oid is None:
        return _fail("turn over: the hand holds nothing (pick the object first)")
    if tw.ctx.get("grip") != "power":
        return _fail("turn over needs the side grasp (power grip); the pinch cannot turn an object over")
    o = SS.object_spec(tw, oid)
    c, h = tw.object_pos(oid), SS.half_now(tw, oid)
    site = _site(tw)
    if tw.ctx.get("off") is None:              # grasped but not lifted: where it sits in the hand now
        tw.ctx["off"] = c - site
        tw.ctx["off_R"] = _site_R(tw)
    below, above = float(site[2] - (c[2] - h)), float((c[2] + h) - site[2])
    r = float(o["radius"] or max(o["half"][0], o["half"][1]))
    swing = math.hypot(max(below, above), r)                 # the object's farthest point from the site
    clearance = float(step.get("clearance_mm", 6)) / 1000
    need_down = above + clearance                            # site height when the old top touches the table
    best, why = None, "no turning pose clears the table for this object"
    for pose in sorted(FLIP_POSES, key=lambda p: (max(0.0, p[5] - need_down), p[2])):
        if pose[2] < swing + 0.02:
            continue
        if pose[5] - need_down > FLIP_DROP_MAX:
            why = (f"after turning, pib's hand gets no lower than {pose[5] * 100:.0f} cm: {oid} would drop "
                   f"{(pose[5] - need_down) * 100:.1f} cm (at most {FLIP_DROP_MAX * 100:.1f} cm)")
            break
        qs = _flip_keyframes(tw, pose)
        if qs is not None:
            best = (pose, qs)
            break
    if best is None:
        return _fail(f"cannot turn {oid} over: {why}")
    (x, y, hz, yd, sign, low), qs = best
    th = math.radians(yd)
    e = _power_transit(tw, step, np.array([x, y, SS.TABLE_Z + hz]), th, label="to the turning pose")
    play_keyframes(sim, [sim.q_arm] + qs[1:], [_t(step, 3.6) / (len(qs) - 1)] * (len(qs) - 1), label="turn over")
    if float(np.linalg.norm(tw.object_pos(oid) - _site(tw))) > float(np.linalg.norm(tw.ctx["off"])) + 0.04:
        tw.ctx["held"] = None
        return _fail(f"{oid} fell out of the hand while turning")
    # carry it, upside down, to a spot where the turned hand gets low enough, turning the palm yaw on the way
    site = _site(tw)
    r_obj = SS.footprint(o)
    others = _obstacles(tw, skip={oid})
    path = None
    for sx, sy, syd in SET_DOWN_SPOTS:
        if any(math.hypot(sx - cc[0], sy - cc[1]) < r_obj + rr + 0.04 for cc, _, rr in others):
            continue
        keys, qq, ok = [sim.q_arm.copy()], sim.q_arm.copy(), True
        for f in np.linspace(0.0, 1.0, 11)[1:]:
            pt = np.array([site[0] + f * (sx - site[0]), site[1] + f * (sy - site[1]), site[2]])
            yy = math.radians(yd + f * (syd - yd))
            q2, e2 = _ik_axes(tw, pt, tilt_axes(yy, sign * math.pi), qq)
            if e2 > 0.006 or np.max(np.abs(q2 - qq)) > 0.4:
                ok = False
                break
            keys.append(q2)
            qq = q2
        if ok:
            path = (keys, math.radians(syd))
            break
    if path is not None:
        play_keyframes(sim, path[0], [_t(step, 1.4) / (len(path[0]) - 1)] * (len(path[0]) - 1), label="carry turned over")
        th = path[1]
    # set it down: the old top now faces the table
    c, h = tw.object_pos(oid), SS.half_now(tw, oid)
    site = _site(tw)
    gap = float(site[2] - (c[2] - h))
    axes_inv = tilt_axes(th, sign * math.pi)
    z_goal = SS.TABLE_Z + gap + clearance
    # straight down in 4 mm steps (IK warm-started step by step) as far as the arm goes
    keys, q, z, err = [sim.q_arm.copy()], sim.q_arm.copy(), float(site[2]), 0.0
    from pibsim import sort as S
    while z > z_goal + 1e-4:
        z = max(z_goal, z - 0.004)
        q2, e2 = _ik_axes(tw, np.array([site[0], site[1], z]), axes_inv, q)
        if e2 > 0.005 or np.max(np.abs(q2 - q)) > 0.3 or S.arm_table_clearance(sim, q2) < 0.002:
            break                                   # out of reach, or the arm would touch the table
        keys.append(q2)
        q, err = q2, max(err, float(e2))
    if len(keys) > 1:
        play_keyframes(sim, keys, [_t(step, 1.0) / (len(keys) - 1)] * (len(keys) - 1), label="set down")
    sim.hold(_t(step, 0.2))
    drop = float((tw.object_pos(oid)[2] - SS.half_now(tw, oid)) - SS.TABLE_Z)
    if drop > FLIP_DROP_MAX:
        sim.hand_to(0.0, _t(step, 0.6), label="release")
        tw.ctx["held"] = None
        _home(tw, step)
        return _fail(f"after turning {oid} over pib's hand got no closer than {drop * 100:.1f} cm to the table "
                     f"(at most {FLIP_DROP_MAX * 100:.1f} cm to let go)", turn_pose=[x, y, hz])
    sim.hand_to(0.0, _t(step, 0.6), label="release")
    tw.ctx["held"] = None
    sim.hold(_t(step, 0.3))
    # away from the object (the palm faces the other way now), up, turn the hand back, home
    n_now = -yaw_normal(th)
    p_now = _site(tw)
    away = p_now - 0.07 * n_now
    q_away, _ = _ik_axes(tw, away, axes_inv, sim.q_arm)
    play_keyframes(sim, [sim.q_arm, q_away], [_t(step, 0.6)], label="away")
    q_up, _ = _ik_axes(tw, away + np.array([0.0, 0.0, 0.10]), axes_inv, sim.q_arm)
    play_keyframes(sim, [sim.q_arm, q_up], [_t(step, 0.6)])
    q_back, _ = _ik_axes(tw, away + np.array([0.0, 0.0, 0.10]), tilt_axes(th, 0.0), sim.q_arm)
    back = [sim.q_arm.copy(), q_back]
    play_keyframes(sim, back, [_t(step, 1.6)], label="turn the hand back")
    tw.ctx.update(grip="power", reached=None, place=None, to=None)
    return _ok(turn_pose=[x, y, hz], yaw_deg=round(yd, 1), released_above_table_mm=round(drop * 1000, 1),
               ik_mm=round(float(max(e, err)) * 1000, 1), set_down_low_cm=low * 100)


def _ik_axes(tw: Twin, pos, axes, q_ref):
    from pibsim.pour import ik_near
    return ik_near(tw.sim, np.asarray(pos, float), axes, q_ref, tries=4)

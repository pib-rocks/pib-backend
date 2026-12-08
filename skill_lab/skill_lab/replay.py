"""Replay files for the tab's 3D view: every body's world pose per frame of a MuJoCo run.

The robot is drawn with the same robot model as Cerebra's Movement tab (/api/robot-model): its 47
links have the twin's body names and identical frames (checked joint by joint: 0.0 mm, 0.0 deg), so
the viewer places each link's GLB at the recorded body pose. Objects (cubes) and the static scene
(table, pads) are drawn from the primitive shapes listed here. The head camera's pose per frame lets
the viewer show what pib's simulated OAK-D Lite saw, and a yellow pin per object shows where the camera
told the robot the object is (the estimate the network or the teacher got, held until the next result):
the gap between pin and object is the camera's error. Each frame also keeps both arms' joint angles (the
viewer graphs q and derives speed and acceleration) and the hands' grasp sites (hand-to-object distances).
"""

from __future__ import annotations

import base64
import gzip
import json
import math
from pathlib import Path

import numpy as np


def _hex(rgba) -> str:
    r, g, b = (int(max(0, min(1, float(v))) * 255) for v in rgba[:3])
    return f"#{r:02x}{g:02x}{b:02x}"


def _mat_to_quat(R: np.ndarray) -> np.ndarray:
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def _b64(arr: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(arr, dtype="<f4").tobytes()).decode("ascii")


PIN = "camera_estimate"          # body name prefix of the estimate pins (not a twin body)
PIN_COLOR = "#ffc400"
PIN_TOP = 0.16                  # m above the estimate: clears a 30 cm tall object's top


STALE_S, MOVED_M = 1.0, 0.02    # an estimate older than this, of an object moved more than this since: hidden


def _pins(sim, times: np.ndarray, to_centre=None, body_pos=None):
    """(body names, poses [frames, pins, 7], shapes) of the camera's estimate pins at the replay's frame
    times: each object's latest delivered estimate at or before the frame (below the floor before the first
    one, and once the estimate is old and the object has moved away from where it was measured: the teacher
    looks once and then carries the object). Hand markers are left out (the hand is drawn where it is).
    body_pos(name): the object's recorded positions [frames, 3], or None."""
    trace = [e for e in (getattr(sim, "cam_trace", None) or []) if not str(e[1]).startswith("marker")]
    names = sorted({e[1] for e in trace})
    if not names:
        return [], np.zeros((len(times), 0, 7), np.float32), []
    poses = np.zeros((len(times), len(names), 7), np.float32)
    poses[:, :, 2] = -5.0
    poses[:, :, 3] = 1.0
    for j, n in enumerate(names):
        ts = np.array([e[0] for e in trace if e[1] == n])
        ps = []
        for e in trace:
            if e[1] != n:
                continue
            p = e[2]
            if to_centre is not None:
                try:
                    p = to_centre(n, p)
                except Exception:
                    pass
            ps.append(np.asarray(p, float))
        ps = np.array(ps)
        k = np.searchsorted(ts, times + 1e-9, side="right") - 1
        seen = k >= 0
        bp = body_pos(n) if body_pos is not None else None
        if bp is not None:                          # where the object was when each estimate was taken
            at = np.clip(np.searchsorted(times, ts, side="left"), 0, len(times) - 1)
            kk = np.clip(k, 0, None)
            moved = np.linalg.norm(bp - bp[at[kk]], axis=1) > MOVED_M
            old = (times - ts[kk]) > STALE_S
            seen &= ~(moved & old)
        poses[seen, j, :3] = ps[k[seen]]
    bodies = [f"{PIN}:{n}" for n in names]
    shapes = []
    for b in bodies:
        shapes.append({"name": f"{PIN}_stem", "body": b, "shape": "cylinder", "size": [0.0022, PIN_TOP / 2, 0.0],
                       "pos": [0.0, 0.0, PIN_TOP / 2], "quat": [1.0, 0.0, 0.0, 0.0], "color": PIN_COLOR,
                       "movable": True})
        shapes.append({"name": f"{PIN}_head", "body": b, "shape": "sphere", "size": [0.009, 0.0, 0.0],
                       "pos": [0.0, 0.0, PIN_TOP], "quat": [1.0, 0.0, 0.0, 0.0], "color": PIN_COLOR,
                       "movable": True})
        shapes.append({"name": f"{PIN}_dot", "body": b, "shape": "sphere", "size": [0.006, 0.0, 0.0],
                       "pos": [0.0, 0.0, 0.0], "quat": [1.0, 0.0, 0.0, 0.0], "color": PIN_COLOR,
                       "movable": True})
    return bodies, poses, shapes


SITES = ("grasp_right", "grasp_left")      # the hands' grasp sites, per frame


def _arm_joints(m) -> list[tuple[str, str, int]]:
    """(joint, arm, qpos address) of both arms' six joints, in pibsim.ik.ARM order, as far as the model has them."""
    try:
        from pibsim.ik import ARM
    except Exception:
        return []
    out = []
    for side in ("right", "left"):
        for name in ARM.get(side, []):
            try:
                j = m.joint(name)
            except KeyError:
                continue
            out.append((name, side, int(m.jnt_qposadr[j.id])))
    return out


def _site_ids(m) -> list[tuple[str, int]]:
    out = []
    for name in SITES:
        try:
            out.append((name, int(m.site(name).id)))
        except KeyError:
            continue
    return out


def target_of(program: dict | None) -> dict | None:
    """The object and place a program works on, with where the place is (a pad's or coaster's xy, or the object
    it is on or in), for the viewer's distances; None for programs without one target."""
    t = (program or {}).get("target")
    if not isinstance(t, dict) or not t.get("object"):
        return None
    out = {"object": t.get("object"), "place": t.get("place")}
    try:
        from . import catalogue
        p = ((catalogue.scenes().get(program.get("scene")) or {}).get("places") or {}).get(out["place"]) or {}
        out.update(place_kind=p.get("kind"), place_xy=p.get("xy"), place_object=p.get("object"))
    except Exception:
        pass
    return out


def labels_of(tw) -> dict:
    """What the viewer calls the objects and places of a described scene ({id: label}, the layout's own labels
    in a scene with object variants); {} for the built-in scenes."""
    sc = getattr(tw, "scene", None) or {}
    out = {}
    for item in list(sc.get("objects") or []) + list(sc.get("places") or []):
        if item.get("id") and item.get("label"):
            out[str(item["id"])] = str(item["label"])
    return out


def centre_of(tw):
    """The conversion the blocks and the networks of a described scene use (BG.centre_estimate); None for the
    built-in scenes, whose networks were trained on the camera's points as they come."""
    if getattr(tw, "scene", None) is None:
        return None
    from . import blocks_generic as BG
    return lambda name, point: BG.centre_estimate(tw, name, point)


def build(sim, frames=None, events=None, steps=None, fps: float = 30.0, meta: dict | None = None,
          to_centre=None) -> dict:
    """frames: [(t, qpos)] as pibsim.robot.Pib records them (defaults to sim.frames). to_centre(object, point):
    what the robot was told of the object's centre from a camera point (described scenes: the measured
    offset); without it the pins show the camera's points as they came."""
    import mujoco
    m = sim.m
    frames = list(sim.frames if frames is None else frames)
    if not frames:
        raise ValueError("no frames recorded")
    # resample to the replay rate
    t_all = np.array([f[0] for f in frames])
    keep = [0]
    for i in range(1, len(frames)):
        if t_all[i] - t_all[keep[-1]] >= 1.0 / fps - 1e-6:
            keep.append(i)
    frames = [frames[i] for i in keep]
    d = mujoco.MjData(m)
    names = [m.body(i).name for i in range(1, m.nbody)]
    poses = np.zeros((len(frames), len(names), 7), np.float32)
    head = cam_pose = None
    try:
        from pibsim import oak as O
        head = m.body(O.HEAD_BODY).id
        R_hc, mount = np.asarray(O.R_HEAD_CAM, float), np.asarray(O.MOUNT, float)
        fovy = math.degrees(2 * math.atan(O.CY / O.F)) if hasattr(O, "CY") else 57.0
        cam_pose = np.zeros((len(frames), 7), np.float32)
    except Exception:
        fovy = 57.0
    flip = np.diag([1.0, -1.0, -1.0])           # OpenCV camera axes -> three.js camera axes
    joints, sites = _arm_joints(m), _site_ids(m)
    q_arm = np.zeros((len(frames), len(joints)), np.float32)
    site_pos = np.zeros((len(frames), len(sites), 3), np.float32)
    for k, (_, qpos) in enumerate(frames):
        d.qpos[:] = qpos
        mujoco.mj_kinematics(m, d)
        poses[k, :, :3] = d.xpos[1:]
        poses[k, :, 3:] = d.xquat[1:]
        for i, (_, _, adr) in enumerate(joints):
            q_arm[k, i] = qpos[adr]
        for i, (_, sid) in enumerate(sites):
            site_pos[k, i] = d.site_xpos[sid]
        if cam_pose is not None:
            Rh, ph = d.xmat[head].reshape(3, 3), d.xpos[head]
            cam_pose[k, :3] = ph + Rh @ mount
            cam_pose[k, 3:] = _mat_to_quat(Rh @ R_hc @ flip)
    # shapes: every visible primitive geom outside the robot (the robot is drawn from the robot model),
    # attached to its body (posed per frame; the world body stays put)
    robot_root = m.body("root").id if "root" in names else -1

    def in_robot(b: int) -> bool:
        while b > 0:
            if b == robot_root:
                return True
            b = int(m.body_parentid[b])
        return False

    kinds = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
             int(mujoco.mjtGeom.mjGEOM_PLANE): "plane", int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
             int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule"}
    shapes = []
    geom_names = {m.geom(g).name for g in range(m.ngeom)}
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        shape = kinds.get(int(m.geom_type[g]))
        if shape is None or m.geom_rgba[g][3] <= 0 or in_robot(b):
            continue
        s = {"name": m.geom(g).name, "body": m.body(b).name if b else None, "shape": shape,
             "size": [round(float(v), 4) for v in m.geom_size[g]],
             "pos": [round(float(v), 4) for v in m.geom_pos[g]],
             "quat": [round(float(v), 5) for v in m.geom_quat[g]],
             "color": _hex(m.geom_rgba[g]), "movable": bool(b and m.body_jntnum[b] > 0)}
        if shape == "box" and s["name"] and f"{s['name']}_pip0" in geom_names:   # a die (scene_spec._pips_xml)
            from .scene_spec import DICE_ROUND
            s["round"] = round(float(DICE_ROUND * 2 * min(m.geom_size[g])), 4)   # drawn filleted edges, look only
        shapes.append(s)
    t0 = frames[0][0]
    index = {n: i for i, n in enumerate(names)}
    pin_bodies, pin_poses, pin_shapes = _pins(sim, np.array([f[0] for f in frames], float), to_centre,
                                              lambda n: poses[:, index[n], :3] if n in index else None)
    if pin_bodies:
        names = names + pin_bodies
        poses = np.concatenate([poses, pin_poses], axis=1)
        shapes = shapes + pin_shapes
    out = {
        "version": 1,
        "fps": fps,
        "frames": len(frames),
        "duration": round(float(frames[-1][0] - t0), 3),
        "bodies": names,
        "poses": _b64(poses),
        "shapes": shapes,
        "events": [{"t": round(float(t - t0), 2), "label": str(label)} for t, label in (sim.events if events is None else events)],
        "steps": [{**s, "t0": round(s["t0"] - t0, 2), "t1": round(s["t1"] - t0, 2)} for s in (steps or [])],
        "meta": {**(meta or {}), "camera_estimates": [b.split(":", 1)[1] for b in pin_bodies]},
    }
    if cam_pose is not None:
        out["head_camera"] = {"poses": _b64(cam_pose), "fovy": round(fovy, 2), "aspect": 640 / 480}
    if joints:                                 # radians, frames x joints
        out["joints"] = {"names": [n for n, _, _ in joints], "arms": [a for _, a, _ in joints], "q": _b64(q_arm),
                         "unit": "rad"}
    if sites:                                  # world metres, frames x sites x 3
        out["sites"] = {"names": [n for n, _ in sites], "pos": _b64(site_pos)}
    return out


def save(replay: dict, path: Path) -> Path:
    """Gzipped JSON (the API serves it with Content-Encoding: gzip)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "wt", encoding="utf-8") as fh:
        json.dump(replay, fh, separators=(",", ":"))
    return path


def load_raw(path: Path) -> bytes:
    with open(path, "rb") as fh:
        return fh.read()

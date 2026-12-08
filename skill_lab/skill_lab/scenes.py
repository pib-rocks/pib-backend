"""Scene builders named in scenes.yaml. Each returns a Twin for one seed, randomized exactly like the
laptop's data generators and tests (same draws in the same order), so seeds mean the same layouts."""

from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

_SCENE_FILES: dict = {}


@dataclass
class Twin:
    scene_id: str
    seed: int
    sim: Any
    cam: Any
    rng: Any
    layout: dict
    info: dict
    bi: Any = None                       # bimanual helper (hand-over scene)
    ctx: dict = field(default_factory=dict)   # what the blocks remember between steps
    scene: Any = None                    # a described scene's spec (scene_spec.normalize); None for scenes.yaml ones

    # ---- scene facts the blocks and the success tests need --------------------------------------
    def object_pos(self, object_id: str) -> np.ndarray:
        if self.scene_id == "cube_table":
            from pibsim import sort as S
            return S.cube_pos(self.sim, object_id.split("_", 1)[1])
        if self.scene_id == "hand_over_cube":
            from pibsim import transfer as T
            return T.cube_pos(self.sim)
        try:                                 # described scenes: one body per object, named by its id
            return self.sim.d.xpos[self.sim.m.body(object_id).id].copy()
        except KeyError:
            raise KeyError(object_id) from None

    def table_z(self) -> float:
        from pibsim.scene import TABLE_Z
        return float(TABLE_Z)


def _scene_file(key: str, build) -> str:
    """One scene file per process and scene (written once into the per-process model mirror)."""
    if key not in _SCENE_FILES:
        for k in range(5):
            try:
                _SCENE_FILES[key] = build()
                break
            except OSError:
                if k == 4:
                    raise
                time.sleep(1 + k)
    return _SCENE_FILES[key]


def cube_table(seed: int, record: bool = True) -> Twin:
    """The camera-sorting scene (tools/eval_sort_cam.py one(): same draws, same order)."""
    import mujoco
    from pibsim import realism as R
    from pibsim import sort as S
    from pibsim import sort_cam as SC
    from pibsim.robot import Pib

    path = _scene_file("cube_table", lambda: S.build_sort_scene(name=f"scene_sl_cube_{os.getpid()}.xml"))
    rng = np.random.default_rng(seed)
    lay = S.sample_layout(rng)
    fr, mass = float(rng.uniform(0.7, 1.3)), float(rng.uniform(0.035, 0.09))
    sim = Pib(path)
    m = sim.m
    for c in S.ORDER:
        g, b = m.geom(f"cube_{c}").id, m.body(f"cube_{c}").id
        m.geom_friction[g, 0] = fr
        m.body_mass[b] = mass
        m.body_inertia[b] = mass * S.EDGE ** 2 / 6
    mujoco.mj_setConst(m, sim.d)
    sim.record = record
    R.apply_measured(sim, rng)
    S.reset_sort(sim, lay)
    cam = SC.attach_camera(sim, rng)
    sim.hold(0.2)
    layout = {f"cube_{c}": [round(v, 4) for v in xyz] for c, xyz in lay.items()}
    return Twin("cube_table", seed, sim, cam, rng, layout, {"friction": round(fr, 3), "mass": round(mass, 4)})


def hand_over_cube(seed: int, record: bool = True) -> Twin:
    """The pass-the-cube scene (tools/gen_transfer_cam.py setup(): same draws, same order)."""
    from pibsim import realism as R
    from pibsim import transfer as T
    from pibsim import transfer_cam as TC

    path = _scene_file("hand_over_cube", lambda: T.build_transfer_scene(name=f"scene_sl_trans_{os.getpid()}.xml"))
    rng = np.random.default_rng(seed)
    cube = T.sample_cube(rng)
    fr, mass = float(rng.uniform(0.7, 1.3)), float(rng.uniform(0.035, 0.09))
    sim, bi = T.make_sim(path, fr, mass)
    sim.record = record
    R.apply_measured(sim, rng)
    bi.apply_measured_left(rng)
    T.reset_transfer(sim, bi, cube)
    cam = TC.attach_camera(sim, rng)
    TC.look(cam)
    sim.finger_off = np.radians(np.random.default_rng(seed + 7_000_000).normal(0, 0.3, len(TC.FINGER_JOINTS)))
    layout = {"cube": [round(float(v), 4) for v in cube]}
    tw = Twin("hand_over_cube", seed, sim, cam, rng, layout, {"friction": round(fr, 3), "mass": round(mass, 4)})
    tw.bi = bi
    return tw


def place_point(tw: Twin, place_id: str, clearance: float = 0.006) -> np.ndarray:
    """Where the held object's centre goes for a place id (true positions: the teacher is privileged)."""
    if tw.scene_id != "cube_table":
        raise KeyError(place_id)
    from pibsim import sort as S
    if place_id.startswith("pad_"):
        px, py = S.PADS[place_id[4:]]
        return np.array([px, py, S.TABLE_Z + S.EDGE / 2 + clearance])
    if place_id.startswith("on_cube_"):
        below = S.cube_pos(tw.sim, place_id[len("on_cube_"):])
        return below + np.array([0.0, 0.0, S.EDGE + clearance])
    raise KeyError(place_id)


def place_xy_for_network(tw: Twin, place_id: str | None) -> np.ndarray:
    """The place as the network is told it: a pad is a fixture (known), a cube is where the head
    camera saw it at the start (never the simulator's truth)."""
    if not place_id:
        return np.zeros(2)
    if place_id.startswith("pad_"):
        from pibsim import sort as S
        return np.asarray(S.PADS[place_id[4:]], float)
    if place_id.startswith("on_cube_"):
        est = tw.ctx.get("look", {}).get(f"cube_{place_id[len('on_cube_'):]}")
        if est is None:
            from pibsim import sort_cam as SC
            raw, _, valid = tw.cam.estimate(place_id[len("on_"):])
            est = SC.centre_estimate(tw.cam, raw) if valid else np.zeros(3)
        return np.asarray(est, float)[:2]
    return np.zeros(2)


def yaw_deg(rad: float) -> float:
    return round(math.degrees(rad), 1)

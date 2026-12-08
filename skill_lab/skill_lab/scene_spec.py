"""Scenes described in words become twin scenes.

Claude's plan (or a person) describes the table: objects as shapes with sizes, masses and colours, places
as pads, coasters or other objects (scene.schema.json). This module checks the description against what
pib can reach and grasp, registers it under a new id in <data_dir>/scenes (never overwriting) and builds
it in MuJoCo for any seed, randomized the way the cube scene is: object positions and headings inside
pib's reach, friction and mass, the measured servo flaws and the head camera's errors.

Coordinates are the twin's: x to pib's left, y backwards (the table is at negative y), z up, metres.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import re
import threading
from pathlib import Path

import numpy as np

from . import schemas
from .config import settings
from .scenes import Twin, _scene_file
from .store import now_iso, read_json, write_json

TABLE_Z = 0.80            # pibsim.scene.TABLE_Z (kept here so checks run without the twin)

# Where things go. The start areas are the ones the cube-sorting and cup teachers were tested on; the
# fixture spots are the cube pads and the cup's coaster (every one reached in those tests).
PICK_AREA = ((-0.44, -0.39), (-0.30, -0.25))          # (x, y) min, (x, y) max: small objects, palm-down pinch
TALL_AREA = ((-0.44, -0.36), (-0.30, -0.24))          # upright cups and bottles, side grasp
SPOTS = {1: [(-0.220, -0.370)],
         2: [(-0.240, -0.412), (-0.218, -0.232)],
         3: [(-0.240, -0.412), (-0.172, -0.322), (-0.218, -0.232)]}
MAX_FIXTURES = 3
YAW_RANGE = 0.26          # start headings +-15 deg, as the cubes (the pinch was tested on that range)
# The table of a scene with boxes wider than the cube pinch (PINCH_WIDE, the foam dice): a larger start area in
# front of the right arm and the pads in a row nearer the robot, far enough apart for 7.3 cm boxes side by side.
# Every spot and the whole area are reached palm down without the arm touching the table (reach map, 22 Nov).
WIDE_AREA = ((-0.45, -0.38), (-0.31, -0.20))
WIDE_SPOTS = {1: [(-0.160, -0.300)],
              2: [(-0.185, -0.365), (-0.185, -0.235)],
              3: [(-0.200, -0.420), (-0.150, -0.300), (-0.200, -0.180)]}
WIDE_CORNER = (-0.42, -0.355)  # not past both of these (the far right corner): the reach over a die near the robot
WIDE_PAD_CM = 9.0          # a pad's default size on that table
WIDE_GAP = 0.02            # room between a box's footprint and a pad's edge at the start
# "layout": "anywhere" (Mazen, 22 Nov: the placement of objects should not matter): the pads and the objects start
# anywhere in this polygon (x, y in metres, the twin's frame; where the teacher picked and placed a 7.3 cm foam die in
# the pick and place maps of 22 Nov), a die at any heading (a die repeats every 90 deg), new spots for every layout
# (the network is told each pad's position).
REACH_AREA = [(-0.44, -0.17), (-0.44, -0.33), (-0.424, -0.35), (-0.384, -0.39), (-0.184, -0.39), (-0.144, -0.35),
              (-0.104, -0.31), (-0.034, -0.27), (-0.034, -0.21), (-0.104, -0.17)]   # x >= -0.44: the hand hangs at
# x -0.50, y -0.21..-0.36 at the ready pose, its fingertips 6 cm over the table: a die at x <= -0.45 touches it
REACH_YAW = math.pi / 4
# free table between two footprints at the start (m): two pads; a die and a pad (a die will stand on the pad); two
# objects. 22 Nov, cloud: 3 pads and 3 dice drawn one by one found room in 0-5 % of tries, drawn together and pushed
# apart in 70-94 %. The teacher on 40 random layouts: 3 cm apart 25 (with the order planned per layout), 4-5 cm 31,
# 6 cm 35, 7 cm 20 of 27 (everything pushed to the edges of the reach).
REACH_GAPS = {"places": 0.04, "mixed": 0.06, "objects": 0.06}

# What pib's right hand can hold (checked in the twin; see tests/test_scene_spec.py and blocks_generic.py).
# horizontal widths the palm-down pinch closes on (6.5 cm boxes: 3 of 3 held). 22 Nov, cloud: a 2.5 cm block was
# lifted in 0 of 24 layouts with or without the small-object shift (blocks_generic.SMALL_SHIFT); 3 cm: 20 of 24.
PINCH_WIDTH = (0.030, 0.065)
PINCH_HEIGHT = (0.030, 0.140)
# 22 Nov: boxes wider than that, such as the 7.3 cm foam dice: the pinch opens far enough for 8 cm when no side
# grip fits (cloud, a 7.3 cm die to a pad: 15 g 24 of 24 layouts, 60 g 12 of 12; 7.5 cm 12 of 12, 8 cm 8 of 8).
# A scene with such a box gets its own table (WIDE_AREA, WIDE_SPOTS: room for three of them side by side and on
# their pads); the scenes with cube-sized objects keep theirs.
PINCH_WIDE = 0.080
POWER_WIDTH = (0.045, 0.080)   # side grasp around an upright cylinder, cup or box
POWER_HEIGHT = 0.100           # the side grasp holds 7.5 cm above the table: the object must be this tall
MASS_MAX = 0.40                # kg; heavier objects are refused (P-only servos sag, the fingers slip)
MASS_WARN = 0.25
SIZE_CM = (2.0, 30.0)

COLOURS = {
    "red": (0.88, 0.22, 0.20), "green": (0.22, 0.64, 0.34), "blue": (0.20, 0.45, 0.86),
    "yellow": (0.95, 0.80, 0.15), "orange": (0.95, 0.55, 0.15), "purple": (0.55, 0.30, 0.75),
    "pink": (0.95, 0.55, 0.70), "white": (0.93, 0.93, 0.92), "black": (0.12, 0.12, 0.13),
    "grey": (0.55, 0.56, 0.58), "gray": (0.55, 0.56, 0.58), "brown": (0.50, 0.33, 0.20),
    "cyan": (0.20, 0.75, 0.80), "wood": (0.72, 0.55, 0.36),
}
DEFAULT_COLOURS = ["red", "green", "blue", "yellow", "orange", "purple"]
DENSITY = 350.0                # kg/m3 for solid shapes without a mass (light wood, packed plastic)

_lock = threading.Lock()
_cache: dict = {"mtime": None, "entries": {}}


class SceneError(ValueError):
    """A described scene that cannot be built; the message says why in plain words."""


# ---- reading a description -----------------------------------------------------------------------------
def _rgb(name: str | None, k: int) -> tuple[float, float, float]:
    if name:
        n = name.strip().lower()
        if re.fullmatch(r"#[0-9a-f]{6}", n):
            return tuple(int(n[i:i + 2], 16) / 255 for i in (1, 3, 5))
        for word in re.split(r"[\s_-]+", n):
            if word in COLOURS:
                return COLOURS[word]
    return COLOURS[DEFAULT_COLOURS[k % len(DEFAULT_COLOURS)]]


def _hex(rgb) -> str:
    return "#" + "".join(f"{int(round(max(0, min(1, v)) * 255)):02x}" for v in rgb[:3])


def _from_scan(obj: dict) -> dict:
    """Shape, size and colour from an object scan of pib's camera (when the description names one)."""
    scan_id = obj.get("from_scan")
    if not scan_id:
        return obj
    from . import object_scans
    s = object_scans.scan_summary(object_scans.objects_dir() / scan_id)
    if s is None:
        raise SceneError(f"{obj['id']}: there is no object scan {scan_id!r}")
    out = dict(obj)
    mm = s.get("size_mm") or {}
    if s.get("shape") == "box" and not obj.get("size_cm"):
        out["shape"] = "box" if obj.get("shape") not in ("box",) else obj["shape"]
        out["size_cm"] = [mm.get("length", 50) / 10, mm.get("width", 50) / 10, mm.get("height", 50) / 10]
    elif s.get("shape") in ("cylinder", "cup") and not obj.get("size_cm"):
        if obj.get("shape") not in ("cylinder", "cup", "bowl"):
            out["shape"] = s["shape"]
        out["size_cm"] = [mm.get("diameter", 60) / 10, mm.get("height", 100) / 10]
    elif s.get("shape") == "sphere" and not obj.get("size_cm"):     # a 3D model file measured as a ball
        out["shape"] = "sphere"
        out["size_cm"] = [mm.get("diameter", 50) / 10]
    if s.get("colour_rgb") and not obj.get("colour"):
        r, g, b = s["colour_rgb"]
        out["colour"] = "#%02x%02x%02x" % (int(r), int(g), int(b))
    return out


def _half(shape: str, size_cm: list) -> tuple[list[float], float | None]:
    """Upright half extents (m) and the radius for round shapes."""
    s = [float(v) / 100 for v in size_cm]
    if shape == "box":
        if len(s) == 1:
            s = s * 3
        if len(s) == 2:
            s = [s[0], s[0], s[1]]
        return [s[0] / 2, s[1] / 2, s[2] / 2], None
    if shape == "sphere":
        r = s[0] / 2
        return [r, r, r], r
    d = s[0]
    h = s[1] if len(s) > 1 else s[0]
    return [d / 2, d / 2, h / 2], d / 2


def _default_size(shape: str) -> list[float]:
    return {"box": [4.5, 4.5, 4.5], "cylinder": [5.0, 8.0], "sphere": [5.0], "cup": [6.6, 16.0],
            "bowl": [14.0, 6.0]}[shape]


def _default_mass(shape: str, half: list[float]) -> float:
    if shape == "cup":
        return 0.08 * (half[0] / 0.033) * (2 * half[2] / 0.16)
    if shape == "bowl":
        return 0.15 * (half[0] / 0.07) ** 2
    vol = (4 / 3 * math.pi * half[0] ** 3 if shape == "sphere"
           else math.pi * half[0] ** 2 * 2 * half[2] if shape == "cylinder"
           else 8 * half[0] * half[1] * half[2])
    return float(min(0.30, max(0.02, vol * DENSITY)))


def _rot(start: str) -> np.ndarray:
    """Rotation of the object at the start before its heading (upright, upside down, lying on its side)."""
    if start == "upside_down":
        return np.diag([1.0, -1.0, -1.0])
    if start == "on_side":
        return np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])   # its axis lies along y
    return np.eye(3)


def vertical_half(half, R: np.ndarray) -> float:
    """Half height of a box with these half extents turned by R (rows: world axes)."""
    return float(sum(abs(R[2, i]) * half[i] for i in range(3)))


def _width_height(obj: dict) -> tuple[float, float]:
    """The object's narrowest horizontal width and its height at its start (m)."""
    half = obj["half"]
    R = _rot(obj["start"])
    ext = [sum(abs(R[a, i]) * half[i] for i in range(3)) for a in range(3)]
    return 2 * min(ext[0], ext[1]), 2 * ext[2]


def grasps_for(obj: dict) -> list[str]:
    """Grasps of pib's right hand that fit this object at its start (pinch from above, side power grip)."""
    if obj.get("fixed"):
        return []
    shape = obj["shape"]
    width, height = _width_height(obj)
    out = []
    if shape not in ("bowl",) and PINCH_WIDTH[0] - 1e-4 <= width <= PINCH_WIDTH[1] and PINCH_HEIGHT[0] <= height <= PINCH_HEIGHT[1]:
        if not (shape == "cup" and obj["start"] == "upright" and height > 0.08):
            out.append("pinch")
    if (obj["start"] in ("upright", "upside_down") and shape in ("cylinder", "cup", "box")
            and POWER_WIDTH[0] <= width <= POWER_WIDTH[1] and height >= POWER_HEIGHT):
        out.append("power")
    if not out and shape == "box" and PINCH_WIDTH[1] < width <= PINCH_WIDE + 1e-4 and PINCH_HEIGHT[0] <= height <= PINCH_HEIGHT[1]:
        out.append("pinch")          # the wide pinch (tested on boxes only)
    return out


def wide_pinch(obj: dict) -> bool:
    """A movable box held by the wide pinch (wider than the cube pinch)."""
    return bool(not obj.get("fixed") and "pinch" in obj.get("grasps", []) and _width_height(obj)[0] > PINCH_WIDTH[1] + 1e-4)


def start_area(spec: dict, obj: dict):
    """Where a movable object starts: upright objects held by the side grip where that was tested, the rest where
    the pinch was (on the dice table, its larger area)."""
    if "power" in obj.get("grasps", []) and "pinch" not in obj.get("grasps", []):
        return TALL_AREA
    return WIDE_AREA if spec.get("table") == "wide" else PICK_AREA


FOAM_DICE = {"size_cm": [7.3], "mass_g": 15, "pattern": "dice"}     # the foam dice that ship with pib
_FOAM_DICE_WORDS = re.compile(r"\bfoam\s+di(?:e|ce)\b", re.I)


def _foam_dice_defaults(obj: dict) -> dict:
    """A box called a foam die without a size is one of the foam dice that ship with pib (Mazen, 22 Nov): 7.3 cm,
    15 g, white pips; a mass or pattern given stays."""
    if obj.get("shape") != "box" or obj.get("size_cm") or not _FOAM_DICE_WORDS.search(str(obj.get("label") or "")):
        return obj
    out = {**FOAM_DICE, **{k: v for k, v in obj.items() if v not in (None, "", [])}}
    out["size_cm"] = list(FOAM_DICE["size_cm"])
    return out


def normalize(spec: dict) -> dict:
    """The description with every default filled in and the derived numbers the builder and blocks use."""
    out = {"label": spec["label"].strip(), "description": (spec.get("description") or "").strip(),
           "objects": [], "places": []}
    for k, raw in enumerate(spec.get("objects") or []):
        o = _foam_dice_defaults(_from_scan(dict(raw)))
        shape = o["shape"]
        size = list(o.get("size_cm") or _default_size(shape))
        half, radius = _half(shape, size)
        rgb = _rgb(o.get("colour"), k)
        obj = {"id": o["id"], "label": o["label"].strip(), "shape": shape,
               "size_cm": [round(float(v), 2) for v in size], "half": [round(v, 5) for v in half],
               "radius": None if radius is None else round(radius, 5),
               "mass_kg": round(float(o["mass_g"]) / 1000 if o.get("mass_g") else _default_mass(shape, half), 4),
               "colour": _hex(rgb), "rgb": [round(v, 3) for v in rgb],
               "start": o.get("start") or "upright", "start_on": o.get("start_on") or None,
               "fixed": bool(o.get("fixed")), "from_scan": o.get("from_scan") or None,
               "container": shape in ("cup", "bowl")}
        if o.get("pattern") == "dice":
            obj["pattern"] = "dice"
        obj["grasps"] = grasps_for(obj)
        out["objects"].append(obj)
    if any(wide_pinch(o) for o in out["objects"]):
        out["table"] = "wide"
    if spec.get("layout") == "anywhere":
        out["table"] = "reach"
    pad_cm = WIDE_PAD_CM if out.get("table") in ("wide", "reach") else 7.2
    for k, raw in enumerate(spec.get("places") or []):
        p = dict(raw)
        kind = p["kind"]
        size = float(p.get("size_cm") or (pad_cm if kind == "pad" else 9.0)) / 100
        rgb = _rgb(p.get("colour"), k + 2)
        out["places"].append({"id": p["id"], "label": p["label"].strip(), "kind": kind,
                              "object": p.get("object") or None, "size": round(size, 4),
                              "colour": _hex(rgb), "rgb": [round(v, 3) for v in rgb]})
    _assign_spots(out)
    return out


def _assign_spots(spec: dict) -> None:
    """Pads, coasters and fixed objects take the fixture spots (the same for every seed)."""
    fixtures = [("place", p) for p in spec["places"] if p["kind"] in ("pad", "coaster")]
    fixtures += [("object", o) for o in spec["objects"] if o["fixed"]]
    spots = (WIDE_SPOTS if spec.get("table") in ("wide", "reach") else SPOTS).get(len(fixtures), [])
    for (_, item), xy in zip(fixtures, spots):
        item["xy"] = [round(xy[0], 4), round(xy[1], 4)]


def footprint(obj: dict) -> float:
    """Radius of the circle the object covers on the table at its start."""
    R = _rot(obj["start"])
    if obj["shape"] == "sphere" or (obj["radius"] and obj["start"] in ("upright", "upside_down")):
        return float(obj["half"][0])
    ext = [sum(abs(R[a, i]) * obj["half"][i] for i in range(3)) for a in range(2)]
    return float(math.hypot(*ext))


def _fixture_radius(item: dict, kind: str) -> float:
    if kind == "object":
        return footprint(item)
    return item["size"] / 2 * (math.sqrt(2) if item["kind"] == "pad" else 1.0)


# ---- checks ----------------------------------------------------------------------------------------------
def check(spec: dict) -> tuple[list[str], list[str]]:
    """(problems, warnings). Problems stop the scene; warnings are shown with the plan."""
    probs = schemas.errors("scene", spec)
    if probs:
        return probs, []
    warns: list[str] = []
    try:
        n = normalize(spec)
    except SceneError as exc:
        return [str(exc)], []
    ids = [o["id"] for o in n["objects"]] + [p["id"] for p in n["places"]]
    dup = sorted({i for i in ids if ids.count(i) > 1})
    if dup:
        probs.append(f"ids used twice: {', '.join(dup)} (objects and places share one list of names)")
    objs = {o["id"]: o for o in n["objects"]}
    for o in n["objects"]:
        name = f"{o['id']} ({o['label']})"
        cm = [v * 200 for v in o["half"]]
        if min(cm) < SIZE_CM[0] or max(cm) > SIZE_CM[1]:
            probs.append(f"{name}: {' x '.join(f'{v:.0f}' for v in cm)} cm is outside {SIZE_CM[0]:.0f}-{SIZE_CM[1]:.0f} cm "
                         "per side for pib's table")
        if o["mass_kg"] > MASS_MAX:
            probs.append(f"{name}: {o['mass_kg'] * 1000:.0f} g is too heavy for pib's hand (at most {MASS_MAX * 1000:.0f} g)")
        elif o["mass_kg"] > MASS_WARN and not o["fixed"]:
            warns.append(f"{name}: {o['mass_kg'] * 1000:.0f} g is heavy for pib's servos; expect the arm to sag")
        if o["start"] == "on_side" and o["shape"] not in ("cylinder", "cup", "box"):
            probs.append(f"{name}: only cylinders, cups and boxes can start on their side")
        if o["start_on"]:
            base = objs.get(o["start_on"])
            if base is None:
                probs.append(f"{name}: start_on names no object ({o['start_on']!r})")
            elif base["id"] == o["id"]:
                probs.append(f"{name}: cannot start on itself")
            elif base["shape"] in ("sphere",) or base["container"] and base["start"] == "upright":
                probs.append(f"{name}: cannot start on {base['id']} (no flat top)")
            elif base.get("start_on"):
                probs.append(f"{name}: stacks of more than two objects at the start are not supported yet")
            if o["fixed"]:
                probs.append(f"{name}: a fixed object cannot start on another object")
        if not o["fixed"] and not o["grasps"]:
            w = 2 * min(o["half"][0], o["half"][1]) * 100
            warns.append(f"{name}: no grasp of pib's hand fits {w:.1f} cm wide, {o['half'][2] * 200:.1f} cm tall "
                         f"(pinch from above {PINCH_WIDTH[0] * 100:.1f}-{PINCH_WIDTH[1] * 100:.1f} cm wide, boxes up to "
                         f"{PINCH_WIDE * 100:.0f} cm; side grip "
                         f"{POWER_WIDTH[0] * 100:.1f}-{POWER_WIDTH[1] * 100:.1f} cm wide and at least "
                         f"{POWER_HEIGHT * 100:.0f} cm tall): pib can push it, not pick it up")
        if o.get("pattern") == "dice" and o["shape"] != "box":
            probs.append(f"{name}: dice pips go on a box, not a {o['shape']}")
    nfix = sum(1 for p in n["places"] if p["kind"] in ("pad", "coaster")) + sum(1 for o in n["objects"] if o["fixed"])
    if nfix > MAX_FIXTURES:
        probs.append(f"{nfix} pads, coasters and fixed objects; pib's table has room for {MAX_FIXTURES} within reach")
    for p in n["places"]:
        name = f"place {p['id']} ({p['label']})"
        if p["kind"] in ("on_object", "in_object"):
            ref = objs.get(p["object"] or "")
            if ref is None:
                probs.append(f"{name}: names no object ({p['object']!r})")
            elif p["kind"] == "in_object" and not ref["container"]:
                probs.append(f"{name}: {ref['id']} is a {ref['shape']}, not a cup or bowl")
            elif p["kind"] == "on_object" and ref["shape"] == "sphere":
                probs.append(f"{name}: nothing stays on top of a sphere")
        elif p["object"]:
            warns.append(f"{name}: a {p['kind']} does not belong to an object; 'object' is ignored")
    if not probs:
        rng = np.random.default_rng(0)
        fails = 0
        for _ in range(2 if n.get("table") == "reach" else 20):
            try:
                if n.get("table") == "reach":           # "anywhere": the pads move too
                    sample_layout(n, rng, starts=sample_reach(n, rng)[1])
                else:
                    sample_layout(n, rng)
            except SceneError as exc:
                fails += 1
                last = str(exc)
        if fails:
            probs.append(last)
    return probs, warns


# ---- layouts ---------------------------------------------------------------------------------------------
def _quat(R: np.ndarray, yaw: float) -> list[float]:
    import mujoco
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, (Rz @ R).reshape(9))
    return [float(v) for v in q]


def in_reach(p, margin: float = 0.0, area=None) -> bool:
    """Inside `area` (default REACH_AREA; ray casting), and at least `margin` from its edges."""
    A = np.asarray(REACH_AREA if area is None else area, float)
    B = np.roll(A, -1, axis=0)
    x, y = float(p[0]), float(p[1])
    cross = (A[:, 1] > y) != (B[:, 1] > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xc = (B[:, 0] - A[:, 0]) * (y - A[:, 1]) / (B[:, 1] - A[:, 1]) + A[:, 0]
    inside = bool(np.count_nonzero(cross & (x < xc)) % 2)
    if not inside or margin <= 0:
        return inside
    ab, ap = B - A, np.array([x, y]) - A                 # distance to every edge
    t = np.clip((ap * ab).sum(axis=1) / (ab * ab).sum(axis=1), 0.0, 1.0)
    d = ap - t[:, None] * ab
    return bool(np.sqrt((d * d).sum(axis=1)).min() >= margin)


def _rect(c, hx: float, hy: float, yaw: float) -> np.ndarray:
    """Corners of a hx x hy half-size rectangle centred at c, turned by yaw (4 x 2)."""
    cs, sn = math.cos(yaw), math.sin(yaw)
    return np.array([[c[0] + cs * u - sn * v, c[1] + sn * u + cs * v] for u, v in ((hx, hy), (-hx, hy), (-hx, -hy),
                                                                               (hx, -hy))])


def _disc(c, r: float, n: int = 12) -> np.ndarray:
    a = np.arange(n) * 2 * math.pi / n
    return np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], axis=1)


def poly_gap(A: np.ndarray, B: np.ndarray) -> float:
    """Free table between two convex footprints (m; 0 when they touch or overlap)."""
    for P in (A, B):                                # separating axis test
        e = np.roll(P, -1, axis=0) - P
        nrm = np.stack([-e[:, 1], e[:, 0]], axis=1)
        pa, pb = A @ nrm.T, B @ nrm.T
        if np.any((pa.max(axis=0) < pb.min(axis=0)) | (pb.max(axis=0) < pa.min(axis=0))):
            break
    else:
        return 0.0

    def to_edges(P, Q) -> float:                    # every corner of P to every edge of Q
        ab = np.roll(Q, -1, axis=0) - Q
        ap = P[:, None, :] - Q[None, :, :]
        t = np.clip((ap * ab[None]).sum(-1) / (ab * ab).sum(-1)[None], 0.0, 1.0)
        d = ap - t[..., None] * ab[None]
        return float(np.sqrt((d * d).sum(-1)).min())
    return min(to_edges(A, B), to_edges(B, A))


def _reach_footprint(item: dict, kind: str, c, yaw: float) -> np.ndarray:
    """An item's footprint at centre c: a pad as its square (as it lies, not turned), a coaster or round object as a
    disc, any other object as its box at its start orientation turned by yaw."""
    if kind == "place":
        if item["kind"] == "pad":
            return _rect(c, item["size"] / 2, item["size"] / 2, 0.0)
        return _disc(c, _fixture_radius(item, "place"))
    R = _rot(item["start"])
    if item["shape"] == "sphere" or (item["radius"] and item["start"] in ("upright", "upside_down")):
        return _disc(c, float(item["half"][0]))
    ext = [sum(abs(R[a, i]) * item["half"][i] for i in range(3)) for a in range(2)]
    return _rect(c, ext[0], ext[1], yaw)


def _pull_into_reach(p: np.ndarray, margin: float = 0.002, area=None) -> np.ndarray:
    """p, or the nearest point towards the middle of `area` (default REACH_AREA) that is at least `margin` inside
    it (a spot rounded to 0.1 mm stays inside)."""
    area = REACH_AREA if area is None else area
    if in_reach(p, margin, area):
        return p
    a, b = np.array(p, float), np.mean(area, axis=0)
    for _ in range(20):
        mid = (a + b) / 2
        if in_reach(mid, margin, area):
            b = mid
        else:
            a = mid
    return b


def sample_reach(spec: dict, rng, tries: int = 40, rounds: int = 60) -> tuple[dict, dict]:
    """A "layout": "anywhere" start: its pads and coasters and its loose objects drawn together anywhere in
    REACH_AREA (centres), then pushed apart, round by round, until every gap of REACH_GAPS holds. Fixed objects stay.
    Returns ({place id: [x, y]}, {object id: [x, y, yaw]})."""
    places = [p for p in spec["places"] if p["kind"] in ("pad", "coaster")]
    free = [o for o in spec["objects"] if not o["fixed"] and not o["start_on"]]
    still = [_reach_footprint(o, "object", np.asarray(o["xy"], float), 0.0)
             for o in spec["objects"] if o["fixed"] and o.get("xy")]
    items = [("place", p) for p in places] + [("object", o) for o in free]
    lo, hi = np.min(REACH_AREA, axis=0), np.max(REACH_AREA, axis=0)

    def need(i: int, j: int) -> float:
        a, b = items[i][0], items[j][0]
        return REACH_GAPS["places"] if a == b == "place" else REACH_GAPS["objects"] if a == b == "object" else \
            REACH_GAPS["mixed"]
    areas = [REACH_AREA for _ in items]
    for _ in range(tries):
        c = []
        for area in areas:
            while True:
                q = rng.uniform(lo, hi)
                if in_reach(q, 0.0, area):
                    c.append(q)
                    break
        c = np.array(c)
        yaw = [0.0 if k == "place" else float(rng.uniform(-REACH_YAW, REACH_YAW)) for k, _ in items]
        for _ in range(rounds):
            fp = [_reach_footprint(it, k, c[n], yaw[n]) for n, (k, it) in enumerate(items)]
            push = np.zeros_like(c)
            bad = False
            for i in range(len(items)):
                for j in range(i + 1, len(items)):
                    g, n = poly_gap(fp[i], fp[j]), need(i, j)
                    if g < n - 1e-4:
                        bad = True
                        d = c[i] - c[j]
                        L = float(np.linalg.norm(d))
                        u = d / L if L > 1e-6 else rng.normal(size=2)
                        u = u / np.linalg.norm(u)
                        s = (n - g) / 2 + 0.002 + (0.01 if g == 0.0 else 0.0)
                        push[i] += u * s
                        push[j] -= u * s
                for F in still:
                    g = poly_gap(fp[i], F)
                    if g < REACH_GAPS["objects"] - 1e-4:
                        bad = True
                        d = c[i] - np.mean(F, axis=0)
                        push[i] += d / max(float(np.linalg.norm(d)), 1e-6) * (REACH_GAPS["objects"] - g + 0.002)
            if not bad:
                return ({p["id"]: [round(float(c[n][0]), 4), round(float(c[n][1]), 4)] for n, (k, p) in enumerate(items)
                         if k == "place"},
                        {o["id"]: [float(c[n][0]), float(c[n][1]), yaw[n]] for n, (k, o) in enumerate(items)
                         if k == "object"})
            c = np.array([_pull_into_reach(q, area=area) for q, area in zip(c + push, areas)])
    raise SceneError(f"{len(places)} pads and {len(free)} objects do not fit side by side in pib's reach "
                     f"({(hi[0] - lo[0]) * 100:.0f} x {(hi[1] - lo[1]) * 100:.0f} cm): use fewer or smaller objects")


def sample_layout(spec: dict, rng, tries: int = 4000, starts: dict | None = None) -> dict:
    """Start pose of every object for one seed: {id: {"pos": [x, y, z], "yaw": rad, "R": 3x3}}. Draws
    positions in pib's reach (tall upright objects where the side grasp was tested, the rest where the
    pinch was), keeps room for the fingers between objects and stays off the fixtures. `starts`
    ({id: [x, y, yaw]}, from sample_reach): those positions and headings instead of the draws."""
    objs = spec["objects"]
    wide = spec.get("table") in ("wide", "reach")         # pads as squares (dice)
    fixtures = [(np.array(p["xy"]), _fixture_radius(p, "place")) for p in spec["places"] if p.get("xy")]
    fixtures += [(np.array(o["xy"]), _fixture_radius(o, "object")) for o in objs if o["fixed"] and o.get("xy")]
    pads = [(np.array(p["xy"]), p["size"] / 2) for p in spec["places"] if p.get("xy") and p["kind"] == "pad"]
    if wide:                                       # the dice table: pads as squares, the rest as circles
        fixtures = [(np.array(p["xy"]), _fixture_radius(p, "place")) for p in spec["places"]
                    if p.get("xy") and p["kind"] != "pad"]
        fixtures += [(np.array(o["xy"]), _fixture_radius(o, "object")) for o in objs if o["fixed"] and o.get("xy")]

    def clear_of_pads(p, r) -> bool:
        if not wide:
            return True
        if p[0] < WIDE_CORNER[0] and p[1] < WIDE_CORNER[1]:
            return False
        for q, s in pads:
            dx, dy = max(abs(p[0] - q[0]) - s, 0.0), max(abs(p[1] - q[1]) - s, 0.0)
            if math.hypot(dx, dy) < r + WIDE_GAP:
                return False
        return True

    out: dict = {}
    for o in objs:
        if o["fixed"]:
            R = _rot(o["start"])
            z = TABLE_Z + vertical_half(o["half"], R) + 0.001
            out[o["id"]] = {"pos": [o["xy"][0], o["xy"][1], z], "yaw": 0.0, "R": R}
    free = [o for o in objs if not o["fixed"] and not o["start_on"]]
    found = None
    # whole layouts: one badly placed object can block the next. The dice table needs many more tries (three 7.3 cm
    # dice in 14 x 18 cm: 8 of 1800 seeds found none in 200, and one such seed stopped a training on 22 Nov);
    # a seed that found one before still gets the same layout.
    for _ in range(0 if starts else max(1, tries // 100) * (50 if wide else 1)):
        placed: list[tuple[np.ndarray, float]] = []
        for o in free:
            area = start_area(spec, o)
            lo, hi = np.array(area[0]), np.array(area[1])
            r = footprint(o)
            for _ in range(100):
                p = rng.uniform(lo, hi)
                if all(np.linalg.norm(p - q) >= max(0.10, r + rq + 0.035) for q, rq in placed) and \
                        all(np.linalg.norm(p - q) >= r + rq + 0.02 for q, rq in fixtures) and clear_of_pads(p, r):
                    placed.append((p, r))
                    break
            else:
                break
        if len(placed) == len(free):
            found = placed
            break
    if starts:
        found = [(np.array(starts[o["id"]][:2], float), footprint(o)) for o in free]
    if found is None:
        (x0, y0), (x1, y1) = WIDE_AREA if wide else PICK_AREA
        raise SceneError(f"the objects do not fit side by side in pib's reach ({abs(x1 - x0) * 100:.0f} x "
                         f"{abs(y1 - y0) * 100:.0f} cm in front of the right arm, with room for the fingers and off the "
                         f"pads): use fewer or smaller objects")
    for o, (p, _) in zip(free, found):
        yaw = float(starts[o["id"]][2]) if starts else float(rng.uniform(-YAW_RANGE, YAW_RANGE))
        R = _rot(o["start"])
        z = TABLE_Z + vertical_half(o["half"], R) + 0.001
        out[o["id"]] = {"pos": [float(p[0]), float(p[1]), z], "yaw": yaw, "R": R}
    for o in objs:
        if o["start_on"] and not o["fixed"]:
            base = out[o["start_on"]]
            bo = next(b for b in objs if b["id"] == o["start_on"])
            top = base["pos"][2] + vertical_half(bo["half"], base["R"])
            R = _rot(o["start"])
            off = rng.uniform(-0.004, 0.004, 2)
            yaw = float(base["yaw"] + rng.uniform(-0.08, 0.08))
            out[o["id"]] = {"pos": [base["pos"][0] + float(off[0]), base["pos"][1] + float(off[1]),
                                    top + vertical_half(o["half"], R) + 0.001], "yaw": yaw, "R": R}
    for v in out.values():
        v["quat"] = _quat(v["R"], v["yaw"])
    return out


# ---- the MuJoCo scene ------------------------------------------------------------------------------------
def _contact(obj: dict, friction: float = 1.0) -> str:
    if obj["shape"] == "sphere":          # rolling friction keeps a ball where it was put
        return f'contype="1" conaffinity="3" friction="{friction:.3f} 0.02 0.002" condim="6" solref="0.004 1"'
    return f'contype="1" conaffinity="3" friction="{friction:.3f} 0.02 0.002" condim="4" solref="0.004 1"'


def _object_xml(o: dict, pos, quat) -> str:
    """One body per object: a box, cylinder or sphere geom, or a cup/bowl made of a bottom and 16 wall
    panels (a real opening, so things can go inside). The body frame is the object's centre."""
    hx, hy, hz = o["half"]
    r, g, b = o["rgb"]
    rgba = f'rgba="{r} {g} {b} 1"'
    c = _contact(o)
    m = o["mass_kg"]
    oid = o["id"]
    head = (f'<body name="{oid}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}" '
            f'quat="{quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}">')
    joint = "" if o["fixed"] else f'<freejoint name="{oid}_free"/>'
    if o["shape"] == "box":
        geoms = f'<geom name="{oid}" type="box" size="{hx:.5f} {hy:.5f} {hz:.5f}" mass="{m:.5f}" {rgba} {c}/>'
        if o.get("pattern") == "dice":
            geoms += _pips_xml(oid, (hx, hy, hz))
    elif o["shape"] == "cylinder":
        geoms = f'<geom name="{oid}" type="cylinder" size="{hx:.5f} {hz:.5f}" mass="{m:.5f}" {rgba} {c}/>'
    elif o["shape"] == "sphere":
        geoms = f'<geom name="{oid}" type="sphere" size="{hx:.5f}" mass="{m:.5f}" {rgba} {c}/>'
    else:
        wall = 0.004 if o["shape"] == "cup" else 0.005
        base = 0.003
        n = 16
        panel = 2 * math.pi * hx / n * 0.58          # half width, panels overlap a little
        parts = [f'<geom name="{oid}" type="cylinder" pos="0 0 {-hz + base:.5f}" size="{hx:.5f} {base:.5f}" '
                 f'mass="{m * 0.3:.5f}" {rgba} {c}/>']
        for k in range(n):
            a = 2 * math.pi * k / n
            rr = hx - wall / 2
            parts.append(f'<geom name="{oid}_w{k}" type="box" pos="{rr * math.cos(a):.5f} {rr * math.sin(a):.5f} 0" '
                         f'euler="0 0 {a:.5f}" size="{wall / 2:.5f} {panel:.5f} {hz:.5f}" '
                         f'mass="{m * 0.7 / n:.6f}" {rgba} {c}/>')
        geoms = "".join(parts)
    return head + joint + geoms + "</body>"


# A die's pips on a 3 x 3 grid per face (u, v in -1, 0, 1); opposite faces add up to seven.
PIPS = {1: [(0, 0)], 2: [(-1, -1), (1, 1)], 3: [(-1, -1), (0, 0), (1, 1)],
        4: [(-1, -1), (-1, 1), (1, -1), (1, 1)], 5: [(-1, -1), (-1, 1), (0, 0), (1, -1), (1, 1)],
        6: [(-1, -1), (-1, 0), (-1, 1), (1, -1), (1, 0), (1, 1)]}
DICE_FACES = {1: (2, 1), 6: (2, -1), 2: (0, 1), 5: (0, -1), 3: (1, 1), 4: (1, -1)}   # number: (axis, side)
PIP_STEP, PIP_R = 0.26, 0.085      # pip spacing and radius as fractions of the face's edge (the foam dice)
DICE_ROUND = 0.08                  # drawn edge radius as a fraction of the edge (the foam dice' filleted edges, about
                                   # 6 mm on a 7.3 cm die): replays and viewers only; the twin's box keeps its sharp edges


def _pips_xml(oid: str, half) -> str:
    """White pips on every face of a box, drawn only (no contact, no mass): thin discs just proud of the face."""
    out = []
    k = 0
    for num, (ax, side) in DICE_FACES.items():
        a1, a2 = [i for i in range(3) if i != ax]
        edge = 2 * min(half[a1], half[a2])
        for u, v in PIPS[num]:
            p = [0.0, 0.0, 0.0]
            p[ax] = side * (half[ax] + 0.0002)
            p[a1], p[a2] = u * PIP_STEP * edge, v * PIP_STEP * edge
            z = [0, 0, 0]
            z[ax] = side
            out.append(f'<geom name="{oid}_pip{k}" type="cylinder" pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" '
                       f'zaxis="{z[0]} {z[1]} {z[2]}" size="{PIP_R * edge:.5f} 0.0004" rgba="0.97 0.97 0.95 1" '
                       f'contype="0" conaffinity="0" density="0" group="1"/>')
            k += 1
    return "".join(out)


def _place_xml(p: dict) -> str:
    if not p.get("xy"):
        return ""
    r, g, b = p["rgb"]
    rgba = f'rgba="{0.55 + 0.45 * r:.3f} {0.55 + 0.45 * g:.3f} {0.55 + 0.45 * b:.3f} 1"'
    x, y = p["xy"]
    if p["kind"] == "pad":
        return (f'<geom name="{p["id"]}" type="box" pos="{x} {y} {TABLE_Z + 0.0006}" size="{p["size"] / 2:.4f} '
                f'{p["size"] / 2:.4f} 0.0006" {rgba} contype="0" conaffinity="0"/>')
    return (f'<geom name="{p["id"]}" type="cylinder" pos="{x} {y} {TABLE_Z + 0.001}" size="{p["size"] / 2:.4f} 0.001" '
            f'{rgba} contype="0" conaffinity="0"/>')


def write_xml(name: str, spec: dict) -> str:
    """The scene file: pib, the table, the places and every object (at a neutral layout; seeds move them)."""
    from pibsim.scene import build_scene
    starts = sample_reach(spec, np.random.default_rng(0))[1] if spec.get("table") == "reach" else None
    lay = sample_layout(spec, np.random.default_rng(0), starts=starts)
    world = [_place_xml(p) for p in spec["places"]]
    world += [_object_xml(o, lay[o["id"]]["pos"], lay[o["id"]]["quat"]) for o in spec["objects"]]
    return build_scene(name=name, cup=False, place_marker=None, visual=False,
                       extra_world="    " + "\n    ".join(w for w in world if w) + "\n")


# ---- registry: generated scenes on the data volume --------------------------------------------------------
def scenes_dir() -> Path:
    return settings().data_dir / "scenes"


def spec_hash(spec: dict) -> str:
    return hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()[:8]


def _slug(text: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")
    return (s[:24].rstrip("_") or "scene")


def register(spec: dict, source: str = "plan") -> dict:
    """Check and store a described scene; returns {"id", "entry", "warnings"}. The same description gets
    the same id (stored once); a scene file is never overwritten. Raises SceneError with every problem."""
    probs, warns = check(spec)
    if probs:
        raise SceneError("; ".join(probs))
    norm = normalize(spec)
    h = spec_hash(norm)
    scene_id = f"gen_{_slug(norm['label'])}_{h}"
    path = scenes_dir() / f"{scene_id}.json"
    if not path.exists():
        write_json(path, {"id": scene_id, "created_at": now_iso(), "source": source, "hash": h,
                          "described": spec, "spec": norm, "warnings": warns})
    _cache["mtime"] = None
    return {"id": scene_id, "entry": entries()[scene_id], "warnings": warns}


_BUILTIN: dict = {}


def ensure_builtin() -> list[str]:
    """Register the described scenes of scenes.yaml (`described`) once per process and data folder; returns their
    ids. A description that does not pass the checks is left out (the others still come)."""
    key = str(scenes_dir())
    if key not in _BUILTIN:
        ids = []
        for spec in settings().scenes.get("described") or []:
            try:
                ids.append(register(spec, source="builtin")["id"])
            except (SceneError, OSError):
                continue
        _BUILTIN[key] = ids
    return list(_BUILTIN[key])


def register_mix(spec: dict, variants: dict, source: str = "learned_block") -> dict:
    """A described scene whose object `oid` is drawn per layout from several described objects, for one network
    trained across objects (a learned building block). variants: {oid: [object descriptions without id]}; the
    scene's own object is the first choice. Each object in its place must pass the scene's checks. Stored like a
    described scene (never overwritten), with doc["variants"]; its network also sees the object's kind and size
    (observation objects_cam_desc)."""
    probs, warns = check(spec)
    norm = normalize(spec) if not probs else None
    var_norm: dict = {}
    for oid, alts in variants.items():
        if not any(o["id"] == oid for o in spec["objects"]):
            probs.append(f"variants for {oid!r}: no such object in the scene")
            continue
        for alt in alts:
            sp = copy.deepcopy(spec)
            sp["objects"] = [dict(alt, id=oid) if o["id"] == oid else o for o in sp["objects"]]
            p2, w2 = check(sp)
            probs += [f"variant {alt.get('label', '?')}: {x}" for x in p2]
            warns += [f"variant {alt.get('label', '?')}: {x}" for x in w2]
            if not p2:
                var_norm.setdefault(oid, []).append(next(o for o in normalize(sp)["objects"] if o["id"] == oid))
    if probs:
        raise SceneError("; ".join(probs))
    h = spec_hash({"spec": norm, "variants": var_norm})
    scene_id = f"gen_{_slug(norm['label'])}_{h}"
    path = scenes_dir() / f"{scene_id}.json"
    if not path.exists():
        write_json(path, {"id": scene_id, "created_at": now_iso(), "source": source, "hash": h,
                          "described": spec, "spec": norm, "variants": var_norm, "warnings": warns})
    _cache["mtime"] = None
    return {"id": scene_id, "entry": entries()[scene_id], "warnings": warns}


SHAPES = ("box", "cylinder", "cup", "sphere", "bowl")


def descriptor(o: dict) -> np.ndarray:
    """What a network across objects is told about the object: its kind (one-hot) and its described width and
    height in metres (not a varied size: the robot knows what it was told, not the draw)."""
    half = o.get("half_described") or o["half"]
    one = [1.0 if o["shape"] == k else 0.0 for k in SHAPES]
    return np.array(one + [2.0 * float(half[0]), 2.0 * float(half[2])], np.float32)


def load(scene_id: str) -> dict:
    doc = read_json(scenes_dir() / f"{scene_id}.json")
    if doc is None:
        raise KeyError(scene_id)
    return doc


def entry(doc: dict) -> dict:
    """The catalogue entry (the same keys as a scene in scenes.yaml)."""
    spec = doc["spec"]
    gen = settings().scenes.get("generic") or {}
    objects = {}
    for o in spec["objects"]:
        objects[o["id"]] = {"label": o["label"], "kind": o["shape"], "size_cm": o["size_cm"], "start": o["start"],
                            "fixed": o["fixed"], "grasps": o["grasps"], "colour": o["colour"],
                            **({"start_on": o["start_on"]} if o["start_on"] else {}),
                            **({"pattern": o["pattern"]} if o.get("pattern") else {})}
    places = {p["id"]: {"label": p["label"], "kind": p["kind"], **({"object": p["object"]} if p["object"] else {}),
                        **({"xy": p["xy"]} if p.get("xy") else {})} for p in spec["places"]}
    desc = spec["description"] or spec["label"]
    parts = [f"{o['label']} ({o['shape']} {' x '.join(f'{v:g}' for v in o['size_cm'])} cm, {o['mass_kg'] * 1000:.0f} g"
             + (", dice pips" if o.get("pattern") == "dice" else "")
             + (", fixed" if o["fixed"] else "") + (f", starts {o['start'].replace('_', ' ')}" if o["start"] != "upright" else "")
             + (f", on {o['start_on']}" if o["start_on"] else "")
             + (f", grasps: {'/'.join(o['grasps'])}" if o["grasps"] else (", no grasp fits" if not o["fixed"] else "")) + ")"
             for o in spec["objects"]]
    var = doc.get("variants") or {}
    if var:
        for oid, alts in var.items():
            objects[oid]["variants"] = [{"label": a["label"], "kind": a["shape"], "size_cm": a["size_cm"],
                                         "grasps": a["grasps"]} for a in alts]
            parts.append(f"{oid} is drawn per layout from: " + ", ".join(
                [objects[oid]["label"]] + [f"{a['label']} ({a['shape']} {' x '.join(f'{v:g}' for v in a['size_cm'])} cm)"
                                           for a in alts]))
    randomize = list(gen.get("randomize") or [])
    anywhere = spec.get("table") == "reach"
    if anywhere and randomize:                       # the first line is about where the objects start
        randomize[0] = (f"pads and objects at new spots anywhere in pib's reach every layout (objects at any heading, "
                        f"{REACH_GAPS['objects'] * 100:.0f} cm apart; pads {REACH_GAPS['places'] * 100:.0f} cm apart)")
    return {
        "label": spec["label"], "kind": "generic", "generated": True, **({"mixed": True} if var else {}),
        **({"layout": "anywhere"} if anywhere else {}),
        "description": f"{desc} Generated from a description: {'; '.join(parts)}. Right arm only.",
        "builder": "skill_lab.scene_spec:build", "arms": ["right"],
        "objects": objects, "places": places,
        "success_tests": copy.deepcopy(gen.get("success_tests") or {}),
        "others_must_stay_cm": gen.get("others_must_stay_cm", 2.0),
        "observation": "objects_cam_desc" if var else gen.get("observation", "objects_cam"),
        "training": copy.deepcopy(gen.get("training") or {"wired": True, "template": "generic"}),
        "randomize": randomize,
        "created_at": doc.get("created_at"), "source": doc.get("source"), "warnings": doc.get("warnings") or [],
    }


def entries() -> dict:
    """Every generated scene's catalogue entry, reread when the folder changes."""
    d = scenes_dir()
    try:
        mtime = (d.stat().st_mtime_ns, len(list(d.glob("gen_*.json"))))
    except FileNotFoundError:
        return {}
    with _lock:
        if _cache["mtime"] != mtime or _cache.get("dir") != str(d):
            out = {}
            for f in sorted(d.glob("gen_*.json")):
                doc = read_json(f)
                if doc and doc.get("spec"):
                    try:
                        out[doc["id"]] = entry(doc)
                    except Exception:            # a damaged file must not hide the other scenes
                        continue
            _cache.update(mtime=mtime, entries=out, dir=str(d))
        return dict(_cache["entries"])


# ---- the twin --------------------------------------------------------------------------------------------
def object_spec(tw: Twin, object_id: str) -> dict:
    return next(o for o in tw.scene["objects"] if o["id"] == object_id)


def place_spec(tw: Twin, place_id: str) -> dict:
    return next(p for p in tw.scene["places"] if p["id"] == place_id)


def half_now(tw: Twin, object_id: str) -> float:
    """Half height of the object as it lies now."""
    o = object_spec(tw, object_id)
    b = tw.sim.m.body(object_id).id
    return vertical_half(o["half"], tw.sim.d.xmat[b].reshape(3, 3))


def centre_push(o: dict) -> float:
    """How far behind the visible surface the object's centre is (the camera measures the surface). The rule
    before 21 Nov; camera_offset() measures it per object instead and falls back to this."""
    if o["radius"]:
        return float(o["radius"])
    return float((o["half"][0] + o["half"][1]) / 2)


# A ball's silhouette fills about a third of the box its corners project to (a cube's: three quarters): with the
# cube's share the camera judged a fully visible 5 cm ball "mostly hidden" in 16 of 25 layouts (21 Nov).
SILHOUETTE_FILL = {"sphere": 0.30}
_OFFSETS: dict = {}
# An open container's camera point in the lower half of its height is the floor inside it, not its front wall:
# the camera looked into the bowl (21 Nov, 60 bowl layouts: points below half height were 28-67 mm off with
# the offset, the ray to the bowl's centre height 4-38 mm; no box, can, mug or ball point came below 0.49).
OPEN_CONTAINERS = ("bowl", "cup")
INSIDE_BELOW = 0.5


def inside_hit(o: dict, point, table_z: float = TABLE_Z) -> bool:
    """Whether the camera's point of this object lies on the floor inside it (an open container seen from
    above), so that its centre is better found on the ray at the centre's height."""
    if o.get("shape") not in OPEN_CONTAINERS:
        return False
    h = 2.0 * float(o["half"][2])
    return h > 0 and float(point[2]) - table_z < INSIDE_BELOW * h


def _clean_camera(sim, oid: str, spec_o: dict):
    """A noise-free OAK-D Lite on the same robot: no matching noise, holes, box jitter, misses or calibration
    errors (the detector's geometry only)."""
    from pibsim.oak import OakDLite, sample_params
    prm = sample_params(np.random.default_rng(0))
    prm.update(sigma_pix=0.0, sigma_common=0.0, hole_plain=0.0, hole_other=0.0, depth_scale=0.0, bbox_sigma_px=0.0,
               bbox_bias_px=np.zeros(2), bbox_scale_sigma=0.0, miss_prob=0.0, f_err=0.0, c_err=np.zeros(2),
               cam_rot_sd=0.0, cam_trans_sd=0.0, head_offset_sd=0.0, max_disp=190.0, worst=False)
    cam = OakDLite(sim, np.random.default_rng(0), params=prm, targets=[oid])
    cam.dR, cam.dt, cam.head_off = np.eye(3), np.zeros(3), np.zeros(2)
    if spec_o["shape"] in ("cup", "bowl", "sphere"):
        cam.box_override = {oid: (np.zeros(3), np.array(spec_o["half"], float))}
    if spec_o["shape"] in SILHOUETTE_FILL:
        cam.fill = {oid: SILHOUETTE_FILL[spec_o["shape"]]}
    return cam


def camera_offset(tw, oid: str) -> tuple[float, float] | None:
    """(a, b): the object's centre lies a metres further along the camera ray's horizontal direction and b metres
    higher than the point the camera measures. The camera takes the median depth inside the central half of its
    detection box, which lies on the visible surface: the front of a box or a can, the inside of a bowl (where
    pushing back by the bowl's radius put the estimate 2-8 cm off, 21 Nov). Measured once per scene and object in
    this process, noise-free, at nine spots of the object's area and averaged (a factory calibration of the
    detector's geometry; a per-spot table fitted the noise-free geometry but not the noisy camera, and a ray-plane
    estimate was worse for everything but bowls). Spots where the camera looked into a container are left out
    (inside_hit: those points are placed on the ray). None if the object was never seen (then the old rule)."""
    import mujoco
    o = object_spec(tw, oid)
    key = (tw.scene_id, oid, tuple(round(float(v), 4) for v in o["half"]))     # a varied object: its own size
    if key in _OFFSETS:
        return _OFFSETS[key]
    sim = tw.sim
    m, d = sim.m, sim.d
    keep = mujoco.MjData(m)
    mujoco.mj_copyData(keep, m, d)                  # the whole state back afterwards (solver warm start included)
    res = None
    try:
        cam = _clean_camera(sim, oid, o)
        cam.aim_head()
        b_id = m.body(oid).id
        free = m.body_jntnum[b_id] > 0 and m.jnt_type[m.body_jntadr[b_id]] == mujoco.mjtJoint.mjJNT_FREE
        adr = m.jnt_qposadr[m.body_jntadr[b_id]] if free else None
        area = start_area(tw.scene, o)
        (x0, y0), (x1, y1) = area
        spots = [(x, y) for x in np.linspace(x0, x1, 3) for y in np.linspace(y0, y1, 3)] if free else [None]
        a_s, b_s = [], []
        for spot in spots:
            if spot is not None:                    # a fixture stays where it is: one measurement there
                d.qpos[adr:adr + 3] = (spot[0], spot[1], float(keep.qpos[adr + 2]))
                d.qpos[adr + 3:adr + 7] = (1.0, 0.0, 0.0, 0.0)
            mujoco.mj_forward(m, d)
            est = cam.measure(oid)
            if est is None or inside_hit(o, est):    # a look into the container: found on the ray instead
                continue
            pb, _ = cam.believed
            ray = np.asarray(est) - pb
            e1 = np.array([ray[0], ray[1], 0.0]) / max(1e-9, float(np.linalg.norm(ray[:2])))
            delta = d.xpos[b_id] - np.asarray(est)
            a_s.append(float(delta @ e1))
            b_s.append(float(delta[2]))
        if a_s:
            res = (float(np.mean(a_s)), float(np.mean(b_s)))
    finally:
        mujoco.mj_copyData(d, m, keep)
    _OFFSETS[key] = res
    return res


def attach_camera(sim, rng, spec: dict):
    """The simulated OAK-D Lite watching every object (a cup's walls are measured as one box)."""
    from pibsim.oak import OakDLite
    ids = [o["id"] for o in spec["objects"]]
    cam = OakDLite(sim, rng, targets=ids)
    cam.box_override = {o["id"]: (np.zeros(3), np.array(o["half"], float)) for o in spec["objects"]
                        if o["shape"] in ("cup", "bowl", "sphere")}
    cam.fill = {o["id"]: SILHOUETTE_FILL[o["shape"]] for o in spec["objects"] if o["shape"] in SILHOUETTE_FILL}
    cam.aim_head()
    prev = sim.on_tick

    def on_tick():
        cam.step()
        if prev is not None:
            prev()
    sim.on_tick = on_tick
    sim.cam = cam
    return cam


# ---- varied objects (a training option: data.vary in the recipe) ----------------------------------------
VARY_DEFAULT = {"size": 0.12, "mass": [0.6, 1.6], "friction": [0.6, 1.4]}


def varied_spec(spec: dict, seed: int, vary: dict) -> tuple[dict, dict]:
    """A copy of the scene with every movable object's size drawn around its described size (width and height
    each by up to +-vary["size"], a ball as a whole), and {id: (s_xy, s_z)}. The draws come from their own
    stream, so the seed's other draws stay as they were."""
    import copy
    vrng = np.random.default_rng([int(seed), 1777])
    a = float(vary.get("size", VARY_DEFAULT["size"]))
    out = copy.deepcopy(spec)
    scales = {}
    for o in out["objects"]:
        if o["fixed"] or a <= 0:
            continue
        sxy = float(vrng.uniform(1 - a, 1 + a))
        sz = sxy if o["shape"] == "sphere" else float(vrng.uniform(1 - a, 1 + a))
        o["half_described"] = list(o["half"])
        o["half"] = [round(o["half"][0] * sxy, 5), round(o["half"][1] * sxy, 5), round(o["half"][2] * sz, 5)]
        if o.get("radius"):
            o["radius"] = round(float(o["radius"]) * sxy, 5)
        sc = o.get("size_cm") or []
        if o["shape"] in ("box",) and len(sc) == 3:
            o["size_cm"] = [round(sc[0] * sxy, 2), round(sc[1] * sxy, 2), round(sc[2] * sz, 2)]
        elif len(sc) >= 2:
            o["size_cm"] = [round(sc[0] * sxy, 2), round(sc[1] * sz, 2)] + list(sc[2:])
        elif len(sc) == 1:
            o["size_cm"] = [round(sc[0] * sxy, 2)]
        scales[o["id"]] = (sxy, sz)
    return out, scales


def _scale_body(m, body: int, sxy: float, sz: float) -> None:
    """Scale one object's geoms (sizes, offsets, bounding volumes) and its centre of mass in the body frame."""
    import mujoco
    for g in range(m.body_geomadr[body], m.body_geomadr[body] + m.body_geomnum[body]):
        t = int(m.geom_type[g])
        sz_ = m.geom_size[g]
        if t == int(mujoco.mjtGeom.mjGEOM_BOX):
            sz_[:] = (sz_[0] * sxy, sz_[1] * sxy, sz_[2] * sz)
            ext = sz_.copy()
        elif t == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            sz_[0], sz_[1] = sz_[0] * sxy, sz_[1] * sz
            ext = np.array([sz_[0], sz_[0], sz_[1]])
        elif t == int(mujoco.mjtGeom.mjGEOM_SPHERE):
            sz_[0] *= sxy
            ext = np.array([sz_[0]] * 3)
        else:
            continue
        m.geom_pos[g] *= (sxy, sxy, sz)
        m.geom_rbound[g] = float(np.linalg.norm(ext))
        m.geom_aabb[g] = np.r_[np.zeros(3), ext]
    m.body_ipos[body] *= (sxy, sxy, sz)


def build(scene_id: str, seed: int, record: bool = True, vary: dict | None = None) -> Twin:
    """The described scene for one seed (draws in a fixed order, so a seed always means the same layout).
    vary (a training option): objects of other sizes, masses and frictions than described, drawn per seed
    (VARY_DEFAULT; the blocks and tests see the drawn sizes, the network only the camera)."""
    import mujoco
    from pibsim import realism as R
    from pibsim.robot import Pib
    from pibsim.skills import Q_READY_L, Q_READY_R

    doc = load(scene_id)
    spec = doc["spec"]
    picked: dict = {}
    if doc.get("variants"):                          # a scene across objects: this layout's object, own stream
        spec = copy.deepcopy(spec)
        vr = np.random.default_rng([int(seed), 1779])
        for oid, alts in sorted(doc["variants"].items()):
            choices = [next(o for o in spec["objects"] if o["id"] == oid)] + list(alts)
            k = int(vr.integers(len(choices)))
            spec["objects"] = [copy.deepcopy(choices[k]) if o["id"] == oid else o for o in spec["objects"]]
            picked[oid] = (k, choices[k]["label"])
        spec["descriptor"] = True
    key = scene_id + "".join(f"_v{oid}{k}" for oid, (k, _) in sorted(picked.items()))
    path = _scene_file(key, lambda: write_xml(f"scene_sl_{key}_{os.getpid()}.xml", spec))
    moved: dict = {}
    rng = np.random.default_rng(seed)
    starts = None
    if spec.get("table") == "reach":                 # "anywhere": new spots for the pads and the objects every seed
        spec = copy.deepcopy(spec)
        moved, starts = sample_reach(spec, np.random.default_rng([int(seed), 1780]))
        for p in spec["places"]:
            if p["id"] in moved:
                p["xy"] = moved[p["id"]]
    scales: dict = {}
    if vary:
        vary = {**VARY_DEFAULT, **vary}
        spec, scales = varied_spec(spec, seed, vary)
    lay = sample_layout(spec, rng, starts=starts)
    fr = float(rng.uniform(0.7, 1.3))
    movable = [o for o in spec["objects"] if not o["fixed"]]
    mass = {o["id"]: o["mass_kg"] * float(rng.uniform(0.8, 1.25)) for o in movable}
    if vary:                                         # wider ranges, from their own stream
        vrng = np.random.default_rng([int(seed), 1778])
        fr = float(vrng.uniform(*vary["friction"]))
        mass = {o["id"]: o["mass_kg"] * float(vrng.uniform(*vary["mass"])) for o in movable}
    sim = Pib(path)
    m = sim.m
    for pid, xy in moved.items():                    # the pads are static geoms of the scene file
        m.geom_pos[m.geom(pid).id, :2] = xy
    for o in spec["objects"]:
        b = m.body(o["id"]).id
        sxy, sz = scales.get(o["id"], (1.0, 1.0))
        if (sxy, sz) != (1.0, 1.0):
            _scale_body(m, b, sxy, sz)
            m.body_inertia[b] *= np.array([(sxy ** 2 + sz ** 2) / 2, (sxy ** 2 + sz ** 2) / 2, sxy ** 2])
        for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
            m.geom_friction[g, 0] = fr
        if o["id"] in mass:
            scale = mass[o["id"]] / max(1e-9, float(m.body_mass[b]))
            m.body_mass[b] *= scale
            m.body_inertia[b] *= scale
    mujoco.mj_setConst(m, sim.d)
    sim.record = record
    R.apply_measured(sim, rng)
    mujoco.mj_resetData(m, sim.d)
    for o in movable:
        a = sim.qadr[f"{o['id']}_free"]
        sim.d.qpos[a:a + 3] = lay[o["id"]]["pos"]
        sim.d.qpos[a + 3:a + 7] = lay[o["id"]]["quat"]
    sim.grip = "pinch"
    sim.teleport(Q_READY_R, 0.0, Q_READY_L)
    sim.yaw = 0.0
    sim.hold(0.4)
    cam = attach_camera(sim, rng, spec)
    sim.hold(0.2)
    layout = {k: [round(v["pos"][0], 4), round(v["pos"][1], 4), round(math.degrees(v["yaw"]), 1)] for k, v in lay.items()}
    info = {"friction": round(fr, 3), "mass_g": {k: round(v * 1000, 1) for k, v in mass.items()}}
    if scales:
        info["size_scale"] = {k: [round(a, 3), round(b, 3)] for k, (a, b) in scales.items()}
    if picked:
        info["variant"] = {oid: label for oid, (_, label) in picked.items()}
    if moved:
        info["places"] = moved
    tw = Twin(scene_id, seed, sim, cam, rng, layout, info, scene=spec)
    tw.ctx["start"] = {o["id"]: tw.object_pos(o["id"]).copy() for o in spec["objects"]}
    return tw

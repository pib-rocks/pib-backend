"""An object from a 3D model file (STL, OBJ, PLY, GLB, glTF, OFF) instead of a camera scan (Mazen, 22 Nov).

The file is measured like a scan: its size along the table and up, and its kind (box, cylinder, cup, sphere or an
irregular footprint), then saved as an object folder next to the scans (<data>/objects/<name>-<time>/, a new folder
every time) with the same object.json, so the Studio lists it, Claude reads its size and a described scene can use
it (`from_scan`). The original file is kept as it came.

Units: glTF/GLB are metres by definition; STL, OBJ, PLY and OFF carry no unit and CAD exports are mostly millimetres,
so `auto` reads them as millimetres unless that makes the object smaller than 5 mm (then metres, or centimetres if
that fits pib's 1-60 cm better). Up: glTF is y-up, the others z-up, unless the request says otherwise.
"""

from __future__ import annotations

import io
import json
import re
from datetime import datetime
from pathlib import Path

import numpy as np

TYPES = ("stl", "obj", "ply", "glb", "gltf", "off")
UNITS = {"mm": 0.001, "cm": 0.01, "m": 1.0}


class MeshError(ValueError):
    pass


def _load(data: bytes, ext: str):
    import trimesh
    try:
        m = trimesh.load(io.BytesIO(data), file_type=ext, force="mesh", process=True)
    except Exception as exc:                    # a broken or unsupported file: say so plainly
        raise MeshError(f"the {ext.upper()} file could not be read: {type(exc).__name__}: {exc}") from exc
    if m is None or getattr(m, "is_empty", True) or len(getattr(m, "faces", [])) == 0:
        raise MeshError(f"the {ext.upper()} file has no triangles")
    return m


def _scale(ext: str, units: str, extent: float) -> tuple[float, str]:
    if units in UNITS:
        return UNITS[units], units
    if ext in ("glb", "gltf"):
        return 1.0, "m"
    if extent * 0.001 >= 0.005:
        return 0.001, "mm"
    for u in ("cm", "m"):                       # tiny in millimetres: it was drawn in centimetres or metres
        if 0.01 <= extent * UNITS[u] <= 0.6:
            return UNITS[u], u
    return 0.001, "mm"


def _up_rotation(ext: str, up: str) -> tuple[np.ndarray, str]:
    axis = up if up in ("x", "y", "z") else ("y" if ext in ("glb", "gltf") else "z")
    if axis == "z":
        R = np.eye(3)
    elif axis == "y":                           # y up -> z up
        R = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)
    else:                                       # x up -> z up
        R = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float)
    return R, axis


def _colour(m) -> list[int] | None:
    try:
        vis = m.visual
        if getattr(vis, "kind", None) == "vertex" and len(vis.vertex_colors):
            return [int(round(v)) for v in np.asarray(vis.vertex_colors, float)[:, :3].mean(axis=0)]
        if getattr(vis, "kind", None) == "face" and len(vis.face_colors):
            return [int(round(v)) for v in np.asarray(vis.face_colors, float)[:, :3].mean(axis=0)]
        mat = getattr(vis, "material", None)
        f = getattr(mat, "baseColorFactor", None)
        if f is not None:
            f = np.asarray(f, float)[:3]
            f = f if f.max() > 1.0 else f * 255.0
            if np.ptp(f) > 1 or f.mean() < 250:  # trimesh's default white is no information
                return [int(round(v)) for v in f]
    except Exception:
        pass
    return None


def measure(vertices: np.ndarray, faces: np.ndarray, watertight: bool, volume: float | None) -> dict:
    """The size and kind of a mesh in table axes (metres, z up), as a camera scan reports them."""
    import trimesh
    from scipy.spatial import ConvexHull
    v = np.asarray(vertices, float)
    lo, hi = v.min(axis=0), v.max(axis=0)
    lx, ly, lz = (hi - lo).tolist()
    hull = trimesh.Trimesh(v, faces, process=False).convex_hull
    fill = float(hull.volume) / max(lx * ly * lz, 1e-12)
    xy = v[:, :2]
    h2 = ConvexHull(xy)
    foot = xy[h2.vertices]
    circ = float(h2.volume) / max(lx * ly, 1e-12)      # 2-D hull area over its bounding rectangle
    round_foot = abs(lx - ly) <= 0.1 * max(lx, ly) and 0.70 <= circ <= 0.84
    out: dict = {"views": 0, "height_m": round(lz, 4), "fill": round(fill, 3), "footprint_fill": round(circ, 3)}
    if circ >= 0.93 and fill >= 0.85:
        out.update(shape="box", length_m=round(max(lx, ly), 4), width_m=round(min(lx, ly), 4))
    elif round_foot and abs(lz - lx) <= 0.12 * max(lx, lz) and 0.42 <= fill <= 0.62:
        out.update(shape="sphere", diameter_m=round((lx + ly + lz) / 3, 4))
    elif round_foot and fill >= 0.66:
        d = round((lx + ly) / 2, 4)
        hollow = watertight and volume is not None and volume / max(float(hull.volume), 1e-12) < 0.6
        out.update(shape="cup" if hollow else "cylinder", diameter_m=d)
    else:
        out.update(shape="irregular")
    out["footprint_m"] = [[round(float(x - (lo[0] + hi[0]) / 2), 4), round(float(y - (lo[1] + hi[1]) / 2), 4)]
                          for x, y in foot]
    return out


def _slug(name: str) -> str:
    return "-".join(re.sub(r"[^a-z0-9]+", " ", name.lower()).split())[:40].strip("-") or "object"


def save(root: Path, name: str, filename: str, data: bytes, units: str = "auto", up: str = "auto",
         max_bytes: int = 50_000_000) -> Path:
    """Measure the model file and write a new object folder under root; returns the folder."""
    ext = Path(filename or "").suffix.lower().lstrip(".")
    if ext not in TYPES:
        raise MeshError(f"{filename or 'the file'}: use one of " + ", ".join(t.upper() for t in TYPES))
    if not data:
        raise MeshError("the file is empty")
    if len(data) > max_bytes:
        raise MeshError(f"the file is {len(data) / 1e6:.0f} MB; at most {max_bytes / 1e6:.0f} MB")
    m = _load(data, ext)
    R, up_axis = _up_rotation(ext, up)
    v = np.asarray(m.vertices, float) @ R.T
    s, unit = _scale(ext, units, float(np.ptp(v, axis=0).max()))
    v = v * s
    v = v - np.array([(v[:, 0].min() + v[:, 0].max()) / 2, (v[:, 1].min() + v[:, 1].max()) / 2, v[:, 2].min()])
    size = np.ptp(v, axis=0)
    if size.max() > 1.5 or size.max() < 0.003:
        raise MeshError(f"read as {unit} the object is {size.max() * 100:.1f} cm across: choose the units")
    vol = float(m.volume) * s ** 3 if m.is_watertight else None
    measured = measure(v, np.asarray(m.faces), bool(m.is_watertight), vol)
    rgb = _colour(m)
    name = (name or Path(filename).stem).strip() or "object"
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out = root / f"{_slug(name)}-{stamp}"
    i = 1
    while out.exists():                          # never write into an existing folder
        out = root / f"{_slug(name)}-{stamp}-{i}"
        i += 1
    out.mkdir(parents=True)
    (out / f"original.{ext}").write_bytes(data)
    import trimesh
    glb_v = v @ np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float).T        # z up -> y up, as the scans' GLB
    glb = trimesh.Trimesh(glb_v, np.asarray(m.faces), process=False)
    if rgb:
        glb.visual.face_colors = rgb + [255]
    (out / "object.glb").write_bytes(glb.export(file_type="glb"))
    files = {"report": "object.json", "glb": "object.glb", "original": f"original.{ext}", "photos": []}
    try:                                         # a picture for the Studio's card (a model has no photos)
        from .object_pictures import mesh_picture
        (out / "picture.png").write_bytes(mesh_picture(v, np.asarray(m.faces), rgb))
        files["picture"] = "picture.png"
    except Exception:                            # the object stands without it
        pass
    report = {
        "name": name, "created_at": datetime.now().isoformat(timespec="seconds"),
        "source": {"source": "mesh upload", "file": filename, "format": ext, "units": unit, "scale": s,
                   "up": up_axis, "triangles": int(len(m.faces)), "watertight": bool(m.is_watertight)},
        "measured": measured, "colour": {"rgb": rgb} if rgb else {},
        "files": files,
        "twin": {"note": "from a 3D model file: the scene builder uses the measured size (from_scan)"},
    }
    (out / "object.json").write_text(json.dumps(report, indent=1))
    return out


def size_text(measured: dict) -> str:
    """The size line for sphere and cup reports (the scanner itself reports boxes, cylinders and footprints)."""
    mm = lambda k: f"{measured[k] * 1000:.1f}"
    if measured.get("shape") == "sphere":
        return f"sphere, diameter {mm('diameter_m')} mm"
    if measured.get("shape") == "cup":
        return f"cup (open container), diameter {mm('diameter_m')} mm, height {mm('height_m')} mm"
    return ""

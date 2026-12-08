"""What a scan leaves behind: object.json, the measured shape as GLB, detector thresholds and photos."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import cv2
import numpy as np


def _srgb_to_linear(c):
    c = np.clip(np.asarray(c, float) / 255.0, 0, 1)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def box_mesh(l: float, w: float, h: float):
    """Box standing on z = 0, centred in x and y. Flat normals (24 vertices)."""
    x, y = l / 2, w / 2
    faces = [((0, 0, 1), [(-x, -y, h), (x, -y, h), (x, y, h), (-x, y, h)]),
             ((0, 0, -1), [(-x, y, 0), (x, y, 0), (x, -y, 0), (-x, -y, 0)]),
             ((1, 0, 0), [(x, -y, 0), (x, y, 0), (x, y, h), (x, -y, h)]),
             ((-1, 0, 0), [(-x, y, 0), (-x, -y, 0), (-x, -y, h), (-x, y, h)]),
             ((0, 1, 0), [(x, y, 0), (-x, y, 0), (-x, y, h), (x, y, h)]),
             ((0, -1, 0), [(-x, -y, 0), (x, -y, 0), (x, -y, h), (-x, -y, h)])]
    return _quads(faces)


def _quads(faces):
    v, n, idx = [], [], []
    for normal, quad in faces:
        b = len(v)
        v += quad
        n += [normal] * 4
        idx += [b, b + 1, b + 2, b, b + 2, b + 3]
    return np.array(v, np.float32), np.array(n, np.float32), np.array(idx, np.uint32)


def prism_mesh(polygon, h: float):
    """A convex footprint (x, y list, counter-clockwise) extruded to height h."""
    p = np.asarray(polygon, float)
    if len(p) < 3:
        raise ValueError("footprint needs 3 points")
    area = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    if area < 0:
        p = p[::-1]
    c = p.mean(axis=0)
    v, n, idx = [], [], []
    for z, up in ((h, 1), (0.0, -1)):                # caps as fans around the centroid
        b = len(v)
        v.append((c[0], c[1], z))
        n.append((0, 0, up))
        for q in p:
            v.append((q[0], q[1], z))
            n.append((0, 0, up))
        k = len(p)
        for i in range(k):
            a, bb = b + 1 + i, b + 1 + (i + 1) % k
            idx += [b, a, bb] if up > 0 else [b, bb, a]
    for i in range(len(p)):                          # walls
        a, bq = p[i], p[(i + 1) % len(p)]
        e = bq - a
        nn = np.array([e[1], -e[0], 0.0])
        nn /= max(np.linalg.norm(nn), 1e-12)
        b = len(v)
        v += [(a[0], a[1], 0), (bq[0], bq[1], 0), (bq[0], bq[1], h), (a[0], a[1], h)]
        n += [tuple(nn)] * 4
        idx += [b, b + 1, b + 2, b, b + 2, b + 3]
    return np.array(v, np.float32), np.array(n, np.float32), np.array(idx, np.uint32)


def cylinder_mesh(d: float, h: float, segments: int = 48):
    r = d / 2
    ring = [(r * math.cos(2 * math.pi * i / segments), r * math.sin(2 * math.pi * i / segments))
            for i in range(segments)]
    v, n, idx = prism_mesh(ring, h)
    # smooth the wall normals (the prism made flat ones)
    walls = slice(2 * (segments + 1), None)
    xy = v[walls, :2]
    nn = np.column_stack([xy / np.linalg.norm(xy, axis=1, keepdims=True), np.zeros(len(xy))])
    n[walls] = nn
    return v, n, idx


def write_glb(path: Path, mesh, rgb, name: str) -> None:
    """A one-mesh GLB, y up as glTF wants (the table's z becomes y)."""
    v, n, idx = mesh
    swap = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], np.float32)   # z up -> y up
    v, n = v @ swap.T, n @ swap.T
    bin_ = bytearray()

    def view(data: bytes, target: int) -> int:
        while len(bin_) % 4:
            bin_.append(0)
        views.append({"buffer": 0, "byteOffset": len(bin_), "byteLength": len(data), "target": target})
        bin_.extend(data)
        return len(views) - 1

    views: list = []
    acc = [{"bufferView": view(v.tobytes(), 34962), "componentType": 5126, "count": len(v), "type": "VEC3",
            "min": v.min(axis=0).tolist(), "max": v.max(axis=0).tolist()},
           {"bufferView": view(n.tobytes(), 34962), "componentType": 5126, "count": len(n), "type": "VEC3"},
           {"bufferView": view(idx.tobytes(), 34963), "componentType": 5125, "count": len(idx), "type": "SCALAR"}]
    gltf = {"asset": {"version": "2.0", "generator": "pib object_scan"}, "scene": 0,
            "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
            "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "indices": 2,
                                                      "material": 0}]}],
            "materials": [{"name": "measured colour", "pbrMetallicRoughness": {
                "baseColorFactor": _srgb_to_linear(rgb).tolist() + [1.0], "metallicFactor": 0.0,
                "roughnessFactor": 0.6}}],
            "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": 0}]}
    while len(bin_) % 4:
        bin_.append(0)
    gltf["buffers"][0]["byteLength"] = len(bin_)
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((4 - len(js) % 4) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(bin_)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(bin_), 0x004E4942) + bytes(bin_))


def write_mesh_glb(path: Path, parts: list[dict], name: str) -> None:
    """Several triangle meshes in one GLB, y up. Each part: vertices (N, 3) in the table frame (z up), faces
    (M, 3), optional normals and vertex colours (N, 3, 0-1). Double-sided: scanned surfaces are open."""
    swap = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], np.float32)
    bin_, views, acc, prims = bytearray(), [], [], []

    def view(data: bytes, target: int) -> int:
        while len(bin_) % 4:
            bin_.append(0)
        views.append({"buffer": 0, "byteOffset": len(bin_), "byteLength": len(data), "target": target})
        bin_.extend(data)
        return len(views) - 1

    def accessor(arr: np.ndarray, ctype: int, kind: str, target: int, minmax: bool = False) -> int:
        a = {"bufferView": view(arr.tobytes(), target), "componentType": ctype,
             "count": int(arr.shape[0]) if kind != "SCALAR" else int(arr.size), "type": kind}
        if minmax:
            a["min"] = arr.min(axis=0).astype(float).tolist()
            a["max"] = arr.max(axis=0).astype(float).tolist()
        acc.append(a)
        return len(acc) - 1

    for part in parts:
        v = (np.asarray(part["vertices"], np.float32) @ swap.T).astype(np.float32)
        f = np.asarray(part["faces"], np.uint32).reshape(-1)
        if not len(v) or not len(f):
            continue
        n = part.get("normals")
        attrs = {"POSITION": accessor(v, 5126, "VEC3", 34962, minmax=True)}
        if n is not None:
            attrs["NORMAL"] = accessor((np.asarray(n, np.float32) @ swap.T).astype(np.float32), 5126, "VEC3", 34962)
        if part.get("colours") is not None:
            attrs["COLOR_0"] = accessor(np.asarray(part["colours"], np.float32), 5126, "VEC3", 34962)
        prims.append({"attributes": attrs, "indices": accessor(f, 5125, "SCALAR", 34963), "material": 0, "mode": 4})
    gltf = {"asset": {"version": "2.0", "generator": "pib object_scan"}, "scene": 0,
            "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
            "meshes": [{"name": name, "primitives": prims}],
            "materials": [{"name": "scanned colours", "doubleSided": True, "pbrMetallicRoughness": {
                "baseColorFactor": [1, 1, 1, 1], "metallicFactor": 0.0, "roughnessFactor": 0.8}}],
            "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": 0}]}
    while len(bin_) % 4:
        bin_.append(0)
    gltf["buffers"][0]["byteLength"] = len(bin_)
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((4 - len(js) % 4) % 4)
    with open(path, "wb") as fh:
        fh.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(bin_)))
        fh.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        fh.write(struct.pack("<II", len(bin_), 0x004E4942) + bytes(bin_))


def mujoco_geom(fused: dict, rgb) -> str:
    """The object for the twin's scene file: MuJoCo sizes are half-extents (box) or radius and half-height."""
    r, g, b = (c / 255 for c in rgb)
    h = fused["height_m"]
    if fused["shape"] == "box":
        size = f"{fused['length_m'] / 2:.4f} {fused['width_m'] / 2:.4f} {h / 2:.4f}"
        kind = "box"
    elif fused["shape"] == "cylinder":
        size = f"{fused['diameter_m'] / 2:.4f} {h / 2:.4f}"
        kind = "cylinder"
    else:
        fp = np.asarray(fused["footprint_m"])
        ext = fp.max(axis=0) - fp.min(axis=0)
        size = f"{ext[0] / 2:.4f} {ext[1] / 2:.4f} {h / 2:.4f}"
        kind = "box"
    return f'<geom type="{kind}" size="{size}" rgba="{r:.3f} {g:.3f} {b:.3f} 1"/>'


def save_scan(out_dir: Path, report: dict, photos: list[tuple[str, np.ndarray]]) -> dict:
    """Write everything into a new folder (never into an existing one). Returns the file names."""
    out_dir.mkdir(parents=True, exist_ok=False)
    (out_dir / "photos").mkdir()
    files = {"report": "object.json"}
    fused, rgb = report["measured"], report.get("colour", {}).get("rgb", [180, 180, 180])
    if fused["shape"] == "box":
        mesh = box_mesh(fused["length_m"], fused["width_m"], fused["height_m"])
    elif fused["shape"] == "cylinder":
        mesh = cylinder_mesh(fused["diameter_m"], fused["height_m"])
    else:
        mesh = prism_mesh(fused["footprint_m"], fused["height_m"])
    write_glb(out_dir / "object.glb", mesh, rgb, report["name"])
    files["glb"] = "object.glb"
    try:
        write_glb(out_dir / "object_footprint.glb", prism_mesh(fused["footprint_m"], fused["height_m"]), rgb,
                  report["name"] + " footprint")
        files["glb_footprint_experimental"] = "object_footprint.glb"
    except ValueError:
        pass
    if report.get("_mesh_parts"):
        write_mesh_glb(out_dir / "object_scan_mesh.glb", report["_mesh_parts"], report["name"] + " scan")
        files["glb_scan_mesh"] = "object_scan_mesh.glb"
    if report.get("detector_hsv"):
        (out_dir / "detector_hsv.json").write_text(json.dumps({report["name"]: report["detector_hsv"]}, indent=1))
        files["detector_hsv"] = "detector_hsv.json"
    names = []
    for name, img in photos:
        cv2.imwrite(str(out_dir / "photos" / name), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        names.append("photos/" + name)
    files["photos"] = names
    report = {k: v for k, v in dict(report, files=files).items() if not k.startswith("_")}
    (out_dir / "object.json").write_text(json.dumps(report, indent=1))
    return files

"""The twin's own look for Cerebra's replay viewer.

One GLB per body, made from the MuJoCo model's visual geoms: white and dark PLA, the logo, the OAK-D Lite
and the display with pib's eyes. The layout is the one of Cerebra's robot-model bundle (model.json with
`links: [{name, mesh}]` plus meshes/<body>.glb), so the viewer reads either. Vertices, normals, texture
coordinates and geom poses come from the compiled model, so they are exactly what MuJoCo draws.

Built once per model file into <data_dir>/viewer-model/<hash>/ (a new folder for a new model; nothing is
overwritten) and served by the API under /twin-model/.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import struct
import threading
from pathlib import Path

import numpy as np

from .config import settings

FORMAT = 1                      # bump when the files change shape
_lock = threading.Lock()


def _srgb_to_linear(c: np.ndarray) -> np.ndarray:
    c = np.clip(np.asarray(c, dtype=np.float64), 0.0, 1.0)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def _key(model_xml: Path) -> str:
    from . import twin_assets
    h = hashlib.sha256(model_xml.read_bytes())
    h.update(f"format {FORMAT}".encode())
    h.update(twin_assets.display_key().encode())      # new display meshes (pib's robot model) -> new folder
    return h.hexdigest()[:12]


def _compile(xml: Path):
    """The model with its display meshes; geoms whose display mesh is missing are left out."""
    import mujoco
    from . import twin_assets
    missing = {Path(f).name[:-4] for f in twin_assets.missing_display(xml.parent)}
    if not missing:
        return mujoco.MjModel.from_xml_path(str(xml))
    names = {f"vis_{m}" for m in missing}
    keep = [line for line in xml.read_text().splitlines(keepends=True)
            if not any(f'name="{n}"' in line or f'mesh="{n}"' in line for n in names)]
    tmp = xml.with_name(f".viewer-{os.getpid()}.xml")
    tmp.write_text("".join(keep))
    try:
        return mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink(missing_ok=True)


def target_dir() -> Path:
    s = settings()
    return s.data_dir / s.get("viewer_model.dir", "viewer-model") / _key(s.model_dir / "pib.xml")


def _textures(model_xml: Path) -> dict[str, Path]:
    """texture name -> image file, from the XML (the compiled model keeps pixels, not file names)."""
    text = model_xml.read_text()
    base = model_xml.parent
    m = re.search(r'texturedir="([^"]*)"', text)
    texdir = base / (m.group(1) if m else "")
    out = {}
    for name, file in re.findall(r'<texture\s+name="([^"]+)"[^>]*\sfile="([^"]+)"', text):
        out[name] = texdir / file
    return out


class _Glb:
    """A minimal glTF 2.0 binary writer: float positions/normals/uvs, uint16/32 indices, PBR materials."""

    def __init__(self) -> None:
        self.bin = bytearray()
        self.json: dict = {"asset": {"version": "2.0", "generator": "pib skill-lab twin_model"},
                           "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [], "materials": [],
                           "accessors": [], "bufferViews": [], "buffers": []}
        self._materials: dict = {}
        self._images: dict = {}

    def _view(self, data: bytes, target: int | None = None) -> int:
        while len(self.bin) % 4:
            self.bin.append(0)
        view = {"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data)}
        if target:
            view["target"] = target
        self.bin.extend(data)
        self.json["bufferViews"].append(view)
        return len(self.json["bufferViews"]) - 1

    def _accessor(self, arr: np.ndarray, ctype: int, kind: str, target: int, minmax: bool = False) -> int:
        acc = {"bufferView": self._view(arr.tobytes(), target), "componentType": ctype,
               "count": int(arr.shape[0]) if kind != "SCALAR" else int(arr.size), "type": kind}
        if minmax:
            acc["min"] = arr.min(axis=0).astype(float).tolist()
            acc["max"] = arr.max(axis=0).astype(float).tolist()
        self.json["accessors"].append(acc)
        return len(self.json["accessors"]) - 1

    def image(self, path: Path) -> int:
        if path not in self._images:
            data = path.read_bytes()
            mime = "image/png" if path.suffix.lower() == ".png" else "image/jpeg"
            self.json.setdefault("images", []).append({"bufferView": self._view(data), "mimeType": mime})
            self.json.setdefault("samplers", [{"magFilter": 9729, "minFilter": 9987,
                                               "wrapS": 33071, "wrapT": 33071}])
            self.json.setdefault("textures", []).append({"source": len(self.json["images"]) - 1, "sampler": 0})
            self._images[path] = len(self.json["textures"]) - 1
        return self._images[path]

    def material(self, key, spec: dict) -> int:
        if key not in self._materials:
            self.json["materials"].append(spec)
            self._materials[key] = len(self.json["materials"]) - 1
        return self._materials[key]

    def mesh_node(self, name: str, pos, quat_wxyz, verts, normals, uvs, faces, material: int) -> None:
        attrs = {"POSITION": self._accessor(verts.astype(np.float32), 5126, "VEC3", 34962, minmax=True),
                 "NORMAL": self._accessor(normals.astype(np.float32), 5126, "VEC3", 34962)}
        if uvs is not None:
            attrs["TEXCOORD_0"] = self._accessor(uvs.astype(np.float32), 5126, "VEC2", 34962)
        idx = faces.astype(np.uint16 if verts.shape[0] < 65536 else np.uint32).reshape(-1)
        attrs_prim = {"attributes": attrs, "material": material, "mode": 4,
                      "indices": self._accessor(idx, 5123 if idx.dtype == np.uint16 else 5125, "SCALAR", 34963)}
        self.json["meshes"].append({"name": name, "primitives": [attrs_prim]})
        w, x, y, z = (float(v) for v in quat_wxyz)
        node = {"name": name, "mesh": len(self.json["meshes"]) - 1,
                "translation": [float(v) for v in pos], "rotation": [x, y, z, w]}
        self.json["nodes"].append(node)
        self.json["scenes"][0]["nodes"].append(len(self.json["nodes"]) - 1)

    def write(self, path: Path) -> None:
        while len(self.bin) % 4:
            self.bin.append(0)
        self.json["buffers"] = [{"byteLength": len(self.bin)}]
        js = json.dumps(self.json, separators=(",", ":")).encode()
        js += b" " * ((4 - len(js) % 4) % 4)
        total = 12 + 8 + len(js) + 8 + len(self.bin)
        with open(path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
            f.write(struct.pack("<II", len(self.bin), 0x004E4942) + bytes(self.bin))


def _material_spec(m, matid: int, textures: dict[str, Path], glb: _Glb, cfg: dict) -> tuple:
    import mujoco
    if matid < 0:
        return ("default",), {"pbrMetallicRoughness": {"baseColorFactor": [0.8, 0.8, 0.8, 1.0],
                                                      "metallicFactor": 0.0, "roughnessFactor": 0.6}}
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MATERIAL, matid) or f"mat{matid}"
    rgba = m.mat_rgba[matid]
    lin = _srgb_to_linear(rgba[:3]).tolist()
    shin = float(m.mat_shininess[matid])
    rough = float(np.clip(1.0 - cfg.get("shininess_to_gloss", 0.85) * shin, 0.08, 0.95))
    spec: dict = {"name": name, "pbrMetallicRoughness": {
        "baseColorFactor": lin + [float(rgba[3])], "metallicFactor": 0.0, "roughnessFactor": rough}}
    if rgba[3] < 1.0:
        spec["alphaMode"] = "BLEND"
    emission = float(m.mat_emission[matid])
    texid = int(m.mat_texid[matid].max()) if hasattr(m.mat_texid[matid], "max") else int(m.mat_texid[matid])
    tex_name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_TEXTURE, texid) if texid >= 0 else None
    if tex_name and textures.get(tex_name) and textures[tex_name].exists():
        t = glb.image(textures[tex_name])
        spec["pbrMetallicRoughness"]["baseColorTexture"] = {"index": t}
        if emission > 0:
            spec["emissiveTexture"] = {"index": t}
            spec["emissiveFactor"] = [min(1.0, emission)] * 3
    elif emission > 0:
        spec["emissiveFactor"] = (np.asarray(lin) * min(1.0, emission)).tolist()
    return (name,), spec


def build(out_dir: Path) -> Path:
    """Write model.json and meshes/<body>.glb for every body with visual geoms."""
    import mujoco
    s = settings()
    cfg = s.get("viewer_model", {}) or {}
    xml = s.model_dir / "pib.xml"
    m = _compile(xml)
    textures = _textures(xml)
    groups = set(cfg.get("geom_groups", [1, 2]))
    tmp = out_dir.with_name(out_dir.name + f".tmp-{os.getpid()}")
    (tmp / "meshes").mkdir(parents=True, exist_ok=True)
    per_body: dict[int, list[int]] = {}
    for g in range(m.ngeom):
        if m.geom_group[g] in groups and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_rgba[g][3] > 0:
            per_body.setdefault(int(m.geom_bodyid[g]), []).append(g)
    links, tris = [], 0
    for b, geoms in sorted(per_body.items()):
        bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
        glb = _Glb()
        for g in geoms:
            k = int(m.geom_dataid[g])
            va, vn = int(m.mesh_vertadr[k]), int(m.mesh_vertnum[k])
            fa, fn = int(m.mesh_faceadr[k]), int(m.mesh_facenum[k])
            na = int(m.mesh_normaladr[k])
            verts = m.mesh_vert[va:va + vn]
            faces = m.mesh_face[fa:fa + fn]
            fnorm = m.mesh_facenormal[fa:fa + fn]
            ta = int(m.mesh_texcoordadr[k])
            ftex = m.mesh_facetexcoord[fa:fa + fn] if ta >= 0 else None
            # one output vertex per distinct (vertex, normal[, uv]) corner
            corners = [faces.reshape(-1), fnorm.reshape(-1)] + ([ftex.reshape(-1)] if ftex is not None else [])
            keys = np.stack(corners, axis=1)
            uniq, inv = np.unique(keys, axis=0, return_inverse=True)
            out_v = verts[uniq[:, 0]]
            out_n = m.mesh_normal[na + uniq[:, 1]]
            out_uv = None
            if ftex is not None:
                uv = m.mesh_texcoord[ta + uniq[:, 2]].copy()
                uv[:, 1] = 1.0 - uv[:, 1]          # MuJoCo/OpenGL v up -> glTF v down
                out_uv = uv
            gname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"
            mkey, mspec = _material_spec(m, int(m.geom_matid[g]), textures, glb, cfg)
            if int(m.geom_matid[g]) < 0:
                rgba = m.geom_rgba[g]
                mkey = ("rgba",) + tuple(np.round(rgba, 4))
                mspec = {"pbrMetallicRoughness": {"baseColorFactor": _srgb_to_linear(rgba[:3]).tolist() + [float(rgba[3])],
                                                  "metallicFactor": 0.0, "roughnessFactor": 0.6}}
            glb.mesh_node(gname, m.geom_pos[g], m.geom_quat[g], out_v, out_n, out_uv,
                          inv.reshape(-1, 3), glb.material(mkey, mspec))
            tris += fn
        glb.write(tmp / "meshes" / f"{bname}.glb")
        links.append({"name": bname, "mesh": f"meshes/{bname}.glb"})
    (tmp / "model.json").write_text(json.dumps({
        "name": "pib twin", "source": str(xml.name), "format": FORMAT, "links": links,
        "stats": {"bodies": len(links), "triangles": tris}}, indent=1))
    if out_dir.exists():                    # another process won the race; keep its files
        return out_dir
    tmp.rename(out_dir)
    return out_dir


def ensure() -> Path:
    """The folder with the current model's viewer files, built on first use."""
    from . import twin_assets
    out = target_dir()
    if (out / "model.json").exists():
        return out
    with _lock:
        if twin_assets.status().get("source") == "shipped":
            info = twin_assets.ensure_display()      # display meshes from pib's robot model, if not made yet
            if info.get("display") == "waiting":
                raise RuntimeError(info.get("detail", "the twin's display meshes are not made yet"))
            out = target_dir()
        if not (out / "model.json").exists():
            out.parent.mkdir(parents=True, exist_ok=True)
            build(out)
    return out

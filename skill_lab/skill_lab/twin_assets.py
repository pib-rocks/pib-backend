"""The twin model and the networks of the built-in skills, set up with nothing to copy or download.

Two sources, both already on every pib:

- `skill_lab/assets` in this repository (in the image at /app/skill_lab/assets): the twin's physics
  (model/pib.xml, the 47 collision hulls, the cups, the modelled camera, display and buttons, the
  textures) and the networks of the built-in skills;
- pib's robot model from pib-rocks/pib-3d, which setup installs for the Movement tab and pib's API
  serves under /robot-model/: the CAD meshes the twin's display meshes are made from.

At start the service assembles both into paths.assets_dir (/data/skill-lab/assets), the layout the
Skill Lab data zip used to install, so everything else reads the same files as before. Nothing is
overwritten:

- an assets folder installed from a zip (no ASSETS_SOURCE.json) is left as it is;
- an assets folder from an older shipped set is moved aside with a timestamp before a new one is made;
- display meshes are added to an assembled folder once pib's robot model can be read (setup installs
  it after the containers start), and moved aside, not replaced, when pib's robot model changes.

The display meshes do not change the networks or the test results: every task scene drops them
(pibsim.scene.build_scene(visual=False)) and the simulated camera sees the collision shapes only. They
are what the replay viewer and rendered clips show.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import struct
import threading
import time
from pathlib import Path
from typing import Callable, Iterable

import numpy as np

from .config import settings

FORMAT = 1
MARKER = "ASSETS_SOURCE.json"
MANIFEST = "MANIFEST.json"
COLOUR_MAP = "display_from_pib3d.json"          # in model/
_lock = threading.RLock()
_last: dict = {}


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def _stamp() -> str:
    return time.strftime("%Y%m%d-%H%M%S")


def _read_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _write_json(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + f".tmp-{os.getpid()}")
    tmp.write_text(json.dumps(data, indent=1) + "\n")
    tmp.replace(path)


# ---- the shipped set ----------------------------------------------------------------------------

def shipped_dir() -> Path:
    custom = settings().get("assets.shipped_dir")
    return Path(custom) if custom else Path(__file__).resolve().parents[1] / "assets"


def manifest_of(folder: Path) -> dict:
    """Every file of a shipped set with its size and SHA-256 (MANIFEST.json itself excluded)."""
    files = {}
    for p in sorted(folder.rglob("*")):
        if p.is_file() and p.name != MANIFEST:
            files[p.relative_to(folder).as_posix()] = {"size": p.stat().st_size,
                                                       "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
    return {"format": FORMAT, "files": files}


def write_manifest(folder: Path) -> Path:
    path = folder / MANIFEST
    path.write_text(json.dumps(manifest_of(folder), indent=1, sort_keys=True) + "\n")
    return path


def shipped_version(folder: Path | None = None) -> str | None:
    path = (folder or shipped_dir()) / MANIFEST
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16] if path.is_file() else None


# ---- pib's robot model (pib-rocks/pib-3d) -------------------------------------------------------

class RobotModel:
    """pib's installed robot model, read from a folder (tests, development) or through pib's API."""

    def __init__(self, links: list[dict], key: str, read: Callable[[str], bytes], where: str):
        self.links, self.key, self.read, self.where = links, key, read, where


def _pib_api_base() -> str:
    s = settings()
    return (os.environ.get(s.get("robot.pib_api_env", "FLASK_API_BASE_URL")) or s.get("robot.pib_api_url")
            or "").rstrip("/")


def robot_model() -> RobotModel | None:
    """pib's robot model, or None while it is not installed or pib's API does not answer."""
    s = settings()
    folder = s.get("assets.robot_model_dir")
    if folder:
        root = Path(folder)
        model, version = _read_json(root / "model.json"), _read_json(root / "version.json") or {}
        if not model:
            return None
        key = f"{version.get('version', '?')}+{version.get('modelBuild', model.get('build', '?'))}"
        return RobotModel(model.get("links", []), key, lambda rel: (root / rel).read_bytes(), str(root))
    base = _pib_api_base()
    if not base:
        return None
    import httpx
    prefix = f"{base}{s.get('assets.robot_model_path', '/robot-model')}"
    timeout = float(s.get("assets.robot_model_timeout_s", 30))
    try:
        with httpx.Client(timeout=timeout) as c:
            r = c.get(f"{prefix}/manifest.json")
            if r.status_code != 200:
                return None
            manifest = r.json()
            r = c.get(f"{prefix}/model.json")
            if r.status_code != 200:
                return None
            model = r.json()
    except (httpx.HTTPError, ValueError):
        return None

    def read(rel: str) -> bytes:
        with httpx.Client(timeout=timeout) as c:
            r = c.get(f"{prefix}/{rel}")
            r.raise_for_status()
            return r.content

    key = f"{manifest.get('version', '?')}+{manifest.get('modelBuild', model.get('build', '?'))}"
    return RobotModel(model.get("links", []), key, read, prefix)


# ---- GLB in, OBJ out ----------------------------------------------------------------------------

_CT = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}
_NC = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def _node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.asarray(node["matrix"], float).reshape(4, 4).T          # glTF stores columns
    T = np.eye(4)
    x, y, z, w = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T[:3, :3] = R * np.asarray(node.get("scale", [1.0, 1.0, 1.0]), float)
    T[:3, 3] = node.get("translation", [0.0, 0.0, 0.0])
    return T


def glb_triangles(data: bytes) -> Iterable[tuple[np.ndarray, np.ndarray, str]]:
    """(vertices, faces, material name) of every triangle primitive, in the file's own frame."""
    magic, _, length = struct.unpack("<III", data[:12])
    if magic != 0x46546C67:
        raise ValueError("not a GLB file")
    off, doc, blob = 12, None, b""
    while off < length:
        clen, ctype = struct.unpack("<II", data[off:off + 8])
        chunk = data[off + 8:off + 8 + clen]
        if ctype == 0x4E4F534A:
            doc = json.loads(chunk)
        elif ctype == 0x004E4942:
            blob = chunk
        off += 8 + clen
    if doc is None:
        raise ValueError("GLB without a JSON chunk")

    def accessor(i: int) -> np.ndarray:
        a = doc["accessors"][i]
        view = doc["bufferViews"][a["bufferView"]]
        dt, nc = np.dtype(_CT[a["componentType"]]), _NC[a["type"]]
        start, stride = view.get("byteOffset", 0) + a.get("byteOffset", 0), view.get("byteStride")
        if stride and stride != dt.itemsize * nc:
            raw = np.frombuffer(blob, np.uint8, count=a["count"] * stride, offset=start).reshape(a["count"], stride)
            return raw[:, :dt.itemsize * nc].copy().view(dt).reshape(a["count"], nc)
        return np.frombuffer(blob, dt, count=a["count"] * nc, offset=start).reshape(a["count"], nc).copy()

    nodes = doc.get("nodes", [])
    scenes = doc.get("scenes") or [{"nodes": list(range(len(nodes)))}]
    roots = scenes[doc.get("scene", 0)].get("nodes", [])

    def walk(i: int, parent: np.ndarray):
        node = nodes[i]
        T = parent @ _node_matrix(node)
        if "mesh" in node:
            for prim in doc["meshes"][node["mesh"]]["primitives"]:
                if prim.get("mode", 4) != 4 or "POSITION" not in prim.get("attributes", {}):
                    continue
                V = accessor(prim["attributes"]["POSITION"]).astype(np.float64) @ T[:3, :3].T + T[:3, 3]
                F = (accessor(prim["indices"]).reshape(-1, 3) if "indices" in prim
                     else np.arange(len(V)).reshape(-1, 3)).astype(np.int64)
                if np.linalg.det(T[:3, :3]) < 0:
                    F = F[:, ::-1]
                name = doc["materials"][prim["material"]].get("name", "") if "material" in prim else ""
                yield V, F, name
        for child in node.get("children", []):
            yield from walk(child, T)

    for r in roots:
        yield from walk(r, np.eye(4))


def write_obj(path: Path, V: np.ndarray, F: np.ndarray, header: str, N: np.ndarray | None = None) -> int:
    """One OBJ: vertices, triangles and, when given, one normal per vertex (faces as 'f a//a b//b c//c')."""
    tmp = path.with_name(path.name + f".tmp-{os.getpid()}")
    with open(tmp, "w") as fh:
        fh.write("".join(f"# {line}\n" for line in header.splitlines()))
        np.savetxt(fh, V, fmt="v %.6f %.6f %.6f")
        if N is None:
            np.savetxt(fh, F + 1, fmt="f %d %d %d")
        else:
            np.savetxt(fh, N, fmt="vn %.4f %.4f %.4f")
            G = F + 1
            np.savetxt(fh, np.repeat(G, 2, axis=1), fmt="f %d//%d %d//%d %d//%d")
    tmp.replace(path)
    return len(F)


def smooth_normals(V: np.ndarray, F: np.ndarray, crease_deg: float = 40.0):
    """Normals like a CAD export's: smooth across curved panels, sharp where faces meet at more than
    crease_deg. Every corner averages (area-weighted) the faces around its vertex that are within the
    crease angle of its own face. Returns vertices split where corners differ, faces and one normal each."""
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    unit = fn / np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-30)
    cv, cf = F.reshape(-1), np.repeat(np.arange(len(F)), 3)
    order = np.argsort(cv, kind="stable")
    sv, sf = cv[order], cf[order]
    starts = np.r_[0, np.flatnonzero(np.diff(sv)) + 1]
    counts = np.diff(np.r_[starts, len(sv)])
    size = np.repeat(counts, counts)                         # faces around the vertex of each sorted corner
    first = np.repeat(starts, counts)
    corner = np.repeat(np.arange(len(sv)), size)
    offset = np.arange(len(corner)) - np.repeat(np.cumsum(size) - size, size)
    partner = sf[np.repeat(first, size) + offset]
    keep = np.einsum("ij,ij->i", unit[sf[corner]], unit[partner]) > np.cos(np.radians(crease_deg))
    acc = np.zeros((len(sv), 3))
    np.add.at(acc, corner[keep], fn[partner[keep]])
    normals = np.empty_like(acc)
    normals[order] = acc / np.maximum(np.linalg.norm(acc, axis=1, keepdims=True), 1e-30)
    keys = np.concatenate([cv.reshape(-1, 1).astype(float), np.round(normals, 4)], axis=1)
    uniq, inverse = np.unique(keys, axis=0, return_inverse=True)
    N = uniq[:, 1:] / np.maximum(np.linalg.norm(uniq[:, 1:], axis=1, keepdims=True), 1e-30)
    return V[uniq[:, 0].astype(np.int64)], inverse.reshape(-1, 3).astype(np.int64), N


def weld(V: np.ndarray, F: np.ndarray, decimals: int = 7) -> tuple[np.ndarray, np.ndarray]:
    """One vertex per position (the CAD export repeats them at every edge) and no zero-length edges."""
    unique, inverse = np.unique(np.round(V, decimals), axis=0, return_inverse=True)
    F = inverse.reshape(-1)[F]
    keep = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
    return unique, F[keep]


def simplify(V: np.ndarray, F: np.ndarray, target: int, opts: dict) -> tuple[np.ndarray, np.ndarray]:
    """Quadric-error simplification to `target` triangles (pyfqmr); unchanged when it is not installed."""
    V, F = weld(V, F, int(opts.get("weld_decimals", 7)))
    if target <= 0 or len(F) <= target:
        return V, F
    try:
        import pyfqmr
    except ImportError:
        return V, F
    s = pyfqmr.Simplify()
    s.setMesh(np.ascontiguousarray(V, np.float64), np.ascontiguousarray(F, np.int32))
    s.simplify_mesh(target_count=int(target), aggressiveness=float(opts.get("aggressiveness", 7)),
                    preserve_border=bool(opts.get("preserve_border", True)), verbose=False)
    v, f, _ = s.getMesh()
    return np.asarray(v, np.float64), np.asarray(f, np.int64)


def display_files(pib_xml: Path) -> list[str]:
    """The display meshes pib.xml draws (paths under meshes/, e.g. 'vis/root__white_pla.obj')."""
    return re.findall(r'<mesh name="vis_[^"]*" file="([^"]+)"', pib_xml.read_text())


def build_display(model_dir: Path, rm: RobotModel, out: Path, wanted: set[str]) -> dict:
    """Write the display meshes pib-3d's model can give into `out` (a folder standing for meshes/vis)."""
    cmap = json.loads((model_dir / COLOUR_MAP).read_text())
    per_link, default = cmap.get("colours", {}), cmap.get("default_by_colour", {})
    targets, opts = cmap.get("triangles", {}), cmap.get("simplify", {})
    keep = float(opts.get("keep_fraction_default", 1.0))
    out.mkdir(parents=True, exist_ok=True)
    written, triangles, unknown, boxes, counts = [], 0, set(), {}, {}
    for link in rm.links:
        name, mesh = link.get("name"), link.get("mesh")
        if name not in per_link or not mesh:
            continue                                  # a part the twin does not have
        groups: dict[str, list] = {}
        for V, F, colour in glb_triangles(rm.read(mesh)):
            material = per_link[name].get(colour) or default.get(colour)
            if material is None:
                unknown.add(f"{name}:{colour}")
                continue
            groups.setdefault(material, []).append((V, F))
        for material, parts in sorted(groups.items()):
            rel = f"vis/{name}__{material}.obj"
            if rel not in wanted:
                continue
            V = np.vstack([p[0] for p in parts])
            offsets = np.cumsum([0] + [len(p[0]) for p in parts[:-1]])
            F = np.vstack([p[1] + o for p, o in zip(parts, offsets)])
            target = int(targets.get(rel) or round(keep * len(F)))
            V, F = simplify(V, F, target, opts)
            V, F, N = smooth_normals(V, F, float(opts.get("crease_deg", 40.0)))
            header = (f"pib twin display mesh, made by skill_lab.twin_assets from pib's robot model {rm.key}\n"
                      f"link {name}, material {material}, {len(F)} triangles")
            n = write_obj(out / f"{name}__{material}.obj", V, F, header, N)
            triangles += n
            counts[rel] = n
            written.append(rel)
            boxes[rel] = (V.min(0), V.max(0))
    return {"files": sorted(written), "triangles": triangles, "unknown_colours": sorted(unknown), "boxes": boxes,
            "counts": counts}


def _obj_box(path: Path) -> tuple[np.ndarray, np.ndarray] | None:
    rows = [line.split()[1:4] for line in path.read_text().splitlines() if line.startswith("v ")]
    if not rows:
        return None
    V = np.asarray(rows, float)
    return V.min(0), V.max(0)


def _link(rel: str) -> str:
    return Path(rel).name.split("__")[0]


def misaligned(meshes: Path, boxes: dict, made: list[str], max_mm: float) -> list[str]:
    """Parts whose new display meshes do not line up with the twin's collision shape of the same part.

    A part with all its display meshes: their joint bounding box must match the collision shape's within
    max_mm (pib-3d v0.11.6: every part within 0.92 mm). A part with some missing: each mesh there must lie
    inside the collision shape's box grown by max_mm. A larger offset means pib's robot model moved or
    reshaped a part that the twin's physics still has the old way."""
    by_link: dict[str, list[str]] = {}
    for rel in made:
        by_link.setdefault(_link(rel), []).append(rel)
    tol, out = max_mm / 1000.0, []
    for link, files in sorted(by_link.items()):
        have = [f for f in files if f in boxes]
        hull = meshes / f"{link}_hull.obj"
        box = _obj_box(hull) if have and hull.exists() else None
        if box is None:
            continue
        if len(have) == len(files):
            lo = np.min([boxes[f][0] for f in have], axis=0)
            hi = np.max([boxes[f][1] for f in have], axis=0)
            dev = float(np.abs(np.r_[lo - box[0], hi - box[1]]).max())
        else:
            dev = max(float(max((box[0] - boxes[f][0]).max(), (boxes[f][1] - box[1]).max(), 0.0)) + tol
                      if ((boxes[f][0] < box[0] - tol).any() or (boxes[f][1] > box[1] + tol).any()) else 0.0
                      for f in have)
        if dev > tol:
            out.append(f"{link} is {dev * 1000.0:.1f} mm off its collision shape")
    return out


# ---- assembling the assets folder ---------------------------------------------------------------

def _set(**info) -> dict:
    _last.clear()
    _last.update(info, checked=_now())
    return dict(_last)


def status() -> dict:
    """What the status endpoint shows about the twin's files."""
    s = settings()
    marker = _read_json(s.assets_dir / MARKER)
    out = {"source": "shipped" if marker else ("installed" if (s.model_dir / "pib.xml").exists() else "none")}
    if marker:
        done = marker.get("display") or {}
        out["display"] = done.get("state", "ready") if done else "waiting for pib's robot model"
        for key in ("robot_model", "problems", "refused", "refused_because"):
            if done.get(key):
                out[key] = done[key]
    if _last.get("detail"):
        out["detail"] = _last["detail"]
    return out


def ensure_shipped() -> dict:
    """paths.assets_dir holds the shipped set (or a zip installation, left alone)."""
    with _lock:
        s = settings()
        src, dest = shipped_dir(), s.assets_dir
        version = shipped_version(src)
        if version is None:
            return _set(source="none", detail=f"no shipped twin files in {src}")
        if dest.resolve() == src.resolve():
            return _set(source="shipped", detail="the service reads the shipped files in place")
        marker = _read_json(dest / MARKER)
        if marker is None and (dest / "model" / "pib.xml").exists():
            return _set(source="installed", detail="installed from the Skill Lab data zip; left as it is")
        if marker is not None and marker.get("shipped") == version:
            return _set(source="shipped", detail=f"shipped set {version}")
        dest.parent.mkdir(parents=True, exist_ok=True)
        if dest.exists() and any(dest.iterdir()):
            aside = dest.with_name(f"{dest.name}.{_stamp()}")
            dest.rename(aside)                        # never overwrite: the old folder stays beside
        tmp = dest.with_name(f".{dest.name}.new-{os.getpid()}")
        if tmp.exists():
            shutil.rmtree(tmp)                        # our own leftover from an interrupted start
        shutil.copytree(src, tmp)
        _write_json(tmp / MARKER, {"format": FORMAT, "shipped": version, "assembled": _now(), "display": None})
        if dest.exists():
            dest.rmdir()
        tmp.rename(dest)
        return _set(source="shipped", detail=f"shipped set {version} copied to {dest}")


def _shipped_files(dest: Path) -> set[str]:
    manifest = _read_json(dest / MANIFEST) or {}
    prefix = "model/meshes/"
    return {k[len(prefix):] for k in manifest.get("files", {}) if k.startswith(prefix)}


def ensure_display() -> dict:
    """The display meshes in an assembled assets folder, made from pib's robot model when it is there.

    A newly made set replaces the one made before (which is moved aside) only when it is complete and every
    part lines up with the twin's collision shape of that part; otherwise the earlier set stays and the
    status says why. On a first build with no earlier set, the parts that fit are used and the replay
    viewer leaves the others out (state "partial")."""
    with _lock:
        s = settings()
        dest = s.assets_dir
        marker = _read_json(dest / MARKER)
        if marker is None:
            return _set(display="not managed", detail="the assets come from a zip installation")
        model = dest / "model"
        meshes = model / "meshes"
        wanted = display_files(model / "pib.xml")
        made = [f for f in wanted if f not in _shipped_files(dest)]
        done = marker.get("display") or {}
        state = done.get("state", "ready") if done else None
        have_all = all((meshes / f).exists() for f in done.get("files", [])) if done else False
        rm = robot_model()
        if rm is None:
            if done and have_all:
                return _set(display=state, detail=f"made from pib's robot model {done.get('robot_model')}")
            return _set(display="waiting", detail="pib's robot model is not installed yet or pib's API does not answer")
        if done and have_all and rm.key == done.get("robot_model"):
            return _set(display=state, detail=f"made from pib's robot model {rm.key}"
                        + (f"; left out: {'; '.join(done.get('problems', [])[:3])}" if state == "partial" else ""))
        if done and have_all and rm.key == done.get("refused"):
            return _set(display="kept", detail=f"kept the display made from {done.get('robot_model')}: pib's robot "
                        f"model {rm.key} does not fit the twin ({'; '.join(done.get('refused_because', [])[:3])})")
        work = meshes / f".vis-new-{os.getpid()}"
        if work.exists():
            shutil.rmtree(work)                       # our own leftover from an interrupted build
        t0 = time.time()
        try:
            built = build_display(model, rm, work, set(made))
        except Exception as exc:                      # an unreadable robot model: say so, keep what is there
            shutil.rmtree(work, ignore_errors=True)
            return _set(display="error", detail=f"could not make the display from pib's robot model {rm.key}: "
                        f"{type(exc).__name__}: {exc}")
        off = misaligned(meshes, built["boxes"], made, float(s.get("assets.display_max_offset_mm", 5.0)))
        bad_links = {p.split(" ")[0] for p in off}
        problems = off + [f"no {f} in pib's robot model" for f in made if f not in built["files"]]
        if problems and done and have_all and state == "ready":
            shutil.rmtree(work, ignore_errors=True)
            done.update(refused=rm.key, refused_because=problems)
            marker["display"] = done
            _write_json(dest / MARKER, marker)
            return _set(display="kept", detail=f"kept the display made from {done.get('robot_model')}: pib's robot "
                        f"model {rm.key} does not fit the twin ({'; '.join(problems[:3])})")
        use = [f for f in built["files"] if _link(f) not in bad_links]
        if done:                                      # the set made before stays beside the new one
            old = meshes / f"vis.{_stamp()}"
            old.mkdir()
            for rel in done.get("files", []):
                f = meshes / rel
                if f.exists():
                    f.rename(old / f.name)
        for rel in use:
            target = meshes / rel
            if not target.exists():
                (work / Path(rel).name).rename(target)
        shutil.rmtree(work, ignore_errors=True)
        state = "partial" if problems else "ready"
        marker["display"] = {"state": state, "robot_model": rm.key, "from": rm.where, "files": use,
                             "triangles": int(sum(built["counts"].get(f, 0) for f in use)),
                             "unknown_colours": built["unknown_colours"], "problems": problems,
                             "seconds": round(time.time() - t0, 1), "built": _now()}
        _write_json(dest / MARKER, marker)
        return _set(display=state, detail=f"made from pib's robot model {rm.key} in {marker['display']['seconds']} s"
                    + (f"; left out: {'; '.join(problems[:3])}" if problems else ""))


def display_key() -> str:
    """Changes when the display meshes change (the viewer's GLBs are cached per model and per this)."""
    marker = _read_json(settings().assets_dir / MARKER) or {}
    done = marker.get("display") or {}
    return f"{done.get('robot_model', '')}|{len(done.get('files', []))}" if done else ""


def missing_display(model_dir: Path) -> list[str]:
    """Display meshes pib.xml names that are not there (the viewer leaves their geoms out)."""
    return [f for f in display_files(model_dir / "pib.xml") if not (model_dir / "meshes" / f).exists()]


def wait_for_display(interval_s: float | None = None, give_up_s: float | None = None) -> dict:
    """Retry ensure_display until it is ready (setup installs pib's robot model after the containers start)."""
    s = settings()
    interval = float(interval_s if interval_s is not None else s.get("assets.display_retry_s", 60))
    give_up = float(give_up_s if give_up_s is not None else s.get("assets.display_give_up_s", 7200))
    t_end = time.time() + give_up
    while True:
        info = ensure_display()
        if info.get("display") != "waiting" or time.time() >= t_end:
            return info
        time.sleep(interval)


if __name__ == "__main__":                          # python -m skill_lab.twin_assets manifest [folder]
    import sys
    if len(sys.argv) >= 2 and sys.argv[1] == "manifest":
        folder = Path(sys.argv[2]) if len(sys.argv) > 2 else shipped_dir()
        print(write_manifest(folder), shipped_version(folder))
    else:
        print("usage: python -m skill_lab.twin_assets manifest [folder]")

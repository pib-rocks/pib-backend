"""Objects for the Studio: the saved object scans, and one guided scan at a time run inside this service.

The scan itself is the object_scan package (ros_packages/object_scan): the same guide the ROS node and the laptop
script use. Here its frames come from pib's camera node over rosbridge (the services get_camera_image,
get_depth_frame and get_scene; the OAK keeps one owner), or from a rendered table and cube (object_scan.source:
synthetic) for demos and machines without a camera. Scans are written to <data>/objects/<name>-<date>/, the same
folder the ROS node writes to.
"""

from __future__ import annotations

import base64
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np

from .config import settings
from .store import read_json


def _pkg():
    """Import the object_scan package: installed in the image, else from the repository next to skill_lab."""
    try:
        import object_scan  # noqa: F401
    except ImportError:
        repo = Path(__file__).resolve().parents[2] / "ros_packages" / "object_scan"
        if repo.exists():
            sys.path.insert(0, str(repo))
    from object_scan import config as oc
    from object_scan import guide as og
    from object_scan import sources as osrc
    return oc, og, osrc


def objects_dir() -> Path:
    s = settings()
    return s.data_dir / s.get("object_scan.dir", "objects")


# ---- saved scans -----------------------------------------------------------------------------------------
def summary_text(rep: dict) -> str:
    m = rep.get("measured") or {}
    mm = lambda k: f"{m[k] * 1000:.1f}"
    if m.get("shape") == "box":
        size = f"box {mm('length_m')} x {mm('width_m')} x {mm('height_m')} mm (length x width x height)"
    elif m.get("shape") == "cylinder":
        size = f"cylinder, diameter {mm('diameter_m')} mm, height {mm('height_m')} mm"
    elif m.get("shape") in ("sphere", "cup"):
        from .object_meshes import size_text
        size = size_text(m)
    else:
        size = f"irregular footprint, height {mm('height_m')} mm" if "height_m" in m else "size unknown"
    rgb = (rep.get("colour") or {}).get("rgb")
    col = f", colour about RGB {rgb[0]}, {rgb[1]}, {rgb[2]}" if rgb else ""
    src = rep.get("source") or {}
    if src.get("source") == "mesh upload":
        return f"{size}{col}, from a 3D model file ({str(src.get('format', '')).upper()}, read in {src.get('units')})"
    noise = ((rep.get("noise") or {}).get("summary") or {}).get("camera_xyz_std_mm")
    nz = f"; the camera's numbers scatter by {max(noise):.1f} mm while it stands still" if noise else ""
    return f"{size}{col}, from {m.get('views', 0)} views{nz}"


def scan_summary(folder: Path) -> dict | None:
    rep = read_json(folder / "object.json")
    if not rep:
        return None
    files = rep.get("files") or {}
    photos = [p for p in files.get("photos", []) if not p.endswith("_mask.jpg")]
    return {"id": folder.name, "name": rep.get("name", folder.name), "created_at": rep.get("created_at"),
            "shape": (rep.get("measured") or {}).get("shape"), "summary": summary_text(rep),
            "size_mm": {k[:-2]: round(v * 1000, 1) for k, v in (rep.get("measured") or {}).items()
                        if k.endswith("_m") and isinstance(v, (int, float)) and not k.endswith("spread_m")},
            "colour_rgb": (rep.get("colour") or {}).get("rgb"), "photos": photos, "glb": files.get("glb"),
            "source": (rep.get("source") or {}).get("source"), "twin": rep.get("twin"), "kind": "scan",
            "picture": files.get("picture") or (photos[0] if photos else None)}


def list_scans() -> list[dict]:
    root = objects_dir()
    if not root.exists():
        return []
    out = [scan_summary(d) for d in root.iterdir() if d.is_dir() and not d.name.startswith(".")]
    return sorted([o for o in out if o], key=lambda o: o.get("created_at") or "", reverse=True)


# ---- pib's own objects and the Studio's list --------------------------------------------------------------
SIZE_KEYS = {"box": ("length", "width", "height"), "cylinder": ("diameter", "height"), "cup": ("diameter", "height"),
             "bowl": ("diameter", "height"), "sphere": ("diameter",)}


def defaults() -> list[dict]:
    """pib's own objects (config objects.yaml: the ones Skill Lab networks were trained with), shaped like scans."""
    out = []
    for d in (settings().objects or {}).get("defaults") or []:
        out.append({"id": "pib:" + str(d["id"]), "kind": "pib", "name": d["name"], "shape": d["shape"],
                    "summary": " ".join(str(d.get("summary") or "").split()),
                    "size_mm": {k: float(v) for k, v in (d.get("size_mm") or {}).items()},
                    "colour_rgb": d.get("colour_rgb"), "photos": [], "glb": None, "source": "pib", "twin": None,
                    "created_at": None, "trained": d.get("trained"), "ships_with_pib": bool(d.get("ships_with_pib")),
                    "mass_g": d.get("mass_g"),
                    "picture": "picture.png" if _default_picture(str(d["id"])).is_file() else None})
    return out


def _default_picture(object_id: str) -> Path:
    """pib's own object's picture (config/object_pictures/<id>.png, made by object_pictures.make_defaults)."""
    return settings().config_dir / "object_pictures" / f"{object_id}.png"


def default_object(object_id: str) -> dict | None:
    return next((d for d in defaults() if d["id"] == object_id), None)


def _same_object(a: dict, b: dict, tol_mm: float) -> bool:
    """The same shape with every size within tol_mm (box sides compared sorted: a turned box is the same box)."""
    if a.get("shape") != b.get("shape") or a.get("shape") not in SIZE_KEYS:
        return False
    keys = SIZE_KEYS[a["shape"]]
    sa, sb = a.get("size_mm") or {}, b.get("size_mm") or {}
    if not all(k in sa and k in sb for k in keys):
        return False
    va, vb = [float(sa[k]) for k in keys], [float(sb[k]) for k in keys]
    if a["shape"] == "box":
        va, vb = sorted(va), sorted(vb)
    return all(abs(x - y) <= tol_mm for x, y in zip(va, vb))


def studio_list() -> list[dict]:
    """What the Studio's object list offers: pib's own objects first, then scans and uploaded models, newest
    first. One that matches pib's own object or a newer one (same shape, sizes within objects.yaml dedupe_mm)
    names it in duplicate_of, and the list shows it once (Mazen, 22 Nov: the 4.5 cm cube twice)."""
    tol = float((settings().objects or {}).get("dedupe_mm", 4))
    shown = defaults()
    out = list(shown)
    for s in list_scans():
        s = {**s, "duplicate_of": next((o["id"] for o in shown if _same_object(s, o, tol)), None)}
        if s["duplicate_of"] is None:
            shown.append(s)
        out.append(s)
    return out


def object_summary(object_id: str) -> dict | None:
    """A Studio object by id: pib's own (pib:...) or a saved scan or model."""
    if object_id.startswith("pib:"):
        return default_object(object_id)
    return scan_summary(objects_dir() / object_id)


def save_mesh(name: str, filename: str, data: bytes, units: str = "auto", up: str = "auto") -> dict:
    """A 3D model file as a new object (object_meshes); returns its summary as the list shows it."""
    from . import object_meshes
    root = objects_dir()
    root.mkdir(parents=True, exist_ok=True)
    out = object_meshes.save(root, name, filename, data, units, up,
                             int(settings().get("object_scan.mesh_max_bytes", 50_000_000)))
    return scan_summary(out)


def scan_file(scan_id: str, rel: str) -> Path | None:
    if scan_id.startswith("pib:"):                  # pib's own objects: their picture only
        f = _default_picture(scan_id[4:])
        return f if rel == "picture.png" and default_object(scan_id) and f.is_file() else None
    root = objects_dir().resolve()
    f = (root / scan_id / rel).resolve()
    return f if root in f.parents and f.is_file() else None


def photos_for_claude(scan_id: str, limit: int) -> list[tuple[str, str]]:
    s = scan_summary(objects_dir() / scan_id) if scan_id else None
    out = []
    for p in (s or {}).get("photos", [])[:limit]:
        f = scan_file(scan_id, p)
        if f:
            out.append(("image/jpeg", base64.b64encode(f.read_bytes()).decode()))
    return out


# ---- pib's camera over rosbridge -------------------------------------------------------------------------
class RosbridgeCameraSource:
    def __init__(self, url: str, cfg: dict):
        self.url, self.cfg = url, cfg
        self.ros = None
        self.K = None
        self.warnings: list[str] = []

    def start(self) -> dict:
        import roslibpy
        from urllib.parse import urlparse
        u = urlparse(self.url)
        self.ros = roslibpy.Ros(host=u.hostname, port=u.port or 9090)
        self.ros.run(timeout=float(self.cfg.get("timeout_s", 3)))
        names = self.cfg.get("services", {})
        self.s_image = roslibpy.Service(self.ros, "/" + names.get("image", "get_camera_image").lstrip("/"),
                                        "datatypes/srv/GetCameraImage")
        self.s_depth = roslibpy.Service(self.ros, "/" + names.get("depth", "get_depth_frame").lstrip("/"),
                                        "datatypes/srv/GetDepthFrame")
        self.s_scene = roslibpy.Service(self.ros, "/" + names.get("scene", "get_scene").lstrip("/"),
                                        "std_srvs/srv/Trigger")
        return {"source": "pib camera (rosbridge)", "url": self.url}

    def _call(self, svc) -> dict | None:
        import roslibpy
        try:
            return svc.call(roslibpy.ServiceRequest({}), timeout=float(self.cfg.get("timeout_s", 3)))
        except Exception as exc:
            if not self.warnings or self.warnings[-1] != str(exc):
                self.warnings.append(f"camera node: {exc}")
            return None

    def read(self):
        import cv2
        _, _, osrc = _pkg()
        img, dep = self._call(self.s_image), self._call(self.s_depth)
        if not img or not dep or not img.get("image_base64") or not dep.get("depth_base64"):
            return None
        bgr = cv2.imdecode(np.frombuffer(base64.b64decode(img["image_base64"]), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return None
        depth = np.frombuffer(base64.b64decode(dep["depth_base64"]), np.uint16).reshape(dep["height"], dep["width"])
        if depth.shape != bgr.shape[:2]:
            depth = cv2.resize(depth, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        h, w = bgr.shape[:2]
        if self.K is None or (self.K.width, self.K.height) != (w, h):
            scene = self._call(self.s_scene) or {}
            intr = None
            try:
                intr = json.loads(scene.get("message") or "{}").get("intrinsics")
            except ValueError:
                pass
            from object_scan.geometry import Intrinsics
            self.K = Intrinsics(float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]), w, h) \
                if intr else osrc.intrinsics_from_hfov(w, h, float(self.cfg.get("fallback_hfov_deg", 69.0)))
        return osrc.Frame(bgr, depth, self.K, time.time())

    def stop(self) -> None:
        try:
            if self.ros:
                self.ros.close()
        except Exception:
            pass


# ---- one live scan ---------------------------------------------------------------------------------------
class ScanSession:
    def __init__(self, name: str, source: str | None = None):
        oc, og, osrc = _pkg()
        s = settings()
        cfg_file = s.get("object_scan.config") or None
        self.cfg = oc.load(cfg_file, s.get("object_scan.overrides") or {})
        self.kind = source or s.get("object_scan.source", "rosbridge")
        self.clock = None
        if self.kind == "synthetic":
            from object_scan.laptop import synthetic_script
            views = int(self.cfg["scan"]["views"])
            # scene and guide on one frame clock: a slow machine plays the same scan, only slower
            self.clock = osrc.FrameClock(1.0 / float(self.cfg.get("camera", {}).get("fps", 8)))
            self.source = osrc.SyntheticSource(script=synthetic_script(views), clock=self.clock)
        else:
            self.source = RosbridgeCameraSource(s.get("runner.rosbridge_url"), self.cfg.get("camera", {}))
        self.error = None
        self.started_at = time.time()
        info = self.source.start()
        self.guide = og.ScanGuide(self.cfg, objects_dir(), source_info=info,
                                  **({"clock": self.clock} if self.clock is not None else {}))
        self.guide.action("name", name or self.cfg["output"]["default_name"])
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        period = 1.0 / float(self.cfg.get("camera", {}).get("fps", 8))
        limit_s = 60.0 * float(settings().get("object_scan.max_minutes", 15))
        misses = 0
        try:
            while not self._stop.is_set():
                t = time.monotonic()
                if time.time() - self.started_at > limit_s:      # never keep the camera and a CPU busy for hours
                    self.error = str(settings().get("object_scan.too_long_text", "")).format(
                        minutes=f"{limit_s / 60:.0f}")
                    break
                if self.clock is not None:
                    self.clock.tick()
                frame = self.source.read()
                if frame is None:
                    misses += 1
                    if misses == int(settings().get("object_scan.max_missed_frames", 40)):
                        self.error = "No pictures from pib's camera: is the camera node running?"
                else:
                    misses = 0
                    self.error = None
                    self.guide.update(frame)
                if self.guide.step == "done":
                    break
                self._stop.wait(max(0.0, period - (time.monotonic() - t)))
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            self.source.stop()

    @property
    def running(self) -> bool:
        return self.thread.is_alive()

    def state(self) -> dict:
        st = self.guide.state()
        st.update(source=self.kind, running=self.running, error=self.error,
                  scan_id=Path(st["out_dir"]).name if st.get("out_dir") else None,
                  warnings=list(getattr(self.source, "warnings", []))[-3:])
        return st

    def stop(self) -> None:
        self._stop.set()


_lock = threading.Lock()
_session: ScanSession | None = None


def start(name: str, source: str | None = None) -> dict:
    global _session
    with _lock:
        if _session is not None and _session.running:
            raise RuntimeError("a scan is running already")
        _session = ScanSession(name, source)
        return _session.state()


def current() -> ScanSession | None:
    return _session


def stop() -> None:
    global _session
    with _lock:
        if _session is not None:
            _session.stop()
            _session = None

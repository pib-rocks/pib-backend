"""The guided scan: tells the person what to do next and captures by itself when the scene is ready.

  table   clear table -> the table plane (camera height and tilt above it)
  place   the object in the middle -> first view once it stands still
  turn    turn it about 45 deg, let go -> a view each time it was moved and stands still again (N views)
  noise   move it to 3 spots -> how much the camera's numbers scatter while nothing moves (for training)
  save    object.json, object.glb, detector thresholds, photos -> a new folder

Every number and text comes from the config (object_scan.yaml). update(frame) is called for each camera frame;
action(name) for the buttons; state() for the page.
"""

from __future__ import annotations

import copy
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from . import export, geometry as G

STEPS = ["table", "place", "turn", "noise", "save", "done"]


def roi_median_xyz(depth_mm: np.ndarray, box, K: G.Intrinsics, scale: float = 0.5) -> np.ndarray | None:
    """What DepthAI's SpatialLocationCalculator (and the twin's camera model) reports for a box: the median depth
    of the box scaled by 0.5 about its centre, back-projected at the ROI centre. Metres, camera frame."""
    x0, y0, x1, y1 = box
    cx, cy, hw, hh = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2 * scale, (y1 - y0) / 2 * scale
    roi = depth_mm[int(max(cy - hh, 0)):int(cy + hh) + 1, int(max(cx - hw, 0)):int(cx + hw) + 1].astype(float)
    ok = roi[(roi > 100) & (roi < 5000)]
    if len(ok) < 3:
        return None
    z = float(np.median(ok)) / 1000.0
    return np.array([(cx - K.cx) * z / K.fx, (cy - K.cy) * z / K.fy, z])


class ScanGuide:
    def __init__(self, cfg: dict, out_root: Path, source_info: dict | None = None, clock=time.monotonic):
        self.cfg, self.out_root, self.clock = cfg, Path(out_root), clock
        self.source_info = source_info or {}
        self.lock = threading.Lock()
        self.name = cfg.get("output", {}).get("default_name", "object")
        self.reset()

    # ---- state ------------------------------------------------------------------------------------------
    def reset(self) -> None:
        sc = self.cfg.get("scan", {})
        self.step = "table"
        self.plane = None
        self.plane_hist: deque = deque(maxlen=int(sc.get("stable_frames", 5)))
        self.views: list[dict] = []
        self.ref = None                 # latest steady measurement: is it standing still?
        self.anchor = None              # the measurement at the last capture: has it been moved since?
        self.still_since = None
        self.moved = False
        self.noise_spot = 0
        self.noise_samples: list[dict] = []
        self.noise_frames_seen = 0
        self.noise_results: list[dict] = []
        self.live = None
        self.result = None
        self.out_dir = None
        self.message = self._text("table")
        self.warning = ""
        self.overlay_jpg = None
        self.frames = 0
        self.K = None

    def _text(self, key: str, **kw) -> str:
        t = self.cfg.get("texts", {}).get(key, key)
        try:
            return t.format(**kw)
        except (KeyError, IndexError):
            return t

    def state(self) -> dict:
        with self.lock:
            sc = self.cfg.get("scan", {})
            return {"step": self.step, "steps": STEPS[:-1], "message": self.message, "warning": self.warning,
                    "name": self.name, "views": len(self.views), "views_needed": int(sc.get("views", 8)),
                    "noise_spot": self.noise_spot, "noise_spots": sc.get("noise_spots", ["left", "middle", "right"]),
                    "plane": self.plane and {k: self.plane[k] for k in ("height_m", "tilt_deg", "inliers")},
                    "live": self.live, "result": self.result, "out_dir": str(self.out_dir) if self.out_dir else None,
                    "frames": self.frames}

    # ---- buttons ----------------------------------------------------------------------------------------
    def action(self, name: str, value: str | None = None) -> dict:
        with self.lock:
            if name == "restart":
                keep = self.name
                self.reset()
                self.name = keep
            elif name == "name" and value:
                # keep decimal points and commas: "4.5 cm cube" must not become "45 cm cube"
                self.name = "".join(c for c in value.strip() if c.isalnum() or c in "-_ .,")[:40].strip() or self.name
            elif name == "capture" and self.step in ("place", "turn") and self.live:
                self._capture(force=True)
            elif name == "retake" and self.views:
                self.views.pop()
                self.step = "turn" if self.views else "place"
                self.message = self._turn_text() if self.views else self._text("place")
                self.moved = True
            elif name == "skip" and self.step == "noise":
                self._finish_noise()
            elif name == "finish" and self.step in ("turn", "noise") and len(self.views) >= 2:
                if self.step == "turn":
                    self.step = "noise"
                self._finish_noise()
        return self.state()

    # ---- frames -----------------------------------------------------------------------------------------
    def update(self, frame) -> None:
        with self.lock:
            self.frames += 1
            self.K = frame.K
            self._last_bgr = frame.bgr
            self._last_depth = frame.depth_mm
            try:
                if self.step == "table":
                    self._table(frame)
                elif self.step in ("place", "turn", "noise"):
                    self._object(frame)
                if self.step == "save":
                    self._save()
            except Exception as exc:          # a bad frame must not end the scan
                self.warning = f"{type(exc).__name__}: {exc}"
            self.overlay_jpg = self._overlay(frame)

    def _table(self, f) -> None:
        sc, seg = self.cfg.get("scan", {}), self.cfg.get("segment", {})
        pts, _ = G.backproject(f.depth_mm, f.K, stride=4, lo_mm=seg.get("depth_lo_mm", 150),
                               hi_mm=seg.get("depth_hi_mm", 3000))
        fit = G.fit_plane(pts, iters=int(sc.get("ransac_iters", 150)), thresh=float(sc.get("plane_thresh_m", 0.006)))
        if fit is None or fit[2] < float(sc.get("table_min_inliers", 0.45)):
            self.plane_hist.clear()
            self.warning = self._text("no_table")
            return
        n, d, ratio = fit
        if G.segment_object(f.depth_mm, f.K, n, d, seg) is not None:
            self.plane_hist.clear()
            self.warning = self._text("table_not_clear")
            return
        self.warning = ""
        self.plane_hist.append((n, d, ratio))
        if len(self.plane_hist) < self.plane_hist.maxlen:
            return
        ns = np.array([p[0] for p in self.plane_hist])
        ds = np.array([p[1] for p in self.plane_hist])
        ang = np.degrees(np.arccos(np.clip(ns @ ns.mean(axis=0) / np.linalg.norm(ns.mean(axis=0)), -1, 1))).max()
        if ang > float(sc.get("plane_angle_deg", 1.0)) or np.ptp(ds) * 1000 > float(sc.get("plane_shift_mm", 3)):
            return
        n = ns.mean(axis=0)
        n /= np.linalg.norm(n)
        d = float(ds.mean())
        R, origin = G.plane_frame(n, d)
        pose = G.camera_pose_text(n, d)
        self.plane = {"n": n.tolist(), "d": d, "R": R, "origin": origin, "inliers": round(float(ratio), 3), **pose}
        self.step = "place"
        self.message = self._text("table_found", height_cm=round(d * 100, 1), tilt=round(pose["tilt_deg"])) + " " \
            + self._text("place")

    def _measure(self, f) -> dict | None:
        p = self.plane
        seg = G.segment_object(f.depth_mm, f.K, np.array(p["n"]), p["d"], self.cfg.get("segment", {}))
        if seg is None:
            return None
        view = G.measure_view(seg["points"], p["R"], p["origin"], self.cfg.get("measure", {}))
        view["area_px"] = int(seg["mask"].sum())
        view["box"] = seg["box"]
        view["touches_edge"] = seg["touches_edge"]
        view["roi_xyz"] = roi_median_xyz(f.depth_mm, seg["box"], f.K)
        view["_mask"] = seg["mask"]
        return view

    def _object(self, f) -> None:
        sc = self.cfg.get("scan", {})
        v = self._measure(f)
        now = self.clock()
        if self.step == "noise" and self.still_since is not None and self.ref is not None and \
                self.ref.get("_collecting"):
            if v is not None and np.linalg.norm(np.subtract(v["centre"], self.ref["centre"])) * 1000 > \
                    float(sc.get("move_mm", 10)) / 2:
                self.ref, self.still_since = v, now          # it moved while measuring: wait and start again
                self.noise_samples, self.noise_frames_seen = [], 0
                self.message = self._text("noise_moved")
                return
            self.noise_frames_seen += 1
            if v is not None:
                self.noise_samples.append(v)
            if self.noise_frames_seen >= int(sc.get("noise_frames", 20)):
                self._close_spot()
            return
        if v is None:
            self.live = None
            self.moved = True
            self.still_since = None
            self.ref = None
            self.warning = self._text("no_object") if self.step == "place" else ""
            return
        self.live = {k: round(v[k] * 1000, 1) for k in ("height", "length", "width", "diameter")}
        self.live["shape"] = G.classify(v, self.cfg.get("measure", {}))
        if v["touches_edge"]:
            self.warning = self._text("edge")
            self.still_since = None
            return
        self.warning = ""
        if self.anchor is not None and self._changed(self.anchor, v, sc, still=False):
            self.moved = True
        if self.ref is None or self._changed(self.ref, v, sc, still=True):
            self.ref = v
            self.still_since = now
            return
        if now - self.still_since < float(sc.get("still_s", 1.0)):
            return
        if self.step == "place" or (self.step == "turn" and self.moved):
            self._capture()
        elif self.step == "noise" and self.moved:
            self.ref["_collecting"] = True
            self.noise_samples, self.noise_frames_seen = [], 0
            self.message = self._text("noise_hold")

    @staticmethod
    def _changed(a: dict, b: dict, sc: dict, still: bool) -> bool:
        """still=True: has it moved at all (stillness test). still=False: was it really moved or turned."""
        lim_mm = float(sc.get("still_mm", 4)) if still else float(sc.get("move_mm", 10))
        dc = np.linalg.norm(np.subtract(a["centre"], b["centre"])) * 1000
        dh = abs(a["height"] - b["height"]) * 1000
        darea = abs(a["area_px"] - b["area_px"]) / max(a["area_px"], 1)
        # a near-square footprint has no long side: its yaw is only defined modulo 90 deg
        square = min(a["length"] / max(a["width"], 1e-6), b["length"] / max(b["width"], 1e-6)) < 1.15
        period = 90.0 if square else 180.0
        dyaw = abs((a["yaw_deg"] - b["yaw_deg"] + period / 2) % period - period / 2)
        fill = float(sc.get("boxy_fill", 0.97))          # yaw means something only for box-like footprints
        boxy = a["rect_fill"] >= fill and b["rect_fill"] >= fill
        if still:
            return dc > lim_mm or dh > lim_mm or darea > float(sc.get("still_area", 0.08)) or \
                (boxy and dyaw > float(sc.get("still_deg", 3)))
        return dc > lim_mm or darea > float(sc.get("area_change", 0.25)) or \
            (boxy and dyaw > float(sc.get("turn_deg", 15)))

    def _turn_text(self) -> str:
        n = int(self.cfg.get("scan", {}).get("views", 8))
        return self._text("turn", k=len(self.views) + 1, n=n)

    def _capture(self, force: bool = False) -> None:
        v = self.ref if not force else (self.ref or None)
        if v is None:
            return
        view = {k: val for k, val in v.items() if not k.startswith("_")}
        view["roi_xyz"] = None if v["roi_xyz"] is None else [float(x) for x in v["roi_xyz"]]
        view["_mask"] = v["_mask"]
        view["_bgr"] = self._last_bgr
        view["_depth"] = self._last_depth
        view["_K"] = self.K
        self.views.append(view)
        self.anchor = v
        self.moved = False
        self.still_since = None
        self.ref = None
        n = int(self.cfg.get("scan", {}).get("views", 8))
        if len(self.views) >= n:
            self.step = "noise"
            self.noise_spot = 0
            self.message = self._noise_text()
        else:
            self.step = "turn"
            self.message = self._text("captured", k=len(self.views), n=n) + " " + self._turn_text()

    def _noise_text(self) -> str:
        spots = self.cfg.get("scan", {}).get("noise_spots", ["left", "middle", "right"])
        return self._text("noise", spot=spots[self.noise_spot], k=self.noise_spot + 1, n=len(spots))

    def _close_spot(self) -> None:
        s = self.noise_samples
        frames = max(self.noise_frames_seen, 1)
        res = {"spot": self.noise_spot + 1, "frames": frames, "valid": len(s),
               "dropout": round(1 - len(s) / frames, 3)}
        if len(s) >= 3:
            c = np.array([v["centre"] for v in s]) * 1000
            res["centre_std_mm"] = np.std(c, axis=0).round(2).tolist()
            for k in ("height", "length", "width", "diameter"):
                res[f"{k}_std_mm"] = round(float(np.std([v[k] for v in s]) * 1000), 2)
            roi = np.array([v["roi_xyz"] for v in s if v["roi_xyz"] is not None])
            if len(roi) >= 3:
                res["camera_xyz_std_mm"] = (np.std(roi, axis=0) * 1000).round(2).tolist()
                res["camera_z_m"] = round(float(np.median(roi[:, 2])), 3)
        self.noise_results.append(res)
        self.noise_spot += 1
        self.anchor = s[-1] if s else self.anchor
        self.ref, self.still_since, self.moved = None, None, False
        spots = self.cfg.get("scan", {}).get("noise_spots", ["left", "middle", "right"])
        if self.noise_spot >= len(spots):
            self._finish_noise()
        else:
            self.message = self._noise_text()

    def _finish_noise(self) -> None:
        self.step = "save"
        self.message = self._text("save")

    # ---- results ----------------------------------------------------------------------------------------
    def _save(self) -> None:
        views = self.views
        fused = G.fuse(views, self.cfg.get("measure", {}))
        colours = []
        for v in views:
            c = G.colour_stats(v["_bgr"], v["_mask"])
            if c:
                colours.append(c)
        colour = min(colours, key=lambda c: c["hue_spread"]) if colours else {}
        if colours:
            colour = dict(colour, hue=float(np.median([c["hue"] for c in colours])))
        noise = self._noise_summary()
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        safe = "-".join(self.name.lower().replace(",", " ").split()).strip(".-") or "object"
        out = self.out_root / f"{safe}-{stamp}"
        i = 1
        while out.exists():                       # never write into an existing folder
            out = self.out_root / f"{safe}-{stamp}-{i}"
            i += 1
        rgb = colour.get("rgb", [180, 180, 180])
        report = {
            "name": self.name, "created_at": datetime.now().isoformat(timespec="seconds"),
            "source": self.source_info, "intrinsics": self.K.as_dict() if self.K else None,
            "table": {k: self.plane[k] for k in ("height_m", "tilt_deg", "inliers")} | {"normal_camera": self.plane["n"]},
            "measured": fused, "colour": colour,
            "detector_hsv": G.hsv_ranges(colour) if colour else None,
            "noise": noise,
            "twin": {"mujoco_geom": export.mujoco_geom(fused, rgb),
                     "note": "MuJoCo sizes are half-extents (box) or radius and half-height (cylinder)."},
            "views": [{k: v[k] for k in ("height", "length", "width", "diameter", "yaw_deg", "rect_fill",
                                         "circle_rms", "points", "area_px")} for v in views],
        }
        try:
            report["_mesh_parts"] = self._scan_mesh()
            report["scan_mesh"] = self.mesh_info
        except Exception as exc:                  # the measured shape is saved even if the mesh fails
            report["scan_mesh"] = {"error": f"{type(exc).__name__}: {exc}"}
        photos = []
        for i, v in enumerate(views, 1):
            photos.append((f"view_{i:02d}.jpg", v["_bgr"]))
            photos.append((f"view_{i:02d}_mask.jpg", self._draw(v["_bgr"].copy(), v)))
        has_mesh = bool(report.get("_mesh_parts"))
        export.save_scan(out, report, photos)
        report["_mesh_parts"] = has_mesh
        self.out_dir = out
        self.result = {"shape": fused["shape"], **{k: round(v * 1000, 1) for k, v in fused.items()
                                                    if k.endswith("_m") and isinstance(v, float)
                                                    and not k.endswith("spread_m")},
                       "colour_rgb": rgb, "noise": noise.get("summary"), "folder": str(out),
                       "mesh": bool(report.get("_mesh_parts")), "mesh_info": self.mesh_info}
        self.step = "done"
        self.message = self._text("done", path=str(out), folder=out.name)

    def _scan_mesh(self) -> list[dict]:
        """Every view's visible surface, in the table frame, turned onto view 1 about the vertical axis."""
        mc = self.cfg.get("mesh", {})
        self.mesh_info = {}
        if not mc.get("enabled", True):
            return []
        p = self.plane
        clouds, surfaces = [], []
        for v in self.views:
            stride = int(mc.get("stride", 0)) or (2 if v["area_px"] > int(mc.get("auto_stride_px", 15000)) else 1)
            verts, cols, faces = G.surface_mesh(v["_depth"], v["_K"], v["_mask"], v["_bgr"], stride=stride,
                                                max_jump_m=float(mc.get("max_jump_m", 0.012)),
                                                smooth=int(mc.get("median_px", 5)))
            if len(faces) < 20:
                continue
            pv = G.to_plane(verts, p["R"], p["origin"])
            pv[:, :2] -= np.asarray(v["centre"])        # each view centred on its own footprint
            clouds.append(pv)
            surfaces.append((pv, cols, faces))
        if not surfaces:
            return []
        al = G.align_views(clouds, step_deg=float(mc.get("align_step_deg", 30)))
        parts = []
        for (pv, cols, faces), (th, shift, _) in zip(surfaces, al):
            q = pv @ G._rot_z(th).T
            q[:, :2] += shift
            parts.append({"vertices": q, "faces": faces, "colours": cols, "normals": G.vertex_normals(q, faces)})
        allv = np.concatenate([x["vertices"] for x in parts])
        ext = np.percentile(allv, 99, axis=0) - np.percentile(allv, 1, axis=0)
        self.mesh_info = {"views": len(parts), "triangles": int(sum(len(x["faces"]) for x in parts)),
                          "align_error_mm": [round(e * 1000, 1) for _, _, e in al],
                          "extent_mm": (ext * 1000).round(1).tolist(),
                          "note": "Each view's visible surface, turned about the vertical axis onto view 1. "
                                  "Open surfaces, not a closed solid; object.glb is the measured shape."}
        return parts

    def _noise_summary(self) -> dict:
        r = self.noise_results
        out = {"spots": r}
        got = [x for x in r if "centre_std_mm" in x]
        if got:
            summ = {"centre_std_mm": np.mean([x["centre_std_mm"] for x in got], axis=0).round(2).tolist(),
                    "height_std_mm": round(float(np.mean([x["height_std_mm"] for x in got])), 2),
                    "dropout": round(float(np.mean([x["dropout"] for x in r])), 3)}
            cam = [x["camera_xyz_std_mm"] for x in got if "camera_xyz_std_mm" in x]
            if cam:
                summ["camera_xyz_std_mm"] = np.mean(cam, axis=0).round(2).tolist()
            out["summary"] = summ
            out["for_training"] = ("Per-frame scatter of the camera's numbers with the object still; the twin's "
                                   "camera model should not be cleaner than this.")
        return out

    # ---- picture for the page -----------------------------------------------------------------------------
    _last_bgr = None
    _last_depth = None
    mesh_info: dict = {}

    def _draw(self, img, v) -> np.ndarray:
        m = v.get("_mask")
        if m is not None:
            cnts, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnts, -1, (114, 0, 225), 2)
        x0, y0, x1, y1 = v["box"]
        txt = f"h {v['height'] * 1000:.0f}  {v['length'] * 1000:.0f} x {v['width'] * 1000:.0f} mm"
        cv2.putText(img, txt, (x0, max(18, y0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
        return img

    def _overlay(self, f) -> bytes:
        img = f.bgr.copy()
        if self.ref is not None:
            img = self._draw(img, self.ref)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpg.tobytes() if ok else b""


def default_config() -> dict:
    return copy.deepcopy(DEFAULTS)


DEFAULTS = {
    "scan": {"views": 8, "still_s": 1.0, "still_mm": 4, "still_area": 0.08, "still_deg": 3, "move_mm": 10,
             "turn_deg": 15, "boxy_fill": 0.97,
             "area_change": 0.25, "stable_frames": 5, "table_min_inliers": 0.45, "plane_angle_deg": 1.0,
             "plane_shift_mm": 3, "plane_thresh_m": 0.006, "ransac_iters": 150,
             "noise_spots": ["left", "middle", "right"], "noise_frames": 20},
    "segment": {"min_height_m": 0.006, "max_height_m": 0.45, "min_pixels": 400, "min_points": 200,
                "erode_iters": 0, "edge_tol_mm": 8, "edge_tol_frac": 0.015, "depth_lo_mm": 150,
                "depth_hi_mm": 3000},
    "measure": {"height_percentile": 98, "top_band_m": 0.006, "extent_percentiles": [1, 99],
                "box_fill_min": 0.97, "cylinder_rms_max": 0.04},
    "output": {"dir": "object_scans", "default_name": "object"},
    "mesh": {"enabled": True, "stride": 0, "auto_stride_px": 15000, "max_jump_m": 0.012, "median_px": 5,
             "align_step_deg": 30},
    "texts": {
        "table": "Clear the table in front of the camera and keep your hands out of view.",
        "no_table": "No table in view yet: point the camera at the table, 30-80 cm away.",
        "table_not_clear": "Something stands on the table: clear it first.",
        "table_found": "Table found: camera {height_cm} cm above it, tilted {tilt} deg.",
        "place": "Put the object in the middle of the table and let go.",
        "no_object": "No object yet: put it in the middle of the table.",
        "edge": "The object touches the edge of the picture: move it towards the middle.",
        "captured": "View {k} of {n} saved.",
        "turn": "Turn the object by about 45 deg, then let go (view {k} of {n}).",
        "noise": "Move the object to the {spot} of the table and let go ({k} of {n}).",
        "noise_hold": "Hold on: measuring how much the numbers scatter while nothing moves...",
        "noise_moved": "It moved while measuring: let go and keep your hands out of view.",
        "save": "Saving the scan...",
        "done": "Done. Files are in {path}.",
    },
    "camera": {"fps": 8, "services": {"image": "get_camera_image", "depth": "get_depth_frame", "scene": "get_scene"},
               "timeout_s": 2.0, "fallback_hfov_deg": 69.0},
    "web": {"host": "127.0.0.1", "port": 8095},
}

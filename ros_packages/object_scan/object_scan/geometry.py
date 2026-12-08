"""Measuring one object on a table from an RGB image and the depth aligned to it. numpy and OpenCV only.

Frames: the camera's optical frame is RDF (x right, y down, z forward), metres. The table plane is n.p + d = 0
with n pointing towards the camera (so d > 0 is the camera's height above the table). The plane frame has its
origin under the camera, z = n (up), x along the camera's view direction projected onto the table.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def as_dict(self) -> dict:
        return {"fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy, "width": self.width,
                "height": self.height}


def backproject(depth_mm: np.ndarray, K: Intrinsics, mask: np.ndarray | None = None, stride: int = 1,
                lo_mm: float = 150.0, hi_mm: float = 3000.0) -> tuple[np.ndarray, np.ndarray]:
    """Points (N, 3) in metres and their pixel indices (N, 2: row, col) for valid depths."""
    d = depth_mm[::stride, ::stride].astype(np.float64)
    rows, cols = np.mgrid[0:depth_mm.shape[0]:stride, 0:depth_mm.shape[1]:stride]
    ok = (d > lo_mm) & (d < hi_mm)
    if mask is not None:
        ok &= mask[::stride, ::stride]
    z = d[ok] / 1000.0
    r, c = rows[ok], cols[ok]
    x = (c - K.cx) * z / K.fx
    y = (r - K.cy) * z / K.fy
    return np.stack([x, y, z], axis=1), np.stack([r, c], axis=1)


def fit_plane(points: np.ndarray, iters: int = 200, thresh: float = 0.006,
              rng: np.random.Generator | None = None) -> tuple[np.ndarray, float, float] | None:
    """RANSAC plane then least squares on the inliers. Returns (n, d, inlier ratio) with n towards the camera."""
    if len(points) < 50:
        return None
    rng = rng or np.random.default_rng(0)
    best, best_count = None, 0
    for _ in range(iters):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ a
        count = int(np.count_nonzero(np.abs(points @ n + d) < thresh))
        if count > best_count:
            best, best_count = (n, d), count
    if best is None:
        return None
    n, d = best
    inl = points[np.abs(points @ n + d) < thresh]
    centre = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centre, full_matrices=False)
    n = vt[2]
    d = -n @ centre
    if d < 0:                       # towards the camera (origin): n.0 + d = d > 0
        n, d = -n, -d
    ratio = float(np.count_nonzero(np.abs(points @ n + d) < thresh)) / len(points)
    return n, float(d), ratio


def plane_frame(n: np.ndarray, d: float) -> tuple[np.ndarray, np.ndarray]:
    """(R, origin): columns of R are the plane frame's x, y, z axes in camera coordinates."""
    z = n / np.linalg.norm(n)
    fwd = np.array([0.0, 0.0, 1.0])
    x = fwd - (fwd @ z) * z
    if np.linalg.norm(x) < 1e-6:                      # camera looking straight down
        x = np.array([1.0, 0.0, 0.0]) - z[0] * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    origin = -d * z                                   # foot of the camera on the plane
    return np.stack([x, y, z], axis=1), origin


def to_plane(points: np.ndarray, R: np.ndarray, origin: np.ndarray) -> np.ndarray:
    return (points - origin) @ R


def camera_pose_text(n: np.ndarray, d: float) -> dict:
    """Camera height above the table and its tilt (angle between the view direction and the table)."""
    tilt = float(np.degrees(np.arcsin(np.clip(-n[2], -1.0, 1.0))))
    return {"height_m": round(d, 4), "tilt_deg": round(tilt, 2)}


def segment_object(depth_mm: np.ndarray, K: Intrinsics, n: np.ndarray, d: float, cfg: dict) -> dict | None:
    """The object: pixels standing out of the table, the connected blob nearest the image centre."""
    pts, px = backproject(depth_mm, K, stride=1, lo_mm=cfg.get("depth_lo_mm", 150), hi_mm=cfg.get("depth_hi_mm", 3000))
    if not len(pts):
        return None
    h = pts @ n + d
    keep = (h > cfg.get("min_height_m", 0.006)) & (h < cfg.get("max_height_m", 0.45))
    mask = np.zeros(depth_mm.shape, np.uint8)
    mask[px[keep, 0], px[keep, 1]] = 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    count, lab, stats, cents = cv2.connectedComponentsWithStats(mask, 8)
    if count <= 1:
        return None
    centre = np.array([depth_mm.shape[1] / 2, depth_mm.shape[0] / 2])
    best, best_score = None, None
    for i in range(1, count):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < cfg.get("min_pixels", 400):
            continue
        dist = np.linalg.norm(cents[i] - centre)
        score = dist - 0.02 * area ** 0.5            # near the centre first, size breaks ties
        if best_score is None or score < best_score:
            best, best_score = i, score
    if best is None:
        return None
    blob = lab == best
    keep_px = blob
    if cfg.get("erode_iters", 0):
        keep_px = cv2.erode(blob.astype(np.uint8), k, iterations=int(cfg["erode_iters"])).astype(bool)
    # drop "flying pixels": depths that disagree with their neighbours sit between object and table
    med = cv2.medianBlur(depth_mm, 3) if depth_mm.dtype == np.uint16 else depth_mm
    diff = np.abs(depth_mm.astype(np.int32) - med.astype(np.int32))
    tol = np.maximum(cfg.get("edge_tol_mm", 8), depth_mm.astype(np.float64) * cfg.get("edge_tol_frac", 0.015))
    keep_px = keep_px & (diff <= tol)
    obj_pts, obj_px = backproject(depth_mm, K, mask=keep_px, stride=1)
    if len(obj_pts) < cfg.get("min_points", 200):
        return None
    x, y, w, hgt = (int(v) for v in stats[best, :4])
    return {"mask": blob, "points": obj_pts, "pixels": obj_px, "box": (x, y, x + w, y + hgt),
            "touches_edge": x <= 1 or y <= 1 or x + w >= depth_mm.shape[1] - 1 or y + hgt >= depth_mm.shape[0] - 1}


def _circle_fit(xy: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Least-squares circle (Kasa) through 2-D points: centre, radius, RMS residual."""
    A = np.column_stack([2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))])
    b = (xy ** 2).sum(axis=1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    c = sol[:2]
    r = float(np.sqrt(max(sol[2] + c @ c, 1e-12)))
    res = np.sqrt(((xy - c) ** 2).sum(axis=1)) - r
    return c, r, float(np.sqrt(np.mean(res ** 2)))


def measure_view(points: np.ndarray, R: np.ndarray, origin: np.ndarray, cfg: dict) -> dict:
    """Size of the object in one view, in the plane frame (metres)."""
    p = to_plane(points, R, origin)
    # the top: points within a band under the highest ones, then their median (depth noise is symmetric)
    hq = cfg.get("height_percentile", 98)
    top = np.percentile(p[:, 2], hq)
    band = p[:, 2] > top - cfg.get("top_band_m", 0.006)
    height = float(np.median(p[band, 2]))
    xy = p[:, :2].astype(np.float32)
    (cx, cy), (w, h), ang = cv2.minAreaRect(xy)
    a = np.radians(ang)
    rot = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    q = (p[:, :2] - [cx, cy]) @ rot.T
    lo_q, hi_q = cfg.get("extent_percentiles", [1, 99])
    ext = np.percentile(q, hi_q, axis=0) - np.percentile(q, lo_q, axis=0)
    length, width = float(max(ext)), float(min(ext))
    yaw = float(np.degrees(a if ext[0] >= ext[1] else a + np.pi / 2)) % 180.0
    hull = cv2.convexHull(xy).reshape(-1, 2)
    hull_area = float(cv2.contourArea(hull))
    rect_area = max(float(ext[0] * ext[1]), 1e-9)
    c, r, rms = _circle_fit(hull.astype(np.float64)) if len(hull) >= 5 else (np.array([cx, cy]), 0.0, 1.0)
    return {"height": height, "length": length, "width": width, "yaw_deg": yaw,
            "centre": [float(cx), float(cy)], "diameter": 2 * r, "circle_rms": rms,
            "rect_fill": hull_area / rect_area, "hull": hull.tolist(), "points": int(len(p))}


def classify(view: dict, cfg: dict) -> str:
    if view["rect_fill"] >= cfg.get("box_fill_min", 0.97):
        return "box"
    if view["diameter"] > 0 and view["circle_rms"] / (view["diameter"] / 2) < cfg.get("cylinder_rms_max", 0.04):
        return "cylinder"
    return "prism"


def fuse(views: list[dict], cfg: dict) -> dict:
    """One size from several views (the object turned on the table between them)."""
    if not views:
        raise ValueError("no views")
    shapes = [classify(v, cfg) for v in views]
    shape = max(set(shapes), key=shapes.count)
    med = lambda k: float(np.median([v[k] for v in views]))
    spread = lambda k: float(np.std([v[k] for v in views]))
    out = {"shape": shape, "views": len(views), "votes": {s: shapes.count(s) for s in set(shapes)},
           "height_m": med("height"), "height_spread_m": spread("height")}
    if shape == "box":
        out.update(length_m=med("length"), width_m=med("width"),
                   length_spread_m=spread("length"), width_spread_m=spread("width"))
    elif shape == "cylinder":
        out.update(diameter_m=med("diameter"), diameter_spread_m=spread("diameter"))
    # the footprint as seen from every side: hulls turned to a common yaw, about their own centres
    merged = []
    for v in views:
        a = -np.radians(v["yaw_deg"])
        rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        merged.append((np.asarray(v["hull"]) - v["centre"]) @ rot.T)
    allp = np.concatenate(merged).astype(np.float32)
    out["footprint_m"] = cv2.convexHull(allp).reshape(-1, 2).astype(float).round(5).tolist()
    return out


def colour_stats(bgr: np.ndarray, mask: np.ndarray) -> dict:
    """Median HSV of the object's pixels and the ranges a detector should use (OpenCV HSV: H 0-179)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[mask.astype(bool)]
    if len(hsv) < 20:
        return {}
    h = hsv[:, 0].astype(np.float64)
    ang = h / 180.0 * 2 * np.pi                          # hue is circular: red sits at both ends
    mean_ang = np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())
    hue = float((np.degrees(mean_ang) / 2) % 180)
    dev = (h - hue + 90) % 180 - 90
    s, v = hsv[:, 1].astype(float), hsv[:, 2].astype(float)
    rgb = cv2.cvtColor(np.uint8([[[hue, np.median(s), np.median(v)]]]), cv2.COLOR_HSV2RGB)[0, 0]
    return {"hue": round(hue, 1), "hue_spread": round(float(np.percentile(np.abs(dev), 90)), 1),
            "sat_median": float(np.median(s)), "val_median": float(np.median(v)),
            "sat_p10": float(np.percentile(s, 10)), "val_p10": float(np.percentile(v, 10)),
            "rgb": [int(c) for c in rgb], "pixels": int(len(hsv))}


def hsv_ranges(c: dict, margin_h: float = 4.0) -> list:
    """Detector thresholds in oak_real/detectors.py's format: a list of [low, high] HSV triples."""
    half = min(c["hue_spread"] + margin_h, 30.0)
    lo_h, hi_h = c["hue"] - half, c["hue"] + half
    s_lo = int(max(40, c["sat_p10"] * 0.8))
    v_lo = int(max(30, c["val_p10"] * 0.7))
    if lo_h < 0:
        return [[[0, s_lo, v_lo], [int(hi_h), 255, 255]], [[int(180 + lo_h), s_lo, v_lo], [179, 255, 255]]]
    if hi_h > 179:
        return [[[int(lo_h), s_lo, v_lo], [179, 255, 255]], [[0, s_lo, v_lo], [int(hi_h - 180), 255, 255]]]
    return [[[int(lo_h), s_lo, v_lo], [int(hi_h), 255, 255]]]


# ---- the scanned mesh: each view's visible surface, aligned about the vertical axis ----------------------
def surface_mesh(depth_mm: np.ndarray, K: Intrinsics, mask: np.ndarray, bgr: np.ndarray, stride: int = 1,
                 max_jump_m: float = 0.012, smooth: int = 5):
    """The object's visible surface as triangles between neighbouring pixels, coloured from the picture.
    Returns (vertices (N, 3) camera frame, colours (N, 3) 0-1 RGB, faces (M, 3))."""
    d16 = depth_mm
    if smooth and depth_mm.dtype == np.uint16:
        d16 = cv2.medianBlur(depth_mm, smooth)          # depth noise, not the edges
    rows = np.arange(0, depth_mm.shape[0], stride)
    cols = np.arange(0, depth_mm.shape[1], stride)
    d = d16[np.ix_(rows, cols)].astype(np.float64) / 1000.0
    m = mask[np.ix_(rows, cols)].astype(bool) & (d > 0.15) & (d < 3.0)
    rr, cc = np.meshgrid(rows, cols, indexing="ij")
    idx = -np.ones(d.shape, np.int64)
    idx[m] = np.arange(int(m.sum()))
    z = d[m]
    verts = np.stack([(cc[m] - K.cx) * z / K.fx, (rr[m] - K.cy) * z / K.fy, z], axis=1)
    colours = bgr[rr[m], cc[m]][:, ::-1].astype(np.float64) / 255.0
    a, b, c, e = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
    za, zb, zc, ze = d[:-1, :-1], d[:-1, 1:], d[1:, :-1], d[1:, 1:]
    faces = []
    for (i, j, k), (zi, zj, zk) in (((a, c, b), (za, zc, zb)), ((b, c, e), (zb, zc, ze))):
        ok = (i >= 0) & (j >= 0) & (k >= 0)
        zs = np.stack([zi, zj, zk])
        ok &= (zs.max(axis=0) - zs.min(axis=0)) < max_jump_m
        faces.append(np.stack([i[ok], j[ok], k[ok]], axis=1))
    return verts, colours, np.concatenate(faces) if faces else np.zeros((0, 3), np.int64)


def vertex_normals(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    n = np.zeros_like(verts)
    if len(faces):
        fn = np.cross(verts[faces[:, 1]] - verts[faces[:, 0]], verts[faces[:, 2]] - verts[faces[:, 0]])
        for k in range(3):
            np.add.at(n, faces[:, k], fn)
    norm = np.linalg.norm(n, axis=1, keepdims=True)
    return n / np.where(norm > 0, norm, 1)


def _rot_z(theta: float) -> np.ndarray:
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _icp_z(P: np.ndarray, M: np.ndarray, theta0: float, iters: int = 20, reject_m: float = 0.02):
    """Turn P about z (and shift it in x, y) onto M. Returns (theta, shift xy, median distance)."""
    theta, t = theta0, np.zeros(2)
    err = np.inf
    for _ in range(iters):
        Q = P @ _rot_z(theta).T
        Q[:, :2] += t
        dist2 = ((Q[:, None, :] - M[None, :, :]) ** 2).sum(axis=2)
        j = dist2.argmin(axis=1)
        dmin = np.sqrt(dist2[np.arange(len(Q)), j])
        keep = dmin < max(reject_m, np.percentile(dmin, 50))
        if keep.sum() < 10:
            break
        err = float(np.median(dmin[keep]))
        a, b = P[keep, :2], M[j[keep], :2]               # 2-D Kabsch: rotation about z and a shift
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        H = (a - ca).T @ (b - cb)
        dth = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        R2 = np.array([[np.cos(dth), -np.sin(dth)], [np.sin(dth), np.cos(dth)]])
        t_new = cb - R2 @ ca
        if abs(dth - theta) < 1e-4 and np.linalg.norm(t_new - t) < 1e-5:
            theta, t = dth, t_new
            break
        theta, t = dth, t_new
    return theta, t, err


def align_views(clouds: list[np.ndarray], step_deg: float = 30.0, sample: tuple[int, int] = (300, 1500),
                rng: np.random.Generator | None = None) -> list[tuple[float, np.ndarray, float]]:
    """Each view's turn about the vertical axis (and shift) onto the views before it. Clouds are object points
    in the table frame, each centred on its own footprint. View 1 is the reference."""
    rng = rng or np.random.default_rng(0)
    pick = lambda X, n: X[rng.choice(len(X), min(n, len(X)), replace=False)]
    out = [(0.0, np.zeros(2), 0.0)]
    model = pick(clouds[0], sample[1])
    for P in clouds[1:]:
        p = pick(P, sample[0])
        best = None
        for g in np.radians(np.arange(0.0, 360.0, step_deg)):
            th, t, err = _icp_z(p, model, g)
            if best is None or err < best[2]:
                best = (th, t, err)
        out.append(best)
        Q = P @ _rot_z(best[0]).T
        Q[:, :2] += best[1]
        model = pick(np.concatenate([model, Q]), sample[1])
    return out

"""Small pictures of objects for the Studio's object card (Mazen, 22 Nov: a picture beside every object, as the
scans had). A flat-shaded drawing of triangle meshes from a three-quarter view, made with numpy and OpenCV only (no
OpenGL on pib or a VM): pib's own objects get theirs from make_defaults() (shipped as config/object_pictures/*.png),
an uploaded 3D model gets one when it is saved.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

SIZE = (320, 240)              # width, height (the card shows 96 x 72)
SUPERSAMPLE = 3


def _view(az_deg: float, el_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    az, el = math.radians(az_deg), math.radians(el_deg)
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])   # towards the viewer
    right = np.cross([0.0, 0.0, 1.0], d)
    right /= np.linalg.norm(right)
    up = np.cross(d, right)
    return d, right, up


def render(parts: list[tuple], size: tuple[int, int] = SIZE, az: float = -55.0, el: float = 24.0) -> bytes:
    """parts: [(vertices (n, 3) in metres with z up, faces (m, 3), rgb 0-255)]. A PNG with a transparent background:
    a depth-buffered drawing, smooth shading where neighbouring faces meet at under 35 deg, flat elsewhere."""
    import cv2
    W, H = size[0] * SUPERSAMPLE, size[1] * SUPERSAMPLE
    d, right, up = _view(az, el)
    light = d * 0.55 + up * 0.65 + right * 0.25
    light /= np.linalg.norm(light)
    half = (light + d) / np.linalg.norm(light + d)
    allv = np.concatenate([np.asarray(v, float) for v, _, _ in parts])
    P = np.stack([allv @ right, allv @ up], axis=1)
    lo, hi = P.min(axis=0), P.max(axis=0)
    span = max((hi - lo)[0] / (W * 0.84), (hi - lo)[1] / (H * 0.80), 1e-9)
    centre = (lo + hi) / 2

    def to_px(pts):
        q = np.stack([pts @ right, pts @ up], axis=-1)
        return ((q - centre) / span) * [1, -1] + [W / 2, H / 2]

    img = np.zeros((H, W, 3), np.float32)
    zbuf = np.full((H, W), -np.inf, np.float32)
    cover = np.zeros((H, W), np.float32)
    # a soft shadow on the table under everything
    zmin = float(allv[:, 2].min())
    low = allv[allv[:, 2] < zmin + 0.004]
    foot = low if len(low) >= 3 else allv
    fp = to_px(foot)
    rx = np.ptp(fp[:, 0]) * 0.62 + 6 * SUPERSAMPLE
    ry = max(rx * 0.28, 4.0)
    shadow = np.zeros((H, W), np.float32)
    cv2.ellipse(shadow, (int(fp[:, 0].mean()), int(fp[:, 1].max() - ry * 0.2)), (int(rx), int(ry)), 0, 0, 360, 1.0, -1)
    shadow = cv2.GaussianBlur(shadow, (0, 0), 7 * SUPERSAMPLE) * 0.28
    cos_smooth = math.cos(math.radians(35))
    for v, f, rgb in parts:
        v = np.asarray(v, float)
        f = np.asarray(f, int)
        t = v[f]
        fn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        fn /= np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12
        vn = np.zeros_like(v)
        np.add.at(vn, f.ravel(), np.repeat(fn, 3, axis=0))
        vn /= np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12
        base = np.asarray(rgb, np.float32) / 255.0
        px = to_px(v)
        depth = v @ d
        for k in np.nonzero((fn @ d) > 1e-6)[0]:
            ia, ib, ic = f[k]
            A, B, C = px[ia], px[ib], px[ic]
            x0, x1 = int(max(0, np.floor(min(A[0], B[0], C[0])))), int(min(W - 1, np.ceil(max(A[0], B[0], C[0]))))
            y0, y1 = int(max(0, np.floor(min(A[1], B[1], C[1])))), int(min(H - 1, np.ceil(max(A[1], B[1], C[1]))))
            if x1 < x0 or y1 < y0:
                continue
            den = (B[1] - C[1]) * (A[0] - C[0]) + (C[0] - B[0]) * (A[1] - C[1])
            if abs(den) < 1e-9:
                continue
            xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            w0 = ((B[1] - C[1]) * (xs - C[0]) + (C[0] - B[0]) * (ys - C[1])) / den
            w1 = ((C[1] - A[1]) * (xs - C[0]) + (A[0] - C[0]) * (ys - C[1])) / den
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not inside.any():
                continue
            z = w0 * depth[ia] + w1 * depth[ib] + w2 * depth[ic]
            sub = zbuf[y0:y1 + 1, x0:x1 + 1]
            win = inside & (z > sub)
            if not win.any():
                continue
            ns = [vn[i] if vn[i] @ fn[k] > cos_smooth else fn[k] for i in (ia, ib, ic)]
            n = w0[..., None] * ns[0] + w1[..., None] * ns[1] + w2[..., None] * ns[2]
            n /= np.linalg.norm(n, axis=-1, keepdims=True) + 1e-12
            lam = np.clip(n @ light, 0.0, 1.0)
            spec = np.clip(n @ half, 0.0, 1.0) ** 28
            col = base[None, None, :] * (0.40 + 0.64 * lam[..., None]) + 0.20 * spec[..., None]
            sub[win] = z[win]
            img[y0:y1 + 1, x0:x1 + 1][win] = np.clip(col[win], 0.0, 1.0)
            cover[y0:y1 + 1, x0:x1 + 1][win] = 1.0
    alpha = np.maximum(cover, shadow * (1 - cover))
    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
    a = cv2.resize(alpha, size, interpolation=cv2.INTER_AREA)
    cov = cv2.resize(cover, size, interpolation=cv2.INTER_AREA)
    rgb_out = np.where(cov[..., None] > 1e-4, img / np.maximum(cov[..., None], 1e-4), 0.0)  # un-premultiply the edges
    rgba = np.dstack([np.clip(rgb_out, 0, 1)[:, :, ::-1], a])          # OpenCV writes BGRA
    ok, png = cv2.imencode(".png", np.clip(rgba * 255.0, 0, 255).astype(np.uint8))
    if not ok:
        raise RuntimeError("the picture could not be encoded")
    return png.tobytes()


# ---- shapes ------------------------------------------------------------------------------------------------------
def rounded_box(size: tuple[float, float, float], r: float):
    """A box with rounded edges and corners (the hull of eight spheres)."""
    import trimesh
    s = trimesh.creation.icosphere(subdivisions=2, radius=r)
    half = np.asarray(size, float) / 2 - r
    pts = np.concatenate([s.vertices + half * np.array(c) for c in
                          [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]])
    return trimesh.convex.convex_hull(pts)


def _place(mesh, xyz=(0, 0, 0), yaw_deg: float = 0.0):
    import trimesh
    m = mesh.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(yaw_deg), [0, 0, 1]))
    m.apply_translation(np.asarray(xyz, float))
    return m


def die(edge: float, rgb, xyz=(0, 0, 0), yaw: float = 0.0) -> list[tuple]:
    """A foam die: rounded edges (8 % of the edge, as the replays draw it) and white pips on the visible faces."""
    import trimesh
    from .scene_spec import DICE_FACES, PIPS, PIP_R, PIP_STEP
    body = rounded_box((edge, edge, edge), 0.08 * edge)
    body.apply_translation([0, 0, edge / 2])
    parts = [(_place(body, xyz, yaw), rgb)]
    pip = trimesh.creation.cylinder(radius=PIP_R * edge, height=0.0008, sections=20)
    for num, (ax, side) in DICE_FACES.items():
        a1, a2 = [i for i in range(3) if i != ax]
        for u, v in PIPS[num]:
            p = [0.0, 0.0, 0.0]
            p[ax] = side * (edge / 2 + 0.0004)
            p[a1], p[a2] = u * PIP_STEP * edge, v * PIP_STEP * edge
            m = pip.copy()
            if ax != 2:
                axis = [0, 1, 0] if ax == 0 else [1, 0, 0]
                m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, axis))
            m.apply_translation(np.array(p) + [0, 0, edge / 2])
            parts.append((_place(m, xyz, yaw), (246, 246, 240)))
    return parts


def cylinder(d: float, h: float, rgb, xyz=(0, 0, 0)) -> list[tuple]:
    import trimesh
    m = trimesh.creation.cylinder(radius=d / 2, height=h, sections=48)
    m.apply_translation([0, 0, h / 2])
    return [(_place(m, xyz), rgb)]


def cup(d: float, h: float, rgb, xyz=(0, 0, 0), handle: bool = False, wall: float = 0.004) -> list[tuple]:
    """An open cup: turned wall and bottom; a mug gets a handle."""
    import trimesh
    r = d / 2
    prof = [[0, 0], [r, 0], [r, h], [r - wall, h], [r - wall, 0.006], [0, 0.006]]
    m = trimesh.creation.revolve(prof, sections=48)
    parts = [(_place(m, xyz), rgb)]
    if handle:
        t = trimesh.creation.torus(major_radius=h * 0.22, minor_radius=wall * 1.6, major_sections=32, minor_sections=10)
        t.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        t.apply_translation([r + h * 0.12, 0, h * 0.55])
        parts.append((_place(t, xyz), rgb))
    return parts


def bottle(d: float, h: float, rgb, xyz=(0, 0, 0)) -> list[tuple]:
    import trimesh
    r = d / 2
    prof = [[0, 0], [r, 0], [r, h * 0.62], [r * 0.42, h * 0.80], [r * 0.36, h * 0.97], [r * 0.40, h], [0, h]]
    return [(_place(trimesh.creation.revolve(prof, sections=48), xyz), rgb)]


def sphere(d: float, rgb, xyz=(0, 0, 0)) -> list[tuple]:
    import trimesh
    m = trimesh.creation.icosphere(subdivisions=3, radius=d / 2)
    m.apply_translation([0, 0, d / 2])
    return [(_place(m, xyz), rgb)]


def box(size, rgb, xyz=(0, 0, 0), yaw: float = 0.0, r: float = 0.002) -> list[tuple]:
    m = rounded_box(size, r)
    m.apply_translation([0, 0, size[2] / 2])
    return [(_place(m, xyz, yaw), rgb)]


def _mesh_parts(parts: list[tuple]) -> list[tuple]:
    return [(m.vertices, m.faces, rgb) for m, rgb in parts]


PINK, YELLOW, GREEN = (236, 120, 176), (240, 206, 60), (88, 184, 110)


def default_parts(object_id: str) -> list[tuple]:
    """pib's own objects (config/objects.yaml) as the pictures show them."""
    e = 0.073
    if object_id == "foam_dice":
        return (die(e, PINK, (-0.085, 0.0, 0), 12) + die(e, YELLOW, (0.0, 0.0, 0), -8)
                + die(e, GREEN, (0.085, 0.0, 0), 25))
    if object_id == "cube_45":
        c = 0.045
        return (box((c, c, c), (214, 58, 52), (-0.055, 0, 0), 10) + box((c, c, c), (70, 170, 90), (0, 0, 0), -6)
                + box((c, c, c), (60, 110, 210), (0.055, 0, 0), 18))
    if object_id == "block_3":
        return box((0.03, 0.03, 0.03), (70, 170, 90), yaw=15)
    if object_id == "ball_5":
        return sphere(0.05, (240, 140, 40))
    if object_id == "can":
        return cylinder(0.066, 0.11, (170, 176, 184))
    if object_id == "bottle":
        return bottle(0.06, 0.15, (60, 150, 90))
    if object_id == "mug":
        return cup(0.07, 0.12, (236, 236, 232), handle=True)
    if object_id == "cup":
        return cup(0.066, 0.16, (220, 90, 70))
    if object_id == "jug":
        return cup(0.064, 0.16, (70, 120, 200), handle=True)
    if object_id == "glass":
        return cup(0.09, 0.085, (170, 214, 230), wall=0.003)
    if object_id == "tumbler":
        return cup(0.064, 0.12, (170, 214, 230), wall=0.003)
    raise KeyError(object_id)


def make_defaults(out_dir: Path, ids: list[str]) -> list[Path]:
    """Write <id>.png for pib's own objects (run when objects.yaml gets a new one; the files are shipped)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for oid in ids:
        f = out_dir / f"{oid}.png"
        f.write_bytes(render(_mesh_parts(default_parts(oid))))
        out.append(f)
    return out


def mesh_picture(vertices: np.ndarray, faces: np.ndarray, rgb=None) -> bytes:
    """An uploaded model's picture (table axes, z up)."""
    return render([(vertices, faces, tuple(rgb) if rgb else (150, 170, 200))])


if __name__ == "__main__":      # python -m skill_lab.object_pictures: (re)make the pictures of pib's own objects
    from .config import settings
    s = settings()
    ids = [str(d["id"]) for d in (s.objects or {}).get("defaults") or []]
    for f in make_defaults(s.config_dir / "object_pictures", ids):
        print(f)

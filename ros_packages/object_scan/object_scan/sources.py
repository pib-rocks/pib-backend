"""Where the frames come from. Each source's read() gives a Frame or None.

DepthAiSource     the OAK-D Lite on this computer's USB (the laptop demo), DepthAI v3 as in sim/tools/oak_real
RosCameraSource   pib's camera node (the one process that owns the OAK on pib), through its existing services:
                  get_camera_image, get_depth_frame and get_scene (for the intrinsics). No second OAK owner.
SyntheticSource   a rendered table and object, turned by script (tests and a dry run without a camera)
"""

from __future__ import annotations

import base64
import json
import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import Intrinsics


@dataclass
class Frame:
    bgr: np.ndarray
    depth_mm: np.ndarray        # uint16, aligned to bgr, 0 = no depth
    K: Intrinsics
    t: float


def intrinsics_from_hfov(width: int, height: int, hfov_deg: float) -> Intrinsics:
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return Intrinsics(f, f, width / 2, height / 2, width, height)


# ---- the laptop: OAK-D Lite over USB --------------------------------------------------------------------
class DepthAiSource:
    def __init__(self, size=(640, 480), fps: float = 10.0, extended: bool = True):
        self.size, self.fps, self.extended = tuple(size), float(fps), extended
        self.pipeline = None

    def start(self) -> dict:
        import depthai as dai
        from datetime import timedelta
        p = dai.Pipeline()
        dev = p.getDefaultDevice()
        cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        rgb = cam.requestOutput(self.size, dai.ImgFrame.Type.BGR888i, fps=self.fps, enableUndistortion=True)
        lo = left.requestOutput(self.size, fps=self.fps)
        ro = right.requestOutput(self.size, fps=self.fps)
        st = p.create(dai.node.StereoDepth)
        st.setExtendedDisparity(bool(self.extended))   # MinZ about 20 cm instead of 35
        st.setLeftRightCheck(True)
        st.setSubpixel(True)
        lo.link(st.left)
        ro.link(st.right)
        if dev.getPlatform() == dai.Platform.RVC4:
            align = p.create(dai.node.ImageAlign)
            st.depth.link(align.input)
            rgb.link(align.inputAlignTo)
            depth_out = align.outputAligned
        else:                                        # RVC2 (OAK-D Lite): StereoDepth aligns to CAM_A itself
            rgb.link(st.inputAlignTo)
            depth_out = st.depth
        sync = p.create(dai.node.Sync)
        sync.setSyncThreshold(timedelta(seconds=1 / (2 * self.fps)))
        rgb.link(sync.inputs["rgb"])
        depth_out.link(sync.inputs["depth"])
        self.queue = sync.out.createOutputQueue(maxSize=4, blocking=False)
        self.pipeline = p
        p.start()
        calib = dev.readCalibration()
        M = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, self.size[0], self.size[1]))
        self.K = Intrinsics(float(M[0, 0]), float(M[1, 1]), float(M[0, 2]), float(M[1, 2]), *self.size)
        return {"source": "depthai", "device": dev.getDeviceName(), "intrinsics": self.K.as_dict()}

    def read(self) -> Frame | None:
        msg = self.queue.tryGet() if self.pipeline else None
        if msg is None:
            return None
        bgr = msg["rgb"].getCvFrame()
        depth = msg["depth"].getFrame()
        if depth.shape[:2] != bgr.shape[:2]:
            depth = cv2.resize(depth, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        return Frame(bgr, depth.astype(np.uint16), self.K, time.time())

    def stop(self) -> None:
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except Exception:
                pass


# ---- pib: the camera node's services ------------------------------------------------------------------
class RosCameraSource:
    """Asks pib's camera node for a frame. Runs in the ROS node's thread (rclpy futures)."""

    def __init__(self, node, cfg: dict):
        from datatypes.srv import GetCameraImage, GetDepthFrame
        from std_srvs.srv import Trigger
        self.node, self.cfg = node, cfg
        names = cfg.get("services", {})
        self.c_image = node.create_client(GetCameraImage, names.get("image", "get_camera_image"))
        self.c_depth = node.create_client(GetDepthFrame, names.get("depth", "get_depth_frame"))
        self.c_scene = node.create_client(Trigger, names.get("scene", "get_scene"))
        self._types = (GetCameraImage, GetDepthFrame, Trigger)
        self.K: Intrinsics | None = None
        self.warnings: list[str] = []

    def _call(self, client, req, timeout: float):
        import rclpy
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def start(self) -> dict:
        return {"source": "ros", "services": [self.c_image.srv_name, self.c_depth.srv_name, self.c_scene.srv_name]}

    def _intrinsics(self, width: int, height: int) -> Intrinsics:
        if self.K is not None and (self.K.width, self.K.height) == (width, height):
            return self.K
        res = self._call(self.c_scene, self._types[2].Request(), self.cfg.get("timeout_s", 2.0))
        intr = None
        if res is not None and res.success:
            try:
                intr = json.loads(res.message).get("intrinsics")
            except Exception:
                intr = None
        if intr:
            self.K = Intrinsics(float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]),
                                width, height)
        else:
            self.K = intrinsics_from_hfov(width, height, self.cfg.get("fallback_hfov_deg", 69.0))
            self.warnings.append("camera node gave no intrinsics; using the OAK-D Lite's nominal field of view")
        return self.K

    def read(self) -> Frame | None:
        timeout = self.cfg.get("timeout_s", 2.0)
        img = self._call(self.c_image, self._types[0].Request(), timeout)
        dep = self._call(self.c_depth, self._types[1].Request(), timeout)
        if img is None or dep is None or not img.image_base64 or not dep.depth_base64:
            return None
        bgr = cv2.imdecode(np.frombuffer(base64.b64decode(img.image_base64), np.uint8), cv2.IMREAD_COLOR)
        depth = np.frombuffer(base64.b64decode(dep.depth_base64), np.uint16).reshape(dep.height, dep.width)
        if bgr is None:
            return None
        if depth.shape != bgr.shape[:2]:
            if "depth size differs" not in " ".join(self.warnings):
                self.warnings.append(f"depth size differs from the image ({depth.shape[1]}x{depth.shape[0]} vs "
                                     f"{bgr.shape[1]}x{bgr.shape[0]}): resized; check the depth alignment")
            depth = cv2.resize(depth, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        return Frame(bgr, depth, self._intrinsics(bgr.shape[1], bgr.shape[0]), time.time())

    def stop(self) -> None:
        pass


# ---- a rendered scene ---------------------------------------------------------------------------------
class FrameClock:
    """A clock that moves one frame per tick(). A rendered scene and the guide that share it play the same scan
    on a slow machine as on a fast one, only slower: with the wall clock the scene ran on while a slow machine
    was still working on a frame, the object never looked still, and the scan never ended."""

    def __init__(self, period: float):
        self.period, self.t = float(period), 0.0

    def tick(self) -> None:
        self.t += self.period

    def __call__(self) -> float:
        return self.t


class SyntheticSource:
    """A camera above a table looking down at an object, rendered by ray casting. The object follows a script
    of (seconds, x, y, yaw_deg, present) keyframes, so a test can play the whole guided scan."""

    def __init__(self, shape="box", size=(0.045, 0.045, 0.045), colour_bgr=(40, 40, 200), cam_height=0.45,
                 tilt_deg=50.0, script=None, noise_mm=1.5, size_px=(640, 480), hfov_deg=69.0, seed=0, clock=None,
                 hand=True):
        self.shape, self.size, self.colour = shape, np.array(size, float), np.array(colour_bgr, float)
        self.K = intrinsics_from_hfov(size_px[0], size_px[1], hfov_deg)
        self.noise_mm, self.rng = noise_mm, np.random.default_rng(seed)
        self.script = script or [(0.0, 0.0, 0.0, 0.0, False)]
        self.clock = clock or time.monotonic
        self.hand = hand
        self.t0 = None
        t = math.radians(tilt_deg)                     # camera pitched down by the tilt, at cam_height
        # camera axes in table coordinates (table: x forward, y left, z up)
        fwd = np.array([math.cos(t), 0.0, -math.sin(t)])
        right = np.array([0.0, -1.0, 0.0])
        down = np.cross(fwd, right)
        self.Rc = np.stack([right, down, fwd], axis=1)   # camera -> table
        self.cpos = np.array([0.0, 0.0, cam_height])
        self.look = cam_height / math.tan(t)             # where the optical axis meets the table
        h, w = size_px[1], size_px[0]
        rows, cols = np.mgrid[0:h, 0:w]
        dirs = np.stack([(cols - self.K.cx) / self.K.fx, (rows - self.K.cy) / self.K.fy, np.ones((h, w))], -1)
        self.rays_cam = dirs.reshape(-1, 3)
        self.rays = self.rays_cam @ self.Rc.T            # in table coordinates, z component of camera axis = 1

    def start(self) -> dict:
        self.t0 = self.clock()
        return {"source": "synthetic", "shape": self.shape, "size_m": self.size.tolist(),
                "intrinsics": self.K.as_dict()}

    def pose(self, t: float):
        """(x, y, yaw, present, hand): a hand is in the picture while the object moves between keyframes."""
        s = self.script
        if t <= s[0][0]:
            k = s[0]
            return k[1], k[2], k[3], k[4], False
        for a, b in zip(s, s[1:]):
            if a[0] <= t <= b[0]:
                u = (t - a[0]) / max(b[0] - a[0], 1e-9)
                if not (a[4] and b[4]):
                    k = a if u < 0.5 else b
                    return k[1], k[2], k[3], k[4], False
                moving = any(abs(b[i] - a[i]) > 1e-9 for i in (1, 2, 3))
                return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * (b[3] - a[3]), True,
                        moving and self.hand)
        k = s[-1]
        return k[1], k[2], k[3], k[4], False

    def render(self, x: float, y: float, yaw_deg: float, present: bool, hand: bool = False) -> Frame:
        o, D = self.cpos, self.rays
        n = len(D)
        t_hit = np.full(n, np.inf)
        normal = np.zeros((n, 3))
        tz = np.where(D[:, 2] < -1e-9, -o[2] / np.where(D[:, 2] == 0, -1, D[:, 2]), np.inf)   # table z = 0
        t_hit = np.where(tz > 0, tz, np.inf)
        normal[:] = [0, 0, 1]
        is_obj = np.zeros(n, bool)
        if present:
            cx, cy = self.look + x, y
            a = math.radians(yaw_deg)
            Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
            oo = (o - [cx, cy, 0]) @ Rz           # object frame: z up from the table, yaw about z
            dd = D @ Rz
            if self.shape == "box":
                half = self.size / 2
                lo, hi = np.array([-half[0], -half[1], 0.0]), np.array([half[0], half[1], self.size[2]])
                with np.errstate(divide="ignore", invalid="ignore"):
                    t1, t2 = (lo - oo) / dd, (hi - oo) / dd
                tmin = np.nanmax(np.minimum(t1, t2), axis=1)
                tmax = np.nanmin(np.maximum(t1, t2), axis=1)
                hit = (tmax >= tmin) & (tmin > 0)
                axis = np.argmax(np.minimum(t1, t2), axis=1)
                nl = np.zeros((n, 3))
                nl[np.arange(n), axis] = -np.sign(dd[np.arange(n), axis])
            else:                                  # upright cylinder: size = (diameter, -, height)
                r, hgt = self.size[0] / 2, self.size[2]
                A = dd[:, 0] ** 2 + dd[:, 1] ** 2
                B = 2 * (oo[0] * dd[:, 0] + oo[1] * dd[:, 1])
                C = oo[0] ** 2 + oo[1] ** 2 - r * r
                disc = B * B - 4 * A * C
                with np.errstate(invalid="ignore", divide="ignore"):
                    ts = (-B - np.sqrt(disc)) / (2 * A)
                zs = oo[2] + ts * dd[:, 2]
                side = (disc >= 0) & (ts > 0) & (zs >= 0) & (zs <= hgt)
                with np.errstate(invalid="ignore", divide="ignore"):
                    tt = (hgt - oo[2]) / dd[:, 2]
                px, py = oo[0] + tt * dd[:, 0], oo[1] + tt * dd[:, 1]
                top = (tt > 0) & (px ** 2 + py ** 2 <= r * r)
                tmin = np.where(top & (~side | (tt < ts)), tt, np.where(side, ts, np.inf))
                hit = np.isfinite(tmin)
                nl = np.zeros((n, 3))
                use_top = top & (tmin == tt)
                nl[use_top] = [0, 0, 1]
                sp = oo + ts[:, None] * dd
                nl[~use_top] = np.column_stack([sp[~use_top, 0], sp[~use_top, 1], np.zeros((~use_top).sum())]) / r
            closer = hit & (tmin < t_hit)
            t_hit = np.where(closer, tmin, t_hit)
            normal[closer] = nl[closer] @ Rz.T
            is_obj = closer
            if hand:                                   # fingers over the object, the hand towards the right
                hc = np.array([cx, cy - 0.05, self.size[2] + 0.03])
                hl, hh = hc - [0.035, 0.07, 0.012], hc + [0.035, 0.07, 0.012]
                with np.errstate(divide="ignore", invalid="ignore"):
                    u1, u2 = (hl - o) / D, (hh - o) / D
                hmin = np.nanmax(np.minimum(u1, u2), axis=1)
                hmax = np.nanmin(np.maximum(u1, u2), axis=1)
                hhit = (hmax >= hmin) & (hmin > 0) & (hmin < t_hit)
                t_hit = np.where(hhit, hmin, t_hit)
                normal[hhit] = [0, 0, 1]
                is_obj = is_obj & ~hhit
                self._hand = hhit
        h, w = self.K.height, self.K.width
        z = t_hit * 1.0                               # rays have unit z in the camera frame: t is the z-depth
        depth = z * 1000.0 + self.rng.normal(0, self.noise_mm, n) * (z / 0.5) ** 2
        depth = np.where(np.isfinite(t_hit), depth, 0)
        light = np.array([-0.3, 0.2, 0.93])
        shade = np.clip(normal @ light, 0.15, 1.0)
        table = np.array([110, 150, 185.0])           # BGR wood
        col = np.where(is_obj[:, None], self.colour * shade[:, None], table * (0.85 + 0.15 * shade[:, None]))
        if present and hand:
            col = np.where(self._hand[:, None], np.array([120, 150, 205.0]) * shade[:, None], col)
        col += self.rng.normal(0, 3, col.shape)
        bgr = np.clip(col, 0, 255).astype(np.uint8).reshape(h, w, 3)
        return Frame(bgr, np.clip(depth, 0, 65535).astype(np.uint16).reshape(h, w), self.K, time.time())

    def read(self) -> Frame | None:
        if self.t0 is None:
            self.start()
        return self.render(*self.pose(self.clock() - self.t0))

    def stop(self) -> None:
        pass

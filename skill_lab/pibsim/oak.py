"""Simulated OAK-D Lite in pib's head, following DepthAI's SpatialLocationCalculator.

What the real pipeline does, and what is simulated here:
  1. a detector puts a bounding box on the object (here: the box around the cube pixels the camera can actually see,
     found by ray casting, with jitter, size error and misses; no box when the hand hides most of the cube);
  2. the box is shrunk around its centre (bounding-box scale factor) to keep table pixels out of the ROI;
  3. stereo depth inside the ROI: true depth -> disparity d = f*B/z, plus matching noise (larger on plain-coloured
     surfaces, the Lite has no IR dot projector), subpixel quantisation, holes, the disparity search range
     (minimum depth), depth thresholds;
  4. the calculator takes the MEDIAN of the valid depths and back-projects the ROI centre through the intrinsics,
     so it measures a point on the visible surface (front/top face), not the cube's centre;
  5. the result reaches the host after a latency and is turned into robot coordinates with the camera pose the robot
     *believes* (head servo readings + CAD mount), while the true pose also has the head servos' calibration offsets
     and a camera mounting/calibration error.
The policy only ever sees this estimate (and how old it is), never the simulator's cube position."""
import math

import numpy as np
import mujoco

HEAD_BODY = "a81_motor_shaft"
MOUNT = np.array([0.04, -0.0471, -0.0012])      # lens centre in the head frame, from the CAD camera meshes
# camera optical frame in the head frame: x right, y down, z forward (the lenses face the head's -y)
R_HEAD_CAM = np.column_stack([[-1.0, 0, 0], [0, 0, -1.0], [0, -1.0, 0]])
HEAD_TURN, HEAD_TILT = math.radians(25.0), math.radians(40.0)   # keeps cube area and pads in view (0.37-0.59 m)

# nominal OAK-D Lite + DepthAI values (see NUMBERS in the run notes for sources); per-episode draws in sample_params
W, H = 640, 480
HFOV = math.radians(73.0)
F = (W / 2) / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
BASELINE = 0.075


def _worst():
    from .realism import CORNER
    return CORNER          # the worst corner (PIB_WORST=1) or the v2 worst corner (4)


def sample_params(rng):
    """Per-episode draw of everything that differs between two real setups/days. Sources: OAK-D Lite spec sheet
    (640x480 OV7251 pair, HFOV 73 deg, 75 mm baseline, no IR projector), Luxonis docs (<2 % depth error below 3 m on a
    textured target = about 1 px of disparity at 0.7 m; 3-bit subpixel in the default preset; ~35 cm minimum depth
    without extended disparity; detector pipelines 118-155 ms end to end at 10-15 fps), DepthAI source (MEDIAN,
    box-centre back-projection)."""
    return dict(
        sigma_pix=float(rng.uniform(0.25, 0.5)),          # px, per-pixel matching noise on textured surfaces
        sigma_common=float(rng.uniform(0.15, 0.4)),       # px, noise shared by a whole ROI in one frame (7x7 windows
                                                          # and the 7x7 median make neighbouring errors correlated)
        plain_factor=float(rng.uniform(1.5, 2.5)),        # noise multiplier on the plain-coloured cube faces
        hole_plain=float(rng.uniform(0.3, 0.7)),          # invalid depth pixels on flat cube faces (passive stereo)
        hole_other=float(rng.uniform(0.0, 0.05)),
        depth_scale=float(rng.uniform(-0.015, 0.015)),    # systematic depth error of this unit / calibration
        subpixel_bits=3,
        max_disp=190.0 if rng.uniform() < 0.5 else 95.0,  # extended disparity on/off (min depth ~0.17 m / ~0.34 m)
        bbox_sigma_px=float(rng.uniform(1.0, 3.0)),       # detector box centre jitter per frame
        bbox_bias_px=rng.normal(0, 1.5, 2),               # detector box offset of this model/scene (and RGB-depth alignment)
        bbox_scale_sigma=float(rng.uniform(0.02, 0.06)),  # detector box size error
        miss_prob=float(rng.uniform(0.0, 0.05)),
        min_visible=0.35,                                 # share of the cube that must be visible for a detection
        roi_scale=0.5,                                    # DepthAI bounding-box scale factor (examples use 0.5)
        fps_ticks=int(rng.choice([4, 5])),                # detector at 12.5 or 10 fps (50 Hz control)
        latency_ticks=int(rng.integers(6, 9)),            # 120-160 ms from exposure to the host
        f_err=float(rng.normal(0, 0.004)),                # intrinsics calibration: focal length, principal point
        c_err=rng.normal(0, 2.0, 2),
        cam_rot_sd=math.radians(float(rng.uniform(0.2, 0.6))),     # mounting/calibration error of the camera
        cam_trans_sd=float(rng.uniform(0.001, 0.004)),
        head_offset_sd=math.radians(0.3),                 # STS3215 head servos: calibration offset
    )


def sample_params_worst(rng):
    """The same draws (same random stream), then every quality parameter at the bad end of its range: noisiest
    matching, most holes, no extended disparity, largest box jitter and size error, most misses, 10 fps, 160 ms,
    the largest camera mounting errors. Calibration errors stay random draws (from their widest spread)."""
    p = _sample_params_measured(rng)
    p.update(sigma_pix=0.5, sigma_common=0.4, plain_factor=2.5, hole_plain=0.7, hole_other=0.05,
             depth_scale=0.015 * (1.0 if p["depth_scale"] >= 0 else -1.0), max_disp=95.0, bbox_sigma_px=3.0,
             bbox_scale_sigma=0.06, miss_prob=0.05, fps_ticks=5, latency_ticks=8,
             cam_rot_sd=math.radians(0.6), cam_trans_sd=0.004, worst=True)
    return p


_sample_params_measured = sample_params


def sample_params(rng):            # noqa: F811  (worst case by default for this run; PIB_WORST=0 for the measured ranges)
    return sample_params_worst(rng) if _worst() else _sample_params_measured(rng)


def _rotvec(v):
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


class OakDLite:
    def __init__(self, sim, rng, params=None, targets=(), turn=None, tilt=None):
        self.sim, self.rng = sim, rng
        self.turn = HEAD_TURN if turn is None else turn          # head angles the robot commands (and believes)
        self.tilt = HEAD_TILT if tilt is None else tilt
        self.p = params or sample_params(rng)
        m = sim.m
        self.head = m.body(HEAD_BODY).id
        self.dR = _rotvec(rng.normal(0, self.p["cam_rot_sd"], 3))          # true mount = nominal * error
        self.dt = rng.normal(0, self.p["cam_trans_sd"], 3)
        self.head_off = rng.normal(0, self.p["head_offset_sd"], 2)
        from .realism import FEETECH_V2, FEETECH_V2_WORST, ONLY, V2_RANGE, V2_WORST
        if self.p.get("worst"):     # head servos (STS3215) at the worst calibration offset, like the arms
            mag = FEETECH_V2_WORST["offset_abs"] if ONLY == "head" else 0.9   # stage 2 sensitivity: head alone at v2
            self.head_off = math.radians(mag) * np.where(self.head_off >= 0, 1.0, -1.0)
        if V2_WORST:                # servo model v2: as the arms, 3 deg with the sign drawn above
            self.head_off = math.radians(FEETECH_V2_WORST["offset_abs"]) * np.where(self.head_off >= 0, 1.0, -1.0)
        elif V2_RANGE:              # magnitude uniform 0-3 deg, the sign drawn above
            self.head_off = (np.radians(rng.uniform(*FEETECH_V2["offset_abs"], 2))
                             * np.where(self.head_off >= 0, 1.0, -1.0))
        self.ft = F * (1 + self.p["f_err"])                                 # true intrinsics
        self.cxt, self.cyt = CX + self.p["c_err"][0], CY + self.p["c_err"][1]
        self.geoms = {}
        for name in targets:
            b = m.body(name).id
            self.geoms[name] = set(range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]))
        self.half = {}
        for name in targets:
            g = min(self.geoms[name])
            sz = m.geom_size[g].copy()
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:      # cup, coaster: radius, radius, half-height
                sz = np.array([sz[0], sz[0], sz[1]])
            self.half[name] = sz
        self.queue = []          # (deliver_tick, capture_tick, name, estimate or None)
        self.latest = {}         # name -> (capture_tick, estimate)
        self.tick = 0
        self.watch = None        # the object(s) measured every frame (the policy's target, hand markers)
        if not hasattr(sim, "cam_trace"):  # every result delivered in a recorded run, for the replay (shared by the
            sim.cam_trace = []             # cameras of one twin: the drinks chain makes one per stage)

    # ---------------------------------------------------------------- poses
    def aim_head(self):
        """Point the head at the table: commanded angles are what the robot believes; the servo goes to the
        commanded angle plus its calibration offset."""
        sim = self.sim
        true = np.array([self.turn, self.tilt]) + self.head_off
        sim.d.ctrl[sim.act["turn_head_motor"]], sim.d.ctrl[sim.act["tilt_forward_motor"]] = true
        sim.d.qpos[sim.qadr["gearing_rotation__new_body_"]] = true[0]
        sim.d.qpos[sim.qadr["nodding_rotation"]] = true[1]
        mujoco.mj_forward(sim.m, sim.d)
        self.believed = self._believed_pose()

    def _true_pose(self):
        d = self.sim.d
        Rh, ph = d.xmat[self.head].reshape(3, 3), d.xpos[self.head]
        Rc = Rh @ (self.dR @ R_HEAD_CAM)
        pc = ph + Rh @ (MOUNT + self.dt)
        return pc, Rc

    def _believed_pose(self):
        """Forward kinematics of the head with the commanded (= read) head angles and the CAD mount."""
        sim = self.sim
        m, d = sim.m, sim.d
        q = d.qpos.copy()
        a1, a2 = sim.qadr["gearing_rotation__new_body_"], sim.qadr["nodding_rotation"]
        keep = q[a1], q[a2]
        d.qpos[a1], d.qpos[a2] = self.turn, self.tilt
        mujoco.mj_kinematics(m, d)
        Rh, ph = d.xmat[self.head].reshape(3, 3).copy(), d.xpos[self.head].copy()
        d.qpos[a1], d.qpos[a2] = keep
        mujoco.mj_kinematics(m, d)
        return ph + Rh @ MOUNT, Rh @ R_HEAD_CAM

    # ---------------------------------------------------------------- one frame
    def _rays(self, pc, Rc, uv):
        """Cast rays through pixel coordinates uv (N, 2); returns geom ids and z-depths (camera optical axis)."""
        m, d = self.sim.m, self.sim.d
        n = len(uv)
        dirs_c = np.column_stack([(uv[:, 0] - self.cxt) / self.ft, (uv[:, 1] - self.cyt) / self.ft, np.ones(n)])
        dirs_c /= np.linalg.norm(dirs_c, axis=1, keepdims=True)
        dirs = (Rc @ dirs_c.T).T
        geomid = np.zeros(n, np.int32)
        dist = np.zeros(n)
        mujoco.mj_multiRay(m, d, pc, dirs.flatten(), None, 1, self.head, geomid, dist, None, n, 3.0)
        return geomid, dist * dirs_c[:, 2]

    def measure(self, name):
        """One spatial-location result for object `name` (robot coordinates) or None (missed / no valid depth)."""
        p, rng = self.p, self.rng
        pc, Rc = self._true_pose()
        d = self.sim.d
        b = self.sim.m.body(name).id
        R, c = d.xmat[b].reshape(3, 3), d.xpos[b]
        hs = self.half[name]
        ov = getattr(self, "box_override", {}).get(name)
        if ov is not None:                                # a body made of many geoms: its outer box
            c, hs = c + R @ ov[0], ov[1]
        corners = np.array([c + R @ (hs * np.array(s)) for s in
                            [(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]])
        cam = (Rc.T @ (corners - pc).T).T
        if (cam[:, 2] < 0.05).any():
            return None
        u, v = self.ft * cam[:, 0] / cam[:, 2] + self.cxt, self.ft * cam[:, 1] / cam[:, 2] + self.cyt
        u0, u1, v0, v1 = u.min(), u.max(), v.min(), v.max()
        if u1 < 0 or v1 < 0 or u0 >= W or v0 >= H:
            return None
        # detector: which part of the cube is visible (8 x 8 probe rays over its projected box)
        gu, gv = np.meshgrid(np.linspace(u0, u1, 8), np.linspace(v0, v1, 8))
        probe = np.column_stack([gu.ravel(), gv.ravel()])
        gid, _ = self._rays(pc, Rc, probe)
        hit = np.isin(gid, list(self.geoms[name]))
        fill = getattr(self, "fill", {}).get(name, 0.75)  # silhouette fill of the box: 0.75 a cube's (a ball's ~0.3)
        if hit.mean() < p["min_visible"] * fill or rng.uniform() < p["miss_prob"]:
            return None
        vis = probe[hit]
        bu0, bu1 = vis[:, 0].min() - (u1 - u0) / 16, vis[:, 0].max() + (u1 - u0) / 16
        bv0, bv1 = vis[:, 1].min() - (v1 - v0) / 16, vis[:, 1].max() + (v1 - v0) / 16
        cu = (bu0 + bu1) / 2 + p["bbox_bias_px"][0] + rng.normal(0, p["bbox_sigma_px"])
        cv = (bv0 + bv1) / 2 + p["bbox_bias_px"][1] + rng.normal(0, p["bbox_sigma_px"])
        bw = (bu1 - bu0) * (1 + rng.normal(0, p["bbox_scale_sigma"]))
        bh = (bv1 - bv0) * (1 + rng.normal(0, p["bbox_scale_sigma"]))
        # ROI = box scaled around its centre; depth pixels on a 10 x 10 grid with sub-pixel jitter (edge mixing)
        ru, rv = np.meshgrid(np.linspace(-0.5, 0.5, 10), np.linspace(-0.5, 0.5, 10))
        roi = np.column_stack([cu + ru.ravel() * bw * p["roi_scale"], cv + rv.ravel() * bh * p["roi_scale"]])
        roi += rng.normal(0, 0.7, roi.shape)
        gid, z = self._rays(pc, Rc, roi)
        ok = (gid >= 0) & (z > 0)
        plain = np.isin(gid, [g for s in self.geoms.values() for g in s])
        disp = np.where(ok, self.ft * BASELINE / np.maximum(z, 1e-6), 0.0)
        sig = p["sigma_pix"] * np.where(plain, p["plain_factor"], 1.0)
        disp = disp + rng.normal(0, 1, disp.shape) * sig + rng.normal(0, p["sigma_common"])
        q = 2 ** p["subpixel_bits"]
        disp = np.round(disp * q) / q
        hole = rng.uniform(size=disp.shape) < np.where(plain, p["hole_plain"], p["hole_other"])
        valid = ok & ~hole & (disp > 0.5) & (disp <= p["max_disp"])
        zz = F * BASELINE / np.where(valid, disp, 1.0) * (1 + p["depth_scale"])
        valid &= (zz > 0.1) & (zz < 5.0)                  # depth thresholds 100-5000 mm (Luxonis examples)
        if valid.sum() < 3:
            return None
        Z = float(np.median(zz[valid]))                   # calculation algorithm: MEDIAN
        self.last_box = (cu, cv, bw, bh, roi, valid)      # for drawing the detection (debug views)
        Xc, Yc = (cu - CX) * Z / F, (cv - CY) * Z / F
        pb, Rb = self.believed
        return pb + Rb @ np.array([Xc, Yc, Z])

    # ---------------------------------------------------------------- per control tick
    def step(self):
        """Call once per 50 Hz control tick: frames every fps_ticks, results arrive after the latency."""
        self.tick += 1
        watch = self.watch if isinstance(self.watch, (list, tuple)) else ([self.watch] if self.watch else [])
        if watch and self.tick % self.p["fps_ticks"] == 0:
            for name in watch:                # one frame, one spatial-location result per detected object
                est = self.measure(name)
                self.queue.append((self.tick + self.p["latency_ticks"], self.tick, name, est))
        while self.queue and self.queue[0][0] <= self.tick:
            _, cap, name, est = self.queue.pop(0)
            if est is not None:
                self.latest[name] = (cap, est)
                self._trace(name, est)

    def look(self, names, frames=5):
        """Planner snapshot with the arm out of the way: median of a few frames per object (None if never seen)."""
        out = {}
        for n in names:
            ests = [e for e in (self.measure(n) for _ in range(frames)) if e is not None]
            out[n] = np.median(np.array(ests), axis=0) if ests else None
            if ests:
                self.latest[n] = (self.tick, out[n])
                self._trace(n, out[n])
        return out

    def _trace(self, name, est):
        """(sim time, object, estimate) of a result the robot got, kept only while the run is recorded."""
        if getattr(self.sim, "record", False):
            self.sim.cam_trace.append((float(self.sim.t), name, np.array(est, float)))

    def estimate(self, name):
        """(estimate xyz, age in seconds, valid flag) as the policy sees it."""
        if name not in self.latest:
            return np.zeros(3), 1.0, 0.0
        cap, est = self.latest[name]
        return est, min(1.0, (self.tick - cap) * self.sim.dt_ctrl), 1.0

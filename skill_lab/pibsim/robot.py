"""Physics-level control of the simulated pib: motor-named position actuators, IK-planned arm moves,
hand open/close, and recording of the trajectory for playback/video."""
import json
import os

import mujoco
import numpy as np

from .ik import ARM, ArmIK
from .scene import CUP_H, ROOT_Z, TABLE_Z

RIGHT_ARM_MOTORS = ["shoulder_vertical_right", "shoulder_horizontal_right", "upper_arm_right_rotation",
                    "elbow_right", "lower_arm_right_rotation", "wrist_right"]
LEFT_ARM_MOTORS = ["shoulder_vertical_left", "shoulder_horizontal_left", "upper_arm_left_rotation",
                   "elbow_left", "lower_arm_left_rotation", "wrist_left"]
FINGERS_R = ["index_right_stretch", "middle_right_stretch", "ring_right_stretch", "pinky_right_stretch"]
THUMB_R = ("thumb_right_opposition", "thumb_right_stretch")

# hand postures in CAD joint radians (knuckle; followers are coupled)
# The thumb grips with the fingers: it rests a quarter opposed (clear of the rim on the approach), and on closing
# it contracts its opposition fully (2.09 rad) and flexes onto the cup's near wall after the fingers have wrapped
# the far side. On a 14 cm cup the thumb's base sits at the rim and the contracted thumb tips the cup over, so
# the cup is now 16 cm tall (expert 12/12, tilt no worse than without the thumb; tools/thumb study in the notes).
HAND_OPEN = {"fingers": 0.0, "thumb_opp": 0.5, "thumb_str": 0.0}
HAND_CLOSED = {"fingers": -1.30, "thumb_opp": 2.0944, "thumb_str": -0.5}
FINGER_SPAN = (0.0, 0.7)    # fingers close over this part of the hand command
THUMB_SPAN = (0.45, 1.0)    # then the thumb
# Pinch grip for small objects (cubes) with the palm down: the thumb is pre-opposed a third of the way and, on
# closing, its stretch joint swings the tip toward the wrist side of the object while the index and middle tips curl
# onto the far side, so thumb and fingertips squeeze the object along the finger direction. In the palm frame the
# held object's centre sits at PINCH_CENTER (tools/hand FK table in the notes).
PINCH_OPEN = {"fingers": 0.0, "thumb_opp": 0.85, "thumb_str": 0.0}     # thumb tip ~6 cm below the palm, clear of the table
PINCH_CLOSED = {"fingers": -1.0, "thumb_opp": 1.0, "thumb_str": -0.75}
PINCH_FINGER_SPAN, PINCH_THUMB_SPAN = (0.0, 0.8), (0.25, 1.0)
PINCH_CENTER = np.array([0.020, -0.060, 0.087])
TUCK = -1.45      # finger tucked into the palm (two-hand transfer: keeps the fingers that do not hold the cube apart)

UP = np.array([0.0, 0.0, 1.0])
PALM_MEDIAL = np.array([1.0, 0.0, 0.0])  # right palm faces the robot's left (+x) for a side grasp


def yaw_normal(th):
    return np.array([np.cos(th), np.sin(th), 0.0])


def grasp_axes(normal=PALM_MEDIAL):
    return [(0, UP, 1.0), (-2, normal / np.linalg.norm(normal), 1.0)]  # thumb up, palm -> normal


class Pib:
    def __init__(self, xml, record_fps=30):
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        self.ik = ArmIK(self.m, "right", "grasp_right")
        self.ikl = ArmIK(self.m, "left", "grasp_left")
        self.act = {self.m.actuator(i).name: i for i in range(self.m.nu)}
        self.qadr = {self.m.joint(i).name: self.m.joint(i).qposadr[0] for i in range(self.m.njnt)}
        self.dt_ctrl = 0.02
        self.nsub = int(round(self.dt_ctrl / self.m.opt.timestep))
        self.record_every = max(1, int(round(1.0 / record_fps / self.m.opt.timestep)))
        self.frames, self.events, self.log = [], [], []
        self.t = 0.0
        self.nstep = 0
        self.hand_state = 0.0
        self.q_arm = np.zeros(6)
        self.yaw = 0.0
        self.ticks = None  # set to [] to log (obs, action) pairs
        self.action_noise = None
        self.on_tick = None   # optional callback after every control tick (live viewer sync)
        self.record = True
        # servo speed limits (rad/s, model/servos.json from the motor table): a commanded target moves at most
        # speed * dt per tick, as a Feetech servo runs to a far goal at its no-load speed
        sp = os.path.join(os.path.dirname(os.path.abspath(xml)), "servos.json")
        self.servos = json.load(open(sp)) if os.path.exists(sp) else {}
        self.servo_speed = (np.array([self.servos[mo]["speed"] for mo in RIGHT_ARM_MOTORS])
                            if all(mo in self.servos for mo in RIGHT_ARM_MOTORS) else None)
        self.q_cmd_prev = None
        self.grip = "power"   # hand schedule: "power" (cup, jug), "pinch" (cubes) or "point" (Jenga)
        self.imp = None       # servo imperfections (servo_profiles.apply_profile), off = ideal servos
        self.vib = None       # servo shake (realism.setup_vibration, servo model v2), off = no shake
        self.on_substep = None  # optional callback after every physics step (tools/bench_servo.py logs at 250 Hz)
        self.profile = "advanced"

    # ---------- low level ----------
    def cup_pos(self):
        return self.d.xpos[self.m.body("cup").id].copy()

    def set_cup(self, xy, yaw=0.0):
        a = self.qadr["cup_free"]
        half_h = self.m.geom_size[self.m.geom("cup_col").id][1]
        self.d.qpos[a:a + 3] = [xy[0], xy[1], TABLE_Z + half_h + 0.001]
        self.d.qpos[a + 3:a + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        self.d.qvel[self.m.joint("cup_free").dofadr[0]:self.m.joint("cup_free").dofadr[0] + 6] = 0

    def _hand_targets(self, s):
        if getattr(self, "grip", "power") == "point":
            # index stays straight; the other fingers curl and the thumb tucks in as s goes 0 -> 1
            tg = {f: (0.0 if f == FINGERS_R[0] else -1.30 * s) for f in FINGERS_R}
            tg[THUMB_R[0]] = 0.5 + s * (2.0944 - 0.5)
            tg[THUMB_R[1]] = -0.5 * s
            return tg
        pinch = getattr(self, "grip", "power") in ("pinch", "pinch_tuck", "pinch_tuck3")
        o, c = (PINCH_OPEN, PINCH_CLOSED) if pinch else (HAND_OPEN, HAND_CLOSED)
        fs, ts = (PINCH_FINGER_SPAN, PINCH_THUMB_SPAN) if pinch else (FINGER_SPAN, THUMB_SPAN)
        ramp = lambda span: min(1.0, max(0.0, (s - span[0]) / (span[1] - span[0])))
        sf, st = ramp(fs), ramp(ts)
        tg = {f: o["fingers"] + sf * (c["fingers"] - o["fingers"]) for f in FINGERS_R}
        tg[THUMB_R[0]] = o["thumb_opp"] + st * (c["thumb_opp"] - o["thumb_opp"])
        tg[THUMB_R[1]] = o["thumb_str"] + st * (c["thumb_str"] - o["thumb_str"])
        g = getattr(self, "grip", "power")
        if g in ("pinch_tuck", "pinch_tuck3"):       # hand-over grip: the fingers not holding the cube fold away
            for f in (FINGERS_R[2:] if g == "pinch_tuck" else FINGERS_R[1:]):
                tg[f] = TUCK
        return tg

    def set_arm_ctrl(self, q, side="right"):
        for mot, v in zip(RIGHT_ARM_MOTORS if side == "right" else LEFT_ARM_MOTORS, q):
            self.d.ctrl[self.act[mot]] = v

    def set_hand_ctrl(self, s):
        for mot, v in self._hand_targets(s).items():
            self.d.ctrl[self.act[mot]] = v

    def teleport(self, q_right, hand=0.0, q_left=None, q_head=(0.0, 0.0)):
        """Set joint positions directly (initial state) and matching actuator targets."""
        for n, v in zip(ARM["right"], q_right):
            self.d.qpos[self.qadr[n]] = v
        if q_left is not None:
            for n, v in zip(ARM["left"], q_left):
                self.d.qpos[self.qadr[n]] = v
            self.set_arm_ctrl(q_left, "left")
        for mot, v in self._hand_targets(hand).items():
            jn = self.m.joint(self.m.actuator_trnid[self.act[mot], 0]).name
            self.d.qpos[self.qadr[jn]] = v
        # couplings: set followers equal to their knuckle
        for e in range(self.m.neq):
            j1, j2 = self.m.eq_obj1id[e], self.m.eq_obj2id[e]
            self.d.qpos[self.m.jnt_qposadr[j1]] = self.m.eq_data[e, 1] * self.d.qpos[self.m.jnt_qposadr[j2]]
        self.d.ctrl[self.act["turn_head_motor"]], self.d.ctrl[self.act["tilt_forward_motor"]] = q_head
        self.d.qpos[self.qadr["gearing_rotation__new_body_"]] = q_head[0]
        self.d.qpos[self.qadr["nodding_rotation"]] = q_head[1]
        self.set_arm_ctrl(q_right)
        self.set_hand_ctrl(hand)
        self.q_arm, self.hand_state = np.array(q_right, float), hand
        self.q_cmd_prev = np.array(q_right, float)
        self.reset_imperfections(q_right)
        mujoco.mj_forward(self.m, self.d)

    def step(self, n_ctrl=1, record=True):
        for _ in range(n_ctrl):
            vib = self.vib
            if vib is not None:                  # servo shake: added to the targets in every physics step
                if vib["w"] is None:             # frequencies: x each loop's natural frequency, fixed now
                    kp = self.m.actuator_gainprm[vib["act"], 0]
                    wn = np.sqrt(np.maximum(kp, 1e-9) / np.maximum(self._mass_diag(vib["dof"]), 1e-9))
                    vib["w"] = np.clip(vib["wx"] * wn, 2 * np.pi * 3.0, 2 * np.pi * 20.0)
                base = self.d.ctrl[vib["act"]].copy()
                amp = vib["amp"] * self._vib_gain()
            for k in range(self.nsub):
                if vib is not None:
                    self.d.ctrl[vib["act"]] = base + amp * np.sin(vib["w"] * self.t + vib["ph"])
                mujoco.mj_step(self.m, self.d)
                self.nstep += 1
                self.t += self.m.opt.timestep
                if record and self.record and self.nstep % self.record_every == 0:
                    self.frames.append((self.t, self.d.qpos.copy()))
                if self.on_substep is not None:
                    self.on_substep()
            if vib is not None:
                self.d.ctrl[vib["act"]] = base       # the commanded targets, as the controllers set them

    def _vib_gain(self):
        """Target shake per joint shake for each shaking servo: 1 / |response| of its position loop at the shake
        frequency, kp / (kp - M w^2 + i (kv + damping) w), with M the joint's own inertia at this pose (mass-matrix
        diagonal, incl. armature). Clipped to 0.25-4: a heavy joint shaken far above its loop's bandwidth moves less
        than drawn instead of drawing an unphysical torque."""
        m, d, vib = self.m, self.d, self.vib
        kp = m.actuator_gainprm[vib["act"], 0]
        kv = -m.actuator_biasprm[vib["act"], 2] + m.dof_damping[vib["dof"]]
        M = self._mass_diag(vib["dof"])
        w = vib["w"]
        g = np.abs(kp - M * w * w + 1j * kv * w) / np.maximum(kp, 1e-9)
        return np.clip(g, 0.25, 4.0)

    def _mass_diag(self, dofs):
        """Diagonal of the joint-space inertia matrix for these dofs (MuJoCo versions with d.qM, and newer ones
        without it: M times unit vectors)."""
        m, d = self.m, self.d
        if hasattr(d, "qM"):
            return d.qM[m.dof_Madr[dofs]]
        e, r = np.zeros(m.nv), np.zeros(m.nv)
        out = np.empty(len(dofs))
        for k, i in enumerate(dofs):
            e[i] = 1.0
            mujoco.mj_mulM(m, d, r, e)
            out[k] = r[i]
            e[i] = 0.0
        return out

    # ---------- skills ----------
    def solve(self, pos, normal=PALM_MEDIAL, q0=None, restarts=0):
        q, ok, ep, er = self.ik.solve(np.asarray(pos, float), grasp_axes(normal),
                                      q0=self.q_arm if q0 is None else q0, qbase=self.d.qpos.copy(),
                                      restarts=restarts, iters=120)
        return q, ok, ep, er

    def move_to(self, pos, duration, yaw=None, label=None, axes=None):
        """Straight-line move of the grasp site (and palm-yaw interpolation), re-solving IK at every
        control tick with a warm start. yaw = palm-normal heading in the table plane (0 = +x). axes: the hand's
        orientation as IK axis targets instead (pibsim.pour_cam.teacher's upright fix on placing)."""
        start, _ = self.ik.fk(self.q_arm, self.d.qpos.copy())
        yaw0 = self.yaw
        yaw1 = yaw0 if yaw is None else yaw
        n = max(1, int(round(duration / self.dt_ctrl)))
        worst = 0.0
        if label:
            self.events.append((self.t, label))
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)  # smoothstep
            th = yaw0 + s * (yaw1 - yaw0)
            if axes is None:
                q, ok, ep, er = self.solve(start + s * (np.asarray(pos) - start), normal=yaw_normal(th))
            else:
                q, ok, ep, er = self.ik.solve(start + s * (np.asarray(pos) - start), axes, q0=self.q_arm,
                                              qbase=self.d.qpos.copy(), restarts=0, iters=120)
            worst = max(worst, ep)
            self._tick(q, self.hand_state)
        self.yaw = yaw1
        return worst

    def _tick(self, q_arm, hand):
        """One 50 Hz control tick: log (observation, action) for imitation learning, apply, step.
        If action_noise is set, the *executed* arm target is perturbed while the clean expert target is
        logged as the label (DART-style noise injection: the data then shows how to recover)."""
        if self.ticks is not None:
            self.ticks.append(self.observe() + [np.array(q_arm, float), float(hand)])
        self.q_arm = np.array(q_arm, float)
        self.hand_state = hand
        q_exec = self.q_arm if self.action_noise is None else self.q_arm + self.action_noise()
        if self.servo_speed is not None and self.q_cmd_prev is not None:
            step = self.servo_speed * self.dt_ctrl
            q_exec = self.q_cmd_prev + np.clip(q_exec - self.q_cmd_prev, -step, step)
        self.q_cmd_prev = np.array(q_exec, float)
        if self.imp is not None:
            q_exec = self._imperfect(q_exec)
        self.set_arm_ctrl(q_exec)
        self.set_hand_ctrl(hand)
        self.step()
        if self.on_tick is not None:
            self.on_tick()

    def reset_imperfections(self, q):
        if self.imp is None:
            return
        q = np.array(q, float)
        self.imp["goal"] = q.copy()
        self.imp["play"] = q.copy()
        self.imp["queue"] = [q.copy() for _ in range(self.imp["delay"])]

    def _imperfect(self, q):
        """What a real servo does with a commanded target: its calibration offset, its resolution, a deadband
        (the goal only changes once the command moved by more than it), gear backlash (a play band the output only
        follows when pushed past it) and one bus tick of latency."""
        imp = self.imp
        u = np.asarray(q, float) + imp["offset"]
        if imp.get("write_drop", 0.0) > 0 and getattr(self, "read_rng", None) is not None \
                and self.read_rng.uniform() < imp["write_drop"]:
            u = imp["goal"]                      # a lost instruction packet: the servo keeps its previous goal
        qz = imp["quant"]
        u = np.where(qz > 0, np.round(u / np.where(qz > 0, qz, 1.0)) * qz, u)
        g = np.where(np.abs(u - imp["goal"]) > imp["deadband"], u, imp["goal"])
        imp["goal"] = g
        y = np.clip(imp["play"], g - imp["backlash"], g + imp["backlash"])
        imp["play"] = y
        imp["queue"].append(y.copy())
        return imp["queue"].pop(0)

    def q_read(self):
        """Right-arm joint angles as pib's software reads them. Ideal servos: the true angles. With the servo model
        on, an encoder servo (Feetech, Robstride) reports in its own calibrated frame (true angle minus its
        calibration offset), and a PWM servo has no feedback at all, so the last command is all there is."""
        qa = np.array([self.d.qpos[self.qadr[n]] for n in ARM["right"]])
        if self.imp is None:
            return qa
        return np.where(self.imp.get("pwm", np.zeros(6, bool)), self.q_arm, qa - self.imp["offset"])

    def observe(self):
        """Low-dimensional observation a perception stack would give: arm joints (as read), hand command,
        cup position and upright-ness (z component of its axis)."""
        qa = self.q_read()
        cb = self.m.body("cup").id
        cup = self.d.xpos[cb].copy()
        cup_up = self.d.xmat[cb].reshape(3, 3)[:, 2].copy()
        return [qa, np.array([self.hand_state]), cup, cup_up]

    def hand_to(self, s_target, duration, label=None):
        if label:
            self.events.append((self.t, label))
        n = max(1, int(round(duration / self.dt_ctrl)))
        s0 = self.hand_state
        for i in range(1, n + 1):
            self._tick(self.q_arm, s0 + (s_target - s0) * i / n)

    def hold(self, duration, label=None):
        if label:
            self.events.append((self.t, label))
        for _ in range(max(1, int(round(duration / self.dt_ctrl)))):
            self._tick(self.q_arm, self.hand_state)

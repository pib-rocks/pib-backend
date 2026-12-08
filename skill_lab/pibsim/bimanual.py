"""Both arms and both hands of pib at 50 Hz, for the two-hand cube transfer (ACT's "Transfer Cube", Zhao et al. 2023).

Pib (robot.py) drives the right arm and hand; this adds the left arm and hand with the same servo model: the left arm
of pib advanced has the same motors as the right (ST3200 / STS3095 / STS3095 / ST3200 / STS3215 / STS3215), the same
measured Feetech flaws (pibsim.realism) drawn independently, and P-only gravity sag. Joints are read the way the
servos report them. The left hand uses the same pinch schedule as the right; its thumb-opposition joint turns the
other way (range -2.09..0), so that one value is mirrored.

The transfer scene lets the two arms collide with each other (in the other scenes robot hulls only touch the table
and the objects), keeps them clear of the torso as before, and lets both hands touch the cube and the table."""
import math
import os

import mujoco
import numpy as np

from .ik import ARM
from .robot import (LEFT_ARM_MOTORS, PINCH_CLOSED, PINCH_FINGER_SPAN, PINCH_OPEN, PINCH_THUMB_SPAN,
                    RIGHT_ARM_MOTORS)

FINGERS_L = ["index_left_stretch", "middle_left_stretch", "ring_left_stretch", "pinky_left_stretch"]
THUMB_L = ("thumb_left_opposition", "thumb_left_stretch")


def subtree(m, root):
    out = []
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == root:
                out.append(b)
                break
            x = m.body_parentid[x]
    return out


def arm_bodies(m, side):
    return subtree(m, int(m.jnt_bodyid[m.joint(ARM[side][0]).id]))


def set_collision_bits(m):
    """Right arm (2, 4), left arm (4, 2): the two arms collide with each other but not with themselves; the rest of
    the robot (8, 0) touches nothing; table, floor and objects (1, 7) touch both arms."""
    right, left = set(arm_bodies(m, "right")), set(arm_bodies(m, "left"))
    for g in range(m.ngeom):
        ct, ca = int(m.geom_contype[g]), int(m.geom_conaffinity[g])
        if ct == 0 and ca == 0:
            continue
        b = int(m.geom_bodyid[g])
        if b in right:
            m.geom_contype[g], m.geom_conaffinity[g] = 2, 4
        elif b in left:
            m.geom_contype[g], m.geom_conaffinity[g] = 4, 2
        elif ct == 2 and ca == 0:
            m.geom_contype[g], m.geom_conaffinity[g] = 8, 0
        else:
            m.geom_conaffinity[g] = ca | 7


def left_hand_targets(s, tuck=0):
    """tuck = number of fingers folded away from the little finger (2: ring and little, 3: also the middle)."""
    from .robot import TUCK
    ramp = lambda span: min(1.0, max(0.0, (s - span[0]) / (span[1] - span[0])))
    sf, st = ramp(PINCH_FINGER_SPAN), ramp(PINCH_THUMB_SPAN)
    o, c = PINCH_OPEN, PINCH_CLOSED
    tg = {f: o["fingers"] + sf * (c["fingers"] - o["fingers"]) for f in FINGERS_L}
    tg[THUMB_L[0]] = -(o["thumb_opp"] + st * (c["thumb_opp"] - o["thumb_opp"]))
    tg[THUMB_L[1]] = o["thumb_str"] + st * (c["thumb_str"] - o["thumb_str"])
    for f in FINGERS_L[4 - tuck:]:
        tg[f] = TUCK
    return tg


def _kp_ff_scale():
    """Stiffness the scripts' gravity feed-forward assumes, as a share of the datasheet value (worst case: 0.6)."""
    from .realism import KP_ASSUMED
    return KP_ASSUMED


class Bimanual:
    """Left-arm state next to Pib's right arm. tick(q_r, h_r, q_l, h_l) is one 50 Hz control tick of both arms."""

    def __init__(self, sim):
        self.sim = sim
        m = sim.m
        self.qadr_l = [sim.qadr[n] for n in ARM["left"]]
        self.lo_l, self.hi_l = sim.ikl.lo, sim.ikl.hi
        self.q_l = np.zeros(6)
        self.hand_l = 0.0
        self.q_cmd_prev_l = None
        self.imp_l = None
        self.speed_l = sim.servo_speed.copy() if sim.servo_speed is not None else None
        self.action_noise_l = None
        self.read_drop_l, self._last_read_l = 0.0, None
        self.tuck_l = 0
        self._hand_l_jn = {mo: m.joint(m.actuator_trnid[sim.act[mo], 0]).name for mo in FINGERS_L + list(THUMB_L)}

    # ------------------------------------------------------------------ setup
    def apply_measured_left(self, rng):
        """Same motors and flaws as the right arm (pibsim.realism: worst case by default), drawn independently;
        P-only sag."""
        from .realism import draw_offsets, draw_write_drop, flaws
        F = flaws()
        from .servo_profiles import JOINTS, KP_MAX, MOTORS, PROFILES, SAT_RAD
        sim, m = self.sim, self.sim.m
        if not hasattr(sim, "_act0_l"):
            sim._act0_l = {mo: (m.actuator_gainprm[sim.act[mo], 0], m.actuator_biasprm[sim.act[mo], 2]) for mo in LEFT_ARM_MOTORS}
        speeds = []
        for j, mo in zip(JOINTS, LEFT_ARM_MOTORS):
            spec = MOTORS[PROFILES["advanced"][j]]
            a = sim.act[mo]
            kp0, kv0 = sim._act0_l[mo]
            kp = min(KP_MAX, spec["stall"] / SAT_RAD) * float(rng.uniform(*F["kp"]))
            m.actuator_gainprm[a, 0] = kp
            m.actuator_biasprm[a, 1] = -kp
            m.actuator_biasprm[a, 2] = kv0 * math.sqrt(kp / kp0)
            m.actuator_forcerange[a] = [-spec["stall"], spec["stall"]]
            m.jnt_actfrcrange[m.actuator_trnid[a, 0]] = [-spec["stall"], spec["stall"]]
            speeds.append(spec["speed"])
        self.speed_l = np.array(speeds) * rng.uniform(*F["speed"], 6)
        quant = np.array([math.radians(360 / 4096)] * 6)
        self.imp_l = dict(backlash=np.radians(rng.uniform(*F["backlash_half"], 6)),
                          deadband=np.radians(rng.uniform(*F["deadband"], 6)), quant=quant,
                          offset=draw_offsets(rng, 6),
                          delay=int(rng.integers(F["delay"][0], F["delay"][1] + 1)),
                          write_drop=draw_write_drop(F, rng))
        m.body_gravcomp[arm_bodies(m, "left")] = 0.0
        self.read_drop_l = float(rng.uniform(*F["read_drop"]))
        self.read_rng = rng
        self._last_read_l = None
        from .realism import FEETECH_V2_WORST, ONLY, V2, draw_damping
        if V2:                   # servo model v2: damping per joint (the older modes draw nothing more)
            damp = draw_damping(rng, 6)
            for mo, f in zip(LEFT_ARM_MOTORS, damp):
                m.actuator_biasprm[sim.act[mo], 2] *= f
            self.imp_l["damping"] = damp
        elif ONLY == "damping":  # stage 2 sensitivity (PIB_WORST=5): the v2 worst damping, nothing drawn
            damp = np.full(6, FEETECH_V2_WORST["damping"][0])
            for mo, f in zip(LEFT_ARM_MOTORS, damp):
                m.actuator_biasprm[sim.act[mo], 2] *= f
            self.imp_l["damping"] = damp

    def teleport_left(self, q_l, hand=0.0):
        sim = self.sim
        for a, v in zip(self.qadr_l, q_l):
            sim.d.qpos[a] = v
        for mo, v in left_hand_targets(hand, self.tuck_l).items():
            sim.d.qpos[sim.qadr[self._hand_l_jn[mo]]] = v
            sim.d.ctrl[sim.act[mo]] = v
        m = sim.m
        for e in range(m.neq):
            j1, j2 = m.eq_obj1id[e], m.eq_obj2id[e]
            sim.d.qpos[m.jnt_qposadr[j1]] = m.eq_data[e, 1] * sim.d.qpos[m.jnt_qposadr[j2]]
        sim.set_arm_ctrl(q_l, "left")
        self.q_l, self.hand_l = np.array(q_l, float), hand
        self.q_cmd_prev_l = np.array(q_l, float)
        self.reset_imperfections_left(q_l)
        mujoco.mj_forward(sim.m, sim.d)

    def reset_imperfections_left(self, q):
        if self.imp_l is None:
            return
        q = np.array(q, float)
        self.imp_l["goal"], self.imp_l["play"] = q.copy(), q.copy()
        self.imp_l["queue"] = [q.copy() for _ in range(self.imp_l["delay"])]

    # ------------------------------------------------------------------ running
    def _imperfect_left(self, q):
        imp = self.imp_l
        u = np.asarray(q, float) + imp["offset"]
        if imp.get("write_drop", 0.0) > 0 and self.read_rng is not None and self.read_rng.uniform() < imp["write_drop"]:
            u = imp["goal"]                      # a lost instruction packet: the servo keeps its previous goal
        u = np.round(u / imp["quant"]) * imp["quant"]
        g = np.where(np.abs(u - imp["goal"]) > imp["deadband"], u, imp["goal"])
        imp["goal"] = g
        y = np.clip(imp["play"], g - imp["backlash"], g + imp["backlash"])
        imp["play"] = y
        imp["queue"].append(y.copy())
        return imp["queue"].pop(0)

    def tick(self, q_r, h_r, q_l, h_l):
        """Left arm and hand commands are applied, then Pib's right-arm tick steps the physics (and on_tick)."""
        sim = self.sim
        self.q_l, self.hand_l = np.array(q_l, float), float(h_l)
        q_exec = self.q_l if self.action_noise_l is None else self.q_l + self.action_noise_l()
        if self.speed_l is not None and self.q_cmd_prev_l is not None:
            step = self.speed_l * sim.dt_ctrl
            q_exec = self.q_cmd_prev_l + np.clip(q_exec - self.q_cmd_prev_l, -step, step)
        self.q_cmd_prev_l = np.array(q_exec, float)
        if self.imp_l is not None:
            q_exec = self._imperfect_left(q_exec)
        sim.set_arm_ctrl(q_exec, "left")
        for mo, v in left_hand_targets(self.hand_l, self.tuck_l).items():
            sim.d.ctrl[sim.act[mo]] = v
        sim._tick(q_r, h_r)

    def gravity_ff_left(self, q):
        """Left-arm command that cancels the P-only servos' gravity sag at pose q: q + gravity torque / nominal
        stiffness (CAD masses, datasheet stiffness; the per-unit stiffness spread is not known to the controller)."""
        from .servo_profiles import JOINTS, KP_MAX, MOTORS, PROFILES, SAT_RAD
        sim, m = self.sim, self.sim.m
        if not hasattr(self, "_ffd"):
            self._ffd = mujoco.MjData(m)
            self._ff_dofs = np.array([m.joint(n).dofadr[0] for n in ARM["left"]])
            self._kp_nom = np.array([min(KP_MAX, MOTORS[PROFILES["advanced"][j]]["stall"] / SAT_RAD) for j in JOINTS]) * _kp_ff_scale()
        d2 = self._ffd
        d2.qpos[:] = sim.d.qpos
        d2.qpos[self.qadr_l] = q
        d2.qvel[:] = 0.0
        mujoco.mj_kinematics(m, d2)
        mujoco.mj_comPos(m, d2)
        mujoco.mj_rne(m, d2, 0, d2.qfrc_bias)
        return np.asarray(q, float) + d2.qfrc_bias[self._ff_dofs] / self._kp_nom

    def gravity_ff_right(self, q):
        """Same feed-forward for the right arm (Pib's own arm)."""
        from .servo_profiles import JOINTS, KP_MAX, MOTORS, PROFILES, SAT_RAD
        sim, m = self.sim, self.sim.m
        if not hasattr(self, "_ffd_r"):
            self._ffd_r = mujoco.MjData(m)
            self._ff_dofs_r = np.array([m.joint(n).dofadr[0] for n in ARM["right"]])
            self._qadr_r = [sim.qadr[n] for n in ARM["right"]]
            self._kp_nom_r = np.array([min(KP_MAX, MOTORS[PROFILES["advanced"][j]]["stall"] / SAT_RAD) for j in JOINTS]) * _kp_ff_scale()
        d2 = self._ffd_r
        d2.qpos[:] = sim.d.qpos
        d2.qpos[self._qadr_r] = q
        d2.qvel[:] = 0.0
        mujoco.mj_kinematics(m, d2)
        mujoco.mj_comPos(m, d2)
        mujoco.mj_rne(m, d2, 0, d2.qfrc_bias)
        return np.asarray(q, float) + d2.qfrc_bias[self._ff_dofs_r] / self._kp_nom_r

    def q_read_left(self):
        qa = np.array([self.sim.d.qpos[a] for a in self.qadr_l])
        q = qa if self.imp_l is None else qa - self.imp_l["offset"]
        if self._last_read_l is not None and self.read_drop_l > 0 and self.read_rng.uniform() < self.read_drop_l:
            return self._last_read_l.copy()
        self._last_read_l = q.copy()
        return q

    def hold(self, T):
        sim = self.sim
        for _ in range(max(1, int(round(T / sim.dt_ctrl)))):
            self.tick(sim.q_arm, sim.hand_state, self.q_l, self.hand_l)

    def play(self, qs_r, qs_l, times, h_r=None, h_l=None):
        """Joint-space keyframe playback of both arms (eased cubic over the whole sequence, as pour.play_keyframes).
        h_r / h_l: (start, end) hand commands ramped over the motion, or None to keep them."""
        sim = self.sim
        qs_r = [np.asarray(q, float) for q in qs_r]
        qs_l = [np.asarray(q, float) for q in qs_l]
        T = np.concatenate([[0.0], np.cumsum(times)])
        n = max(1, int(round(T[-1] / sim.dt_ctrl)))
        hr0, hl0 = sim.hand_state, self.hand_l
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            tt = u * T[-1]
            k = min(len(times) - 1, int(np.searchsorted(T, tt, side="right") - 1))
            a = (tt - T[k]) / max(1e-9, T[k + 1] - T[k])
            hr = hr0 if h_r is None else h_r[0] + (h_r[1] - h_r[0]) * i / n
            hl = hl0 if h_l is None else h_l[0] + (h_l[1] - h_l[0]) * i / n
            self.tick(qs_r[k] + a * (qs_r[k + 1] - qs_r[k]), hr, qs_l[k] + a * (qs_l[k + 1] - qs_l[k]), hl)

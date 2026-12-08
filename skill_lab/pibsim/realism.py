"""pib advanced's Feetech servos as people have measured them, for the camera-based sorting run.

Sources (collected 2026-11-04): Feetech/Waveshare product pages (12-bit magnetic encoder, 4096 steps; stall/rated
torque and no-load speed of STS3215, STS3095, ST3200), the STS memory table (dead-zone registers 26/27 default 1 step,
factory return delay 500 us), LeRobot (factory P=32 I=0 D=32, LeRobot writes P=16 "to avoid shakiness", 2 retries on
corrupted status packets), SO-ARM100 issue #134 (STS3215: ~1 deg free play against a <=0.5 deg spec, commands under
~10 steps did not move the arm, 20-30 counts = 1.8-2.6 deg of error with 1.5 kg on a 10 cm lever at 45 deg).
No torque-speed curves are published; a loaded servo being 0-25 % slower than its no-load speed is an assumption.

What this adds on top of servo_profiles' flaw model:
  * measured ranges for backlash, deadband, calibration offset, bus/ROS latency;
  * P-only position control: no integral term, so the arm sags under gravity by load / stiffness (the earlier model
    carried gravity perfectly inside the servo). Stiffness = stall / 0.1 rad reproduces the #134 sag for the STS3215;
    drawn 0.6-1.15 x per joint (P=16 to P=32);
  * occasional stale joint readings (a corrupted status packet: the previous value is returned).
The scripted teacher adds a gravity feed-forward computed with the nominal stiffness (a skilled teleoperator corrects
the droop by eye); the learned policy gets no such help and has to learn it from the demonstrations."""
import math
import os

import numpy as np

FEETECH_MEASURED = dict(
    backlash_half=(0.25, 0.6),   # deg, half of the 0.5-1.2 deg free play
    deadband=(0.1, 0.9),         # deg, 1 register step up to the ~10 steps that did not move the SO-100 arm
    offset_sd=0.3,               # deg, calibration offset per joint
    delay=(1, 2),                # ticks of 20 ms between a command and the servo acting on it (bus + ROS)
    kp=(0.6, 1.15),              # x nominal stiffness
    speed=(0.75, 1.0),           # x no-load speed
    read_drop=(0.0, 0.02),       # share of joint reads that repeat the previous value
)

# Worst case (Mazen, 2026-11-04 night: "expect that motors are acting in worst scenario"): every flaw fixed at the worst
# end of the measured ranges above, on both arms and the head. Calibration offsets at 3 standard deviations (0.9 deg)
# with a random sign per joint. Lost commands are an assumption (no measurement found): a corrupted instruction packet
# is as likely as a corrupted status packet, so the servo keeps its previous goal for that tick 2 % of the time.
FEETECH_WORST = dict(
    backlash_half=(0.6, 0.6),
    deadband=(0.9, 0.9),
    offset_abs=0.9,
    delay=(2, 2),
    kp=(0.6, 0.6),
    speed=(0.75, 0.75),
    read_drop=(0.02, 0.02),
    write_drop=0.02,
)
# Domain randomization (Mazen, 2026-11-05: "measured -> worst" for the drinks training): every flaw drawn per episode
# anywhere from the good end of the measured ranges up to the worst case (Tobin et al. 2017, Peng et al. 2018), so a
# network sees the whole span instead of over-correcting for the worst corner only (the worst-only networks did worse
# on better servos: sorting 78 % at the measured ranges against 97 % for the network trained there).
FEETECH_RANGE = dict(
    backlash_half=(0.25, 0.6),
    deadband=(0.1, 0.9),
    offset_abs=(0.0, 0.9),       # deg, magnitude uniform, random sign per joint
    delay=(1, 2),
    kp=(0.6, 1.15),
    speed=(0.75, 1.0),
    read_drop=(0.0, 0.02),
    write_drop=(0.0, 0.02),
)
# Servo model v2 (Mazen, 2026-11-08, from the servo documentation: "ranges for servo errors should be bigger except
# deadband and then training should be bigger to encompass the larger error range like calibration offset and there
# is vibrations; also no force feedback reliable, instead train in current read ranges"). Widened ranges, deadband
# unchanged. Basis per line in docs/pib-sim-demo.md "Next steps"; values marked "assumed" wait for the bench test
# (tools/bench_servo.py) on a real pib advanced.
#   offset: pib's calibration only centres each servo (2047) before it is built in (kb "Step 1b: Calibrate the motors
#           (Adv)"), so any assembly error stays in the joint's zero; 0-3 deg assumed (arms and the two head servos).
#   backlash: ~1 deg free play on new STS3215s (SO-ARM100 #134); Pollen's Microduck trains with +-1 deg (2 deg total).
#   delay, kp (P 16-32 plus supply voltage and temperature), speed, lost packets: assumed.
#   damping: x the nominal servo damping (D term), low = ringing after moves; assumed.
#   vibration: each servo shakes its joint by vib_amp deg (peak) with a random phase, in every 2 ms physics step
#           (Pib.step), at vib_freq_x times its own loop's natural frequency sqrt(kp / joint inertia) at the start of
#           the run (3-12 Hz for pib's arm and head servos in this model), kept within 3-20 Hz: a servo that hunts
#           around its goal oscillates near its own loop's frequency, where shaking costs little torque (drawn freely
#           in 4-15 Hz, a stiff shoulder shaking at 12 Hz needed ~3 N.m and +-3 A of current just to move its own
#           arm). LeRobot lowers the factory P = 32 to 16 "to avoid shakiness"; amplitudes and spread assumed.
#   current (Present Current, register 69: phase current in 6.5 mA steps, no direction bit in the memory table):
#           idle + datasheet A per N.m x scale x |servo torque| + noise (cur_noise register steps), see servo_current.
FEETECH_V2 = dict(
    backlash_half=(0.25, 1.0),   # deg, full play 0.5-2.0
    deadband=(0.1, 0.9),         # unchanged
    offset_abs=(0.0, 3.0),       # deg, magnitude uniform, random sign per joint
    delay=(1, 3),                # ticks of 20 ms: 20-60 ms
    kp=(0.45, 1.3),
    speed=(0.6, 1.0),
    read_drop=(0.0, 0.05),
    write_drop=(0.0, 0.05),
    damping=(0.5, 1.2),
    vib_amp=(0.0, 0.5),          # deg, each servo's own joint shake (peak)
    vib_freq_x=(0.7, 1.3),       # x the servo loop's natural frequency
    cur_scale=(0.6, 1.4),        # x datasheet amps per N.m, per servo
    cur_idle=(0.05, 0.2),        # A, per servo (STS3215 no-load running current 180 mA)
    cur_noise=(1.0, 4.0),        # register steps (6.5 mA) of noise per reading, per servo
)
# v2 worst corner: every flaw at the bad end of the v2 ranges (calibration offsets 3 deg with a random sign per joint;
# shake frequency, current scale and idle stay random draws: no end of those ranges is worse than the other).
FEETECH_V2_WORST = dict(
    backlash_half=(1.0, 1.0),
    deadband=(0.9, 0.9),
    offset_abs=3.0,
    delay=(3, 3),
    kp=(0.45, 0.45),
    speed=(0.6, 0.6),
    read_drop=(0.05, 0.05),
    write_drop=0.05,
    damping=(0.5, 0.5),
    vib_amp=(0.5, 0.5),
    vib_freq_x=(0.7, 1.3),
    cur_scale=(0.6, 1.4),
    cur_idle=(0.05, 0.2),
    cur_noise=(4.0, 4.0),
)
MODE = os.environ.get("PIB_WORST", "1")   # "1" worst corner, "0" measured ranges, "2" measured -> worst,
#                                           "3" v2 ranges (measured -> v2 worst), "4" v2 worst corner,
#                                           "5" the worst corner with one flaw (PIB_V2_ONLY) at its v2 worst
# Stage 2 sensitivity (PIB_WORST=5): everything as PIB_WORST=1 except the one flaw PIB_V2_ONLY names, at the v2 worst
# corner: offset (arm calibration offsets 3 deg), head (the two head servos' offsets 3 deg), backlash, delay, kp,
# speed, drops (lost reads and commands), damping, shake, effort (the current reading instead of the load). The extra
# v2 draws (shake frequency and phase) come from a side generator, so every other draw of the episode stays as at the
# worst corner and the runs pair setup by setup with PIB_WORST=1.
SENS = MODE == "5"
SENS_FLAWS = ("offset", "head", "backlash", "delay", "kp", "speed", "drops", "damping", "shake", "effort")
ONLY = os.environ.get("PIB_V2_ONLY", "") if SENS else ""
if SENS and ONLY not in SENS_FLAWS:
    raise ValueError(f"PIB_WORST=5 needs PIB_V2_ONLY in {SENS_FLAWS}, got {ONLY!r}")
WORST = MODE in ("1", "5")
RANGE = MODE == "2"
V2_RANGE = MODE == "3"
V2_WORST = MODE == "4"
V2 = V2_RANGE or V2_WORST
CORNER = WORST or V2_WORST                # every flaw fixed at a worst corner (the camera at its bad end too)
KP_ASSUMED = (FEETECH_V2_WORST["kp"][0] if (V2_WORST or ONLY == "kp") else FEETECH_WORST["kp"][0] if WORST
              else 0.85 if (RANGE or V2_RANGE) else 1.0)                 # what the scripts' feed-forward assumes
# effort input of the networks: "load" (Present Load, register 60: PWM duty, not a force) or "current" (Present
# Current, register 69); v2 modes default to the current, older modes keep the load their networks were trained on
EFFORT = os.environ.get("PIB_EFFORT", "current" if (V2 or ONLY == "effort") else "load")
_SENS_KEYS = dict(backlash=("backlash_half",), delay=("delay",), kp=("kp",), speed=("speed",),
                  drops=("read_drop", "write_drop"), damping=("damping",), shake=("vib_amp", "vib_freq_x"))
FEETECH_SENS = dict(FEETECH_WORST, damping=(1.0, 1.0), vib_amp=(0.0, 0.0), vib_freq_x=(1.0, 1.0))
for _k in _SENS_KEYS.get(ONLY, ()):
    FEETECH_SENS[_k] = FEETECH_V2_WORST[_k]


def _side_rng(rng):
    """A generator derived from rng's current state without drawing from it (stage 2 sensitivity runs)."""
    return np.random.default_rng(int(rng.bit_generator.state["state"]["state"]) % (2 ** 63) + 7)
# the servos that shake in the v2 modes besides both arms: the two head servos (the camera shakes with them)
HEAD_MOTORS = ("turn_head_motor", "tilt_forward_motor")


def flaws():
    if V2:
        return FEETECH_V2_WORST if V2_WORST else FEETECH_V2
    if SENS:
        return FEETECH_SENS
    return FEETECH_WORST if WORST else FEETECH_RANGE if RANGE else FEETECH_MEASURED


def draw_offsets(rng, n):
    """Calibration offsets (rad): worst case 0.9 deg with a random sign per joint; range: magnitude uniform 0-0.9 deg,
    random sign; v2: the same with 3 deg; else N(0, 0.3 deg)."""
    if WORST:
        mag = FEETECH_V2_WORST["offset_abs"] if ONLY == "offset" else FEETECH_WORST["offset_abs"]
        return np.radians(mag) * rng.choice([-1.0, 1.0], n)
    if RANGE:
        return np.radians(rng.uniform(*FEETECH_RANGE["offset_abs"], n)) * rng.choice([-1.0, 1.0], n)
    if V2_WORST:
        return np.radians(FEETECH_V2_WORST["offset_abs"]) * rng.choice([-1.0, 1.0], n)
    if V2_RANGE:
        return np.radians(rng.uniform(*FEETECH_V2["offset_abs"], n)) * rng.choice([-1.0, 1.0], n)
    return np.radians(rng.normal(0, FEETECH_MEASURED["offset_sd"], n))


def draw_damping(rng, n):
    """v2: damping factor per joint (x the nominal servo damping); 1 in the older modes (no draw)."""
    if not V2:
        return np.ones(n)
    return rng.uniform(*flaws()["damping"], n)


def setup_vibration(sim, rng):
    """v2: every arm and head servo shakes its joint by its own amplitude (vib_amp, deg peak) with a random phase, at
    vib_freq_x times its loop's natural frequency (fixed at the first physics step, by then the run's stiffness and
    pose are set; Pib.step). Pib.step adds the shake to the actuator targets in every physics step, scaled by the
    inverse of the servo loop's response at that frequency (servo stiffness and damping, the joint's inertia at the
    current pose), so the joint itself moves by about vib_amp; the joints also pass shake to each other through the
    arm's inertia (tools/bench_servo.py measures the result). Older modes: no shake."""
    from .robot import LEFT_ARM_MOTORS, RIGHT_ARM_MOTORS
    if not (V2 or ONLY == "shake"):
        sim.vib = None
        return None
    F = flaws()
    m = sim.m
    names = list(RIGHT_ARM_MOTORS) + list(LEFT_ARM_MOTORS) + list(HEAD_MOTORS)
    act = np.array([sim.act[n] for n in names])
    dof = np.array([m.jnt_dofadr[m.actuator_trnid[a, 0]] for a in act])
    n = len(act)
    sim.vib = dict(names=names, act=act, dof=dof, madr=np.array(m.dof_Madr[dof]),
                   amp=np.radians(rng.uniform(*F["vib_amp"], n)),
                   wx=rng.uniform(*F["vib_freq_x"], n), w=None,
                   ph=rng.uniform(0, 2 * math.pi, n))
    return sim.vib


def draw_write_drop(F, rng):
    wd = F.get("write_drop", 0.0)
    return float(rng.uniform(*wd)) if isinstance(wd, tuple) else wd


def apply_measured(sim, rng):
    """pib advanced motors with the measured flaw ranges (call before reset_sort / teleport)."""
    from .robot import RIGHT_ARM_MOTORS
    from .servo_profiles import JOINTS, KP_MAX, MOTORS, PROFILES, SAT_RAD, apply_profile
    from .ik import ARM
    apply_profile(sim, "advanced", rng=rng, imperfect=True)
    F, m, n = flaws(), sim.m, 6
    sim.imp["backlash"] = np.radians(rng.uniform(*F["backlash_half"], n))
    sim.imp["deadband"] = np.radians(rng.uniform(*F["deadband"], n))
    sim.imp["offset"] = draw_offsets(rng, n)
    sim.imp["delay"] = int(rng.integers(F["delay"][0], F["delay"][1] + 1))
    sim.imp["write_drop"] = draw_write_drop(F, rng)
    kp_nom = []
    for j, mo in zip(JOINTS, RIGHT_ARM_MOTORS):
        spec = MOTORS[PROFILES["advanced"][j]]
        a = sim.act[mo]
        kp0, kv0 = sim._act0[mo]
        k_nom = min(KP_MAX, spec["stall"] / SAT_RAD)
        kp = k_nom * float(rng.uniform(*F["kp"]))
        m.actuator_gainprm[a, 0] = kp
        m.actuator_biasprm[a, 1] = -kp
        m.actuator_biasprm[a, 2] = kv0 * math.sqrt(kp / kp0)
        kp_nom.append(k_nom)
    # stiffness the scripts' gravity feed-forward assumes: the datasheet value, or in the worst case the known worst
    # (0.6 x: every servo is fixed there, so a calibrated script knows it; the learned policy gets no feed-forward)
    sim.kp_nominal = np.array(kp_nom) * KP_ASSUMED
    sim.servo_speed = sim.servo_speed * rng.uniform(*F["speed"], n)
    # P-only servos: the right arm's weight is a load on its servos (no gravity compensation inside the joint)
    root = int(m.jnt_bodyid[m.joint(ARM["right"][0]).id])
    sub = [b for b in range(m.nbody) if _is_desc(m, b, root)]
    m.body_gravcomp[sub] = 0.0
    sim.read_drop = float(rng.uniform(*F["read_drop"]))
    sim.read_rng = rng
    sim._last_read = None
    if V2:                       # v2 only (the older modes draw nothing more, so their episodes stay as they were)
        damp = draw_damping(rng, n)
        for mo, f in zip(RIGHT_ARM_MOTORS, damp):
            m.actuator_biasprm[sim.act[mo], 2] *= f
        sim.imp["damping"] = damp
        setup_vibration(sim, rng)
    elif ONLY == "damping":      # stage 2 sensitivity: every joint at the v2 worst damping (fixed, nothing drawn)
        damp = np.full(n, FEETECH_V2_WORST["damping"][0])
        for mo, f in zip(RIGHT_ARM_MOTORS, damp):
            m.actuator_biasprm[sim.act[mo], 2] *= f
        sim.imp["damping"] = damp
        sim.vib = None
    elif ONLY == "shake":        # stage 2 sensitivity: the shake's frequencies and phases from a side generator
        setup_vibration(sim, _side_rng(rng))
    else:
        sim.vib = None
    sim.reset_imperfections(sim.q_arm)
    return sim


def _is_desc(m, b, root):
    while b > 0:
        if b == root:
            return True
        b = m.body_parentid[b]
    return False


def q_read_noisy(sim):
    """Joint read with occasional stale values (a dropped status packet repeats the last reading)."""
    q = sim.q_read()
    last = getattr(sim, "_last_read", None)
    if last is not None and getattr(sim, "read_drop", 0.0) > 0 and sim.read_rng.uniform() < sim.read_drop:
        return last.copy()
    sim._last_read = q.copy()
    return q


def add_gravity_feedforward(sim):
    """Wrap sim._tick so commanded arm targets get + gravity torque / nominal stiffness (the scripted teacher's droop
    correction). Wrap after any recorder, so the recorded action is the command actually sent."""
    import mujoco
    from .ik import ARM
    m = sim.m
    d2 = mujoco.MjData(m)
    dofs = np.array([m.joint(n).dofadr[0] for n in ARM["right"]])
    adr = [sim.qadr[n] for n in ARM["right"]]
    inner = sim._tick

    def tick(q_arm, hand):
        d2.qpos[:] = sim.d.qpos
        d2.qpos[adr] = q_arm
        d2.qvel[:] = 0.0
        mujoco.mj_kinematics(m, d2)
        mujoco.mj_comPos(m, d2)
        mujoco.mj_rne(m, d2, 0, d2.qfrc_bias)
        q = np.array(q_arm, float)
        inner(q + d2.qfrc_bias[dofs] / sim.kp_nominal, hand)
        sim.q_arm = q          # the planner keeps working with its own (uncorrected) targets
    sim._tick = tick
    return inner


# Servo load readings (Feetech "Present Load", register 60: the PWM duty the servo applies, -1000..1000 = -100..100 %).
# Modelled as the joint torque the servo applies over its stall torque, quantised to 0.1 %, with noise of 1.5 % of
# stall (one encoder step times the P gain: the duty jitters by about that much) and one bus tick late. The noise level
# is an estimate; the register exists on every STS/ST servo pib advanced uses.
LOAD_NOISE = 0.015


def servo_load(sim, motors=None):
    """Right-arm servos' load readings (fraction of stall torque) as pib's software would read them."""
    from .robot import RIGHT_ARM_MOTORS
    from .servo_profiles import JOINTS, MOTORS, PROFILES
    motors = RIGHT_ARM_MOTORS if motors is None else motors
    if not hasattr(sim, "_stall_r"):
        sim._stall_r = np.array([MOTORS[PROFILES["advanced"][j]]["stall"] for j in JOINTS])
        sim._load_rng = np.random.default_rng(int(getattr(sim, "load_seed", 0)))
        sim._load_last = np.zeros(len(motors))
    f = np.array([sim.d.actuator_force[sim.act[mo]] for mo in motors])
    now = np.clip(f / sim._stall_r, -1, 1) + sim._load_rng.normal(0, LOAD_NOISE, len(motors))
    now = np.round(now * 1000) / 1000
    out, sim._load_last = sim._load_last, now
    return out


# Servo current readings (Feetech "Present Current", register 69: the motor's phase current in 6.5 mA steps; the memory
# table lists no direction bit, so the magnitude). Servo model v2: idle current + datasheet amps per N.m x a per-servo
# scale x |the torque the servo applies| + noise, quantised to the register step, one bus tick late, a lost status
# packet repeats the previous value. Datasheets (12 V): STS3215 2.7 A stall, 180 mA no-load, 30 kg.cm, 1:345 gearing;
# STS3095 9.8 A stall, 95 kg.cm; ST3200 not published, assumed 9.8 A at its 200 kg.cm stall like the STS3095. With
# 1:345 gearing the gears' friction carries part of any load, so on the real servo the reading shows the motor's
# effort more than the weight in the hand: the per-servo scale and the noise are wide on purpose.
CURRENT_STEP = 0.0065
AMPS_PER_NM = dict(STS3215=(2.7 - 0.18) / (30 * 0.0980665), STS3095=9.8 / (95 * 0.0980665),
                   ST3200=9.8 / (200 * 0.0980665))


def current_reading(sim, key, motors, read_drop, seed_add):
    """One arm's current readings (A). Own random stream (from sim.load_seed), so turning the readings on or off
    changes no other draw of the episode."""
    st = sim.__dict__.setdefault("_cur", {})
    s = st.get(key)
    if s is None:
        from .servo_profiles import JOINTS, PROFILES
        F = (flaws() if V2 else FEETECH_V2_WORST if ONLY == "effort"   # the v2 current model also when an older
             else FEETECH_V2)                                           # mode asks for currents
        rng = np.random.default_rng(int(getattr(sim, "load_seed", 0)) + seed_add)
        n = len(motors)
        k = np.array([AMPS_PER_NM[PROFILES["advanced"][j]] for j in JOINTS])
        s = dict(rng=rng, act=np.array([sim.act[mo] for mo in motors]), k=k * rng.uniform(*F["cur_scale"], n),
                 idle=rng.uniform(*F["cur_idle"], n), noise=rng.uniform(*F["cur_noise"], n) * CURRENT_STEP, last=None)
        st[key] = s
    f = sim.d.actuator_force[s["act"]]
    now = s["idle"] + s["k"] * np.abs(f) + s["rng"].normal(0.0, 1.0, len(f)) * s["noise"]
    now = np.clip(np.round(now / CURRENT_STEP), 0, 2047) * CURRENT_STEP
    if s["last"] is None:                          # first reading of a run: no stale value yet
        s["last"] = now
    if read_drop > 0 and s["rng"].uniform() < read_drop:
        now = s["last"]                            # lost status packet: the software keeps the previous value
    out, s["last"] = s["last"], now
    return out


def servo_current(sim, motors=None):
    """Right-arm servos' current readings (A), as pib's software would read them."""
    from .robot import RIGHT_ARM_MOTORS
    return current_reading(sim, "r", RIGHT_ARM_MOTORS if motors is None else motors,
                           float(getattr(sim, "read_drop", 0.0)), 1000)


def reset_current(sim):
    """A fresh start for the readings (between the steps of a chain, as every demonstration starts)."""
    for s in getattr(sim, "_cur", {}).values():
        s["last"] = None


def servo_effort(sim):
    """The right arm's effort input of the networks: load (older modes) or current (v2), see EFFORT."""
    return servo_current(sim) if EFFORT == "current" else servo_load(sim)

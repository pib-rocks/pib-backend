"""Actuator profiles for the three pib versions, and the imperfections of cheap servos.

Each profile assigns a motor to every arm joint. A motor brings stall torque (force limit), its no-load speed (rate
limit) and a stiffness (kp = stall torque / 0.1 rad, capped for the stiff Robstride drives). The imperfection model
turns a commanded joint target into what the servo actually goes to:

    calibration offset -> resolution (quantisation) -> deadband -> gear backlash (play) -> bus latency

pib advanced: Feetech serial-bus servos (kb "Step 1b: Calibrate the motors (Adv)" motor-ID table)
pib edu:      PWM hobby servos (kb "Step 1c: Calibrate the motors (Edu)": 4 DS51150, 4 DS5180, MG996R; the elbow
              is a DS51150; the joint assignment of the others is inferred from the counts and torque needs)
pib pro:      Robstride QDD actuators (kb "pib pro prototype - actuator sizing"); wrist and hand keep the STS3215
Datasheet values; Robstride RS03/RS00 speeds are not published in the guide used and are assumed.
"""
import math

import numpy as np

KGCM = 0.0980665
RPM = 2 * math.pi / 60

MOTORS = {
    # Feetech serial-bus servos, 12 V, magnetic encoder on the output (4096 steps / turn)
    "ST3200": dict(stall=200 * KGCM, rated=66.7 * KGCM, speed=38 * RPM, kind="feetech"),
    "STS3095": dict(stall=95 * KGCM, rated=22.5 * KGCM, speed=31 * RPM, kind="feetech"),
    "STS3215": dict(stall=30 * KGCM, rated=10 * KGCM, speed=math.radians(60) / 0.222, kind="feetech"),
    # PWM hobby servos (potentiometer feedback inside the servo only)
    "DS51150": dict(stall=150 * KGCM, rated=50 * KGCM, speed=math.radians(60) / 0.24, kind="pwm"),   # 12 V
    "DS5180": dict(stall=80 * KGCM, rated=27 * KGCM, speed=math.radians(60) / 0.17, kind="pwm"),     # 7.4 V
    "MG996R": dict(stall=11 * KGCM, rated=3.5 * KGCM, speed=math.radians(60) / 0.17, kind="pwm"),    # 6 V
    # Robstride quasi-direct-drive actuators, 48 V, 14-bit dual encoders
    "RS04": dict(stall=120.0, rated=40.0, speed=200 * RPM, kind="qdd"),
    "RS03": dict(stall=60.0, rated=20.0, speed=180 * RPM, kind="qdd"),       # speed assumed
    "RS00": dict(stall=14.0, rated=5.0, speed=300 * RPM, kind="qdd"),        # speed assumed
}

JOINTS = ("shoulder_vertical", "shoulder_horizontal", "upper_arm", "elbow", "lower_arm", "wrist")
PROFILES = {
    "advanced": dict(zip(JOINTS, ("ST3200", "STS3095", "STS3095", "ST3200", "STS3215", "STS3215"))),
    "edu": dict(zip(JOINTS, ("DS51150", "DS5180", "DS5180", "DS51150", "MG996R", "MG996R"))),
    "pro": dict(zip(JOINTS, ("RS04", "RS04", "RS03", "RS03", "RS00", "STS3215"))),
}

# imperfections by motor kind (degrees, ticks of 20 ms): typical values, randomised per episode around these
IMPERFECTIONS = {
    "feetech": dict(backlash=0.25, deadband=0.09, quant=360 / 4096, delay=1, offset_sd=0.3, kp_spread=0.15),
    "pwm": dict(backlash=1.0, deadband=0.4, quant=0.1, delay=1, offset_sd=1.0, kp_spread=0.25),
    "qdd": dict(backlash=0.1, deadband=0.0, quant=360 / 16384, delay=1, offset_sd=0.05, kp_spread=0.05),
}
SAT_RAD = 0.1
KP_MAX = 400.0      # cap for the stiff QDD drives (a stiffer simulated PD only adds integrator stiffness)


def motor_table(profile):
    return {j: dict(motor=m, **MOTORS[m]) for j, m in PROFILES[profile].items()}


def apply_profile(sim, profile="advanced", rng=None, imperfect=True, scale=1.0):
    """Set the right arm's actuators to `profile` (kp, force limits incl. the gravity load, speed limits) and, if
    imperfect, switch on the servo imperfection model with per-episode random draws (rng). scale multiplies the
    imperfection magnitudes (0 = ideal servos with the profile's torque and speed)."""
    import mujoco
    from .robot import RIGHT_ARM_MOTORS
    rng = np.random.default_rng(0) if rng is None else rng
    m = sim.m
    if not hasattr(sim, "_act0"):
        sim._act0 = {mo: (m.actuator_gainprm[sim.act[mo], 0], m.actuator_biasprm[sim.act[mo], 2]) for mo in RIGHT_ARM_MOTORS}
    speeds, imp = [], {k: [] for k in ("backlash", "deadband", "quant", "offset")}
    delay = 1
    for j, mo in zip(JOINTS, RIGHT_ARM_MOTORS):
        spec = MOTORS[PROFILES[profile][j]]
        kind = IMPERFECTIONS[spec["kind"]]
        a = sim.act[mo]
        kp0, kv0 = sim._act0[mo]
        kp = min(KP_MAX, spec["stall"] / SAT_RAD)
        if imperfect:
            kp *= float(rng.uniform(1 - kind["kp_spread"] * scale, 1 + kind["kp_spread"] * scale))
        m.actuator_gainprm[a, 0] = kp
        m.actuator_biasprm[a, 1] = -kp
        m.actuator_biasprm[a, 2] = kv0 * math.sqrt(kp / kp0)          # keep the damping ratio
        m.actuator_forcerange[a] = [-spec["stall"], spec["stall"]]
        jid = m.actuator_trnid[a, 0]
        m.jnt_actfrcrange[jid] = [-spec["stall"], spec["stall"]]
        speeds.append(spec["speed"])
        imp["backlash"].append(math.radians(kind["backlash"] * scale) * float(rng.uniform(0.6, 1.4)))
        imp["deadband"].append(math.radians(kind["deadband"] * scale))
        imp["quant"].append(math.radians(kind["quant"]) if scale > 0 else 0.0)
        imp["offset"].append(math.radians(float(rng.normal(0, kind["offset_sd"] * scale))))
        delay = max(delay, kind["delay"])
    sim.servo_speed = np.array(speeds)
    sim.profile = profile
    if imperfect and scale > 0:
        sim.imp = {k: np.array(v) for k, v in imp.items()}
        sim.imp["delay"] = int(delay)
        sim.imp["pwm"] = np.array([MOTORS[PROFILES[profile][j]]["kind"] == "pwm" for j in JOINTS])
        sim.reset_imperfections(sim.q_arm)
    else:
        sim.imp = None
    return sim

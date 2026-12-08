"""Does the mug nest on an identical mug, and how precisely must it be placed? The upper mug is lowered by a stand-in
for pib's hand (a weld to a moving mocap body, 2 cm/s), released a few mm above the seated height, then left 2 s.
Seated = upper mug's bottom within 2 mm of 6.3 cm above the lower mug's bottom, tilted under 2 deg, lower mug upright.
usage: check_mug_stack.py [foot=mesh|cyl]   (mugs alone, MuJoCo 3.17, no pib)"""
import math
import sys

import mujoco
import numpy as np

sys.path.insert(0, __import__("os").path.dirname(__file__))
import mug_model as MM


def trial(foot, lat_mm, ang, tilt_deg=0.0, release_mm=2.0, yaw=0.0, speed=0.02):
    lat = (lat_mm / 1000 * math.cos(ang), lat_mm / 1000 * math.sin(ang))
    m = mujoco.MjModel.from_xml_string(MM.scene(foot, gap=0.012, lat=lat, tilt_deg=tilt_deg, yaw_top=yaw))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    top, base = m.body("mug").id, m.body("mug_base").id
    for _ in range(150):                                # 0.3 s: the lower mug settles, the upper one is held
        mujoco.mj_step(m, d)
    z_rel = MM.SEAT_DZ + release_mm / 1000              # lower until the bottom is this high above the base's bottom
    while d.xpos[top][2] - d.xpos[base][2] > z_rel and d.time < 3:
        d.mocap_pos[0][2] -= speed * m.opt.timestep
        mujoco.mj_step(m, d)
    d.eq_active[0] = 0                                  # open the hand
    for _ in range(1000):
        mujoco.mj_step(m, d)
    dz = d.xpos[top][2] - d.xpos[base][2]
    off = float(np.linalg.norm(d.xpos[top][:2] - d.xpos[base][:2]))
    tilt = math.degrees(math.acos(min(1, d.xmat[top].reshape(3, 3)[2, 2])))
    base_up = d.xmat[base].reshape(3, 3)[2, 2]
    seated = abs(dz - MM.SEAT_DZ) < 0.002 and tilt < 2 and base_up > 0.99
    return dict(seated=bool(seated), dz_mm=round((dz - MM.SEAT_DZ) * 1000, 1), off_mm=round(off * 1000, 1),
                tilt=round(tilt, 1), base_up=round(float(base_up), 3))


def main():
    foot = (sys.argv[1].split("=")[1] if len(sys.argv) > 1 else "mesh")
    print(f"foot={foot}: seated height {MM.SEAT_DZ * 100:.1f} cm, stack {MM.STACK_H * 100:.1f} cm, play per side "
          f"{(MM.R_IN - MM.R_FOOT) * 1000:.1f} mm")
    print(" lateral error -> seated in 8 directions (mean offset after, mm)")
    for lat in (0, 1, 2, 3, 4, 5, 6, 8, 10):
        rs = [trial(foot, lat, a * math.pi / 4) for a in range(8)]
        print(f"  {lat:2d} mm: {sum(r['seated'] for r in rs)}/8  off {np.mean([r['off_mm'] for r in rs]):.1f}  "
              f"dz {np.mean([r['dz_mm'] for r in rs]):+.1f}  tilt {max(r['tilt'] for r in rs):.1f}")
    print(" released with the foot 3 mm above the rim, no push (passive capture):")
    for lat in (0, 2, 4, 5, 6, 8):
        rs = [trial(foot, lat, a * math.pi / 4, release_mm=15) for a in range(8)]
        print(f"  {lat} mm: seated {sum(r['seated'] for r in rs)}/8")
    print(" tilt of the held mug (lateral 0), released 2 mm up:")
    for tl in (1, 2, 3, 5):
        rs = [trial(foot, 0, 0, tilt_deg=tl, yaw=a * math.pi / 2) for a in range(4)]
        print(f"  {tl} deg: {sum(r['seated'] for r in rs)}/4")
    print(" release height (lateral 2 mm):")
    for rel in (0, 2, 5, 10, 20):
        rs = [trial(foot, 2, a * math.pi / 4, release_mm=rel) for a in range(8)]
        print(f"  {rel:2d} mm: {sum(r['seated'] for r in rs)}/8, lower mug upright in {sum(r['base_up'] > 0.99 for r in rs)}/8")


if __name__ == "__main__":
    main()

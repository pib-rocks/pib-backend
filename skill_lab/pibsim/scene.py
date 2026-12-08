"""Build a MuJoCo scene around the generated pib model (model/pib.xml)."""
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(os.path.dirname(HERE), "model")

ROOT_Z = 1.245          # pib 'root' height in the world; its foot point is 0.7731 m below
TABLE_Z = 0.80          # table top height
CUP_R, CUP_H = 0.033, 0.16   # 16 cm: the contracted thumb lands on the wall, not the rim
MIDLINE_X = -0.074      # body midline (torso hull centre)


def _cup_mesh(path, r=CUP_R, h=CUP_H):
    if os.path.exists(path):
        return
    import trimesh  # only needed to create a new cup size (meshes ship pre-built)
    outer = trimesh.creation.cylinder(radius=r, height=h, sections=48)
    inner = trimesh.creation.cylinder(radius=r - 0.004, height=h, sections=48)
    inner.apply_translation([0, 0, 0.006])
    try:
        cup = outer.difference(inner)
    except Exception:
        cup = outer
    cup.export(path)


def add_hand_markers(pib):
    """Camera markers on the hands (2.4 x 2.4 cm patches, e.g. coloured stickers or ArUco tags): marker_r and marker_l
    on the back of the hands (tools/place_hand_markers.py), marker_rs on the right palm's side the head camera sees in
    the cup's side grasp. The head camera measures them like any object, so a policy can see where its own hand is
    relative to the object (calibration errors of the camera and the arm largely cancel). No contacts, 0.1 g each.
    PIB_HAND_MARKERS=0 leaves them out."""
    import json
    import re
    f = os.path.join(MODEL_DIR, "hand_markers.json")
    if os.environ.get("PIB_HAND_MARKERS", "1") != "1" or not os.path.exists(f):
        return pib
    for key, mk in json.load(open(f)).items():
        tag = re.search(f'<body name="{mk["body"]}"[^>]*>', pib).group(0)
        name = {"right": "marker_r", "left": "marker_l"}.get(key, key)
        x, y, z = mk["pos"]
        w, a, b, c = mk["quat"]
        pib = pib.replace(tag, tag + f'<body name="{name}" pos="{x} {y} {z}" quat="{w} {a} {b} {c}">'
                          f'<geom name="{name}" type="box" size="0.012 0.012 0.0015" rgba="0.15 0.85 0.35 1" '
                          f'contype="0" conaffinity="0" mass="0.0001"/></body>', 1)
    return pib


def build_scene(name="scene_pick.xml", extra_assets="", extra_world="", cup=True, place_marker=(-0.22, -0.37),
                cup_r=CUP_R, cup_h=CUP_H, cup_mass=0.08, cup_friction=1.5, cup_rgba="0.90 0.30 0.20 1", visual=True):
    """visual=False drops the CAD display meshes (density 0, no contacts): same dynamics, a fraction of the
    memory and compile time, for data generation and evaluation."""
    pib = open(os.path.join(MODEL_DIR, "pib.xml")).read()
    if not visual:
        pib = "\n".join(l for l in pib.split("\n")
                        if '<geom class="visual"' not in l and '<geom class="electronics"' not in l and '<mesh name="vis_' not in l)
    cup_mesh = f"cup_visual_{int(round(cup_r * 1e4))}_{int(round(cup_h * 1e3))}"
    _cup_mesh(os.path.join(MODEL_DIR, "meshes", cup_mesh + ".obj"), cup_r, cup_h)
    pib = pib.replace('<body name="root" childclass="pib">',
                      f'<body name="root" childclass="pib" pos="0 0 {ROOT_Z}">')
    pib = add_hand_markers(pib)
    pib = pib.replace('<mujoco model="pib">', '<mujoco model="pib_scene">', 1)
    head = f"""
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="3"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="-60" elevation="-20"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.30 0.30 0.31" diffuse="0.30 0.30 0.30" specular="0.02 0.02 0.02"/>
    <map znear="0.01"/>
  </visual>
"""
    pib = pib.replace("  <default>", head + "  <default>", 1)
    assets = f"""
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.97 0.975 0.98" rgb2="0.78 0.81 0.86" width="512" height="512"/>
    <texture name="floor" type="2d" builtin="checker" rgb1="0.905 0.91 0.915" rgb2="0.87 0.875 0.885" width="512" height="512"/>
    <material name="floor" texture="floor" texrepeat="6 6" reflectance="0.06"/>
    <texture name="wood" type="2d" file="vis/wood.png"/>
    <material name="table" texture="wood" texrepeat="1 1" rgba="1 1 1 1" specular="0.25" shininess="0.35"/>
    <material name="leg" rgba="0.25 0.25 0.27 1"/>
    <material name="stand" rgba="0.18 0.20 0.24 1" specular="0.3"/>
    <material name="cup" rgba="{cup_rgba}" specular="0.5" shininess="0.6"/>
    <material name="coaster" rgba="0.15 0.55 0.85 1"/>
    <mesh name="cup_visual" file="{cup_mesh}.obj"/>
{extra_assets}"""
    pib = pib.replace("  </asset>", assets + "  </asset>", 1)
    tx, ty0, ty1 = MIDLINE_X, -0.12, -0.68
    tcy, thy = (ty0 + ty1) / 2, (ty0 - ty1) / 2
    world = f"""
    <light name="key" pos="-1.3 -1.7 2.8" dir="0.45 0.6 -0.66" diffuse="0.62 0.61 0.58" specular="0.25 0.25 0.25" cutoff="40" exponent="2" castshadow="true"/>
    <light name="fill" pos="1.6 -1.2 2.0" dir="-0.62 0.45 -0.64" diffuse="0.22 0.23 0.26" specular="0.05 0.05 0.05" castshadow="false"/>
    <light name="rim" pos="-0.3 1.6 2.4" dir="0.1 -0.62 -0.78" diffuse="0.30 0.31 0.34" specular="0.2 0.2 0.2" castshadow="false"/>
    <light name="sky" directional="true" pos="0 0 3" dir="0.15 0.25 -1" diffuse="0.20 0.20 0.22" specular="0 0 0" castshadow="false"/>
    <geom name="floor" type="plane" size="4 4 0.1" material="floor" contype="1" conaffinity="3"/>
    <geom name="stand" type="box" pos="{tx} 0.094 {(ROOT_Z - 0.7731) / 2}" size="0.19 0.13 {(ROOT_Z - 0.7731) / 2}" material="stand" contype="0" conaffinity="0"/>
    <body name="table" pos="{tx} {tcy} {TABLE_Z - 0.02}">
      <geom name="table_top" type="box" size="0.55 {thy} 0.02" material="table" contype="1" conaffinity="3" friction="0.8 0.01 0.001"/>
      <geom type="box" pos="0.5 {thy - 0.05} {-(TABLE_Z - 0.02) / 2}" size="0.025 0.025 {(TABLE_Z - 0.04) / 2}" material="leg" contype="0" conaffinity="0"/>
      <geom type="box" pos="-0.5 {thy - 0.05} {-(TABLE_Z - 0.02) / 2}" size="0.025 0.025 {(TABLE_Z - 0.04) / 2}" material="leg" contype="0" conaffinity="0"/>
      <geom type="box" pos="0.5 {-thy + 0.05} {-(TABLE_Z - 0.02) / 2}" size="0.025 0.025 {(TABLE_Z - 0.04) / 2}" material="leg" contype="0" conaffinity="0"/>
      <geom type="box" pos="-0.5 {-thy + 0.05} {-(TABLE_Z - 0.02) / 2}" size="0.025 0.025 {(TABLE_Z - 0.04) / 2}" material="leg" contype="0" conaffinity="0"/>
    </body>
"""
    if place_marker is not None:
        world += f"""    <geom name="coaster" type="cylinder" pos="{place_marker[0]} {place_marker[1]} {TABLE_Z + 0.001}" size="0.045 0.001" material="coaster" contype="0" conaffinity="0"/>
"""
    if cup:
        world += f"""    <body name="cup" pos="-0.34 -0.34 {TABLE_Z + cup_h / 2 + 0.002}">
      <freejoint name="cup_free"/>
      <geom name="cup_col" type="cylinder" size="{cup_r} {cup_h / 2}" mass="{cup_mass}" rgba="0 0 0 0" contype="1" conaffinity="3"
            friction="{cup_friction} 0.02 0.002" condim="4" solref="0.004 1"/>
      <geom name="cup_vis" type="mesh" mesh="cup_visual" material="cup" contype="0" conaffinity="0" group="0"/>
      <site name="cup_center" size="0.005" rgba="0 1 0 1" group="4"/>
    </body>
"""
    world += """    <camera name="front" pos="-0.95 -1.55 1.55" xyaxes="0.85 -0.53 0 0.22 0.36 0.91"/>
    <camera name="side" pos="-1.45 -0.38 1.25" xyaxes="0.22 -0.98 0 0.25 0.06 0.97"/>
    <camera name="close" pos="-0.62 -0.78 1.10" xyaxes="0.86 -0.51 0 0.26 0.44 0.86"/>
""" + extra_world
    pib = pib.replace("  </worldbody>", world + "  </worldbody>", 1)
    path = os.path.join(MODEL_DIR, name)
    open(path, "w").write(pib)
    return path


if __name__ == "__main__":
    print(build_scene())

"""The Isento stacking mug (from Mazen's three photos, 13 Nov), modelled the way pibsim models the jugs and the glass:
walls as a ring of boxes, floor and foot as solids, the handle as three boxes. Estimated dimensions (no reference
object in the photos, so the scale comes from the 300 ml stacking-mug class; the proportions come from the photos):

  outer diameter 8.5 cm, height 7.5 cm (height/diameter 0.82-0.89 measured in two views), wall 5 mm,
  stacking foot 1.2 cm high, 7.1 cm across at the step, rounded to 6.6 cm at the very bottom,
  angular handle sticking out 2.6 cm, 5.0 cm tall, 8 mm thick, opposite nothing in particular; about 330 g, ~290 ml.

Stacked, the upper mug's foot drops inside the lower mug's rim (7.5 cm inside, 2 mm play per side) and its step rests
on the rim: the stack is 2 x 7.5 - 1.2 = 13.8 cm tall."""
import math

R_OUT, H, WALL = 0.0425, 0.075, 0.005
R_IN = R_OUT - WALL
FOOT_H, R_FOOT, R_FOOT_BOTTOM = 0.012, 0.0355, 0.033
FLOOR_T = 0.006
HANDLE_OUT, HANDLE_TOP, HANDLE_BOT, HANDLE_T, HANDLE_W = 0.026, H - 0.012, 0.025, 0.008, 0.012
MASS = 0.33
FRICTION = 0.45              # matte glaze on glaze / on the table (assumed)
STACK_H = 2 * H - FOOT_H     # height of a seated stack
SEAT_DZ = H - FOOT_H         # upper mug's bottom above the lower mug's bottom when seated


def foot_mesh(name, n=48):
    """Convex frustum: the foot with its rounded lower edge as a 45-deg chamfer (MuJoCo meshes collide as hulls)."""
    v = []
    for k in range(n):
        a = 2 * math.pi * k / n
        v += [R_FOOT_BOTTOM * math.cos(a), R_FOOT_BOTTOM * math.sin(a), 0.0]
        v += [R_FOOT * math.cos(a), R_FOOT * math.sin(a), R_FOOT - R_FOOT_BOTTOM]
        v += [R_FOOT * math.cos(a), R_FOOT * math.sin(a), FOOT_H]
    return f'<mesh name="{name}" vertex="{" ".join(f"{x:.5f}" for x in v)}"/>'


def mug_body(name, pos, yaw=0.0, rgba="0.12 0.15 0.27 1", inner="0.93 0.93 0.91 1", n=24, free=True, foot="mesh"):
    """MJCF body of one mug, origin at the centre of its bottom. foot: 'mesh' (chamfered) or 'cyl' (square edge)."""
    m_wall, m_base, m_handle = 0.20, 0.10, 0.03
    seg = 2 * math.pi * (R_OUT + R_IN) / 2 / n * 0.5 + 0.0006           # half length of a wall segment, small overlap
    hz = (H - FOOT_H) / 2
    fr = f'friction="{FRICTION} 0.01 0.001" condim="4" solref="0.004 1"'
    g = []
    for k in range(n):
        a = 2 * math.pi * k / n
        r = (R_OUT + R_IN) / 2
        g.append(f'<geom name="{name}_w{k}" type="box" size="{WALL / 2:.4f} {seg:.4f} {hz:.4f}" '
                 f'pos="{r * math.cos(a):.5f} {r * math.sin(a):.5f} {FOOT_H + hz:.5f}" euler="0 0 {a:.5f}" '
                 f'mass="{m_wall / n:.5f}" rgba="{rgba}" {fr}/>')
    g.append(f'<geom name="{name}_floor" type="cylinder" size="{R_IN + 0.0005:.4f} {FLOOR_T / 2:.4f}" '
             f'pos="0 0 {FOOT_H + FLOOR_T / 2:.4f}" mass="{m_base / 2:.3f}" rgba="{inner}" {fr}/>')
    if foot == "mesh":
        g.append(f'<geom name="{name}_foot" type="mesh" mesh="{name}_footm" mass="{m_base / 2:.3f}" rgba="{rgba}" {fr}/>')
    else:
        g.append(f'<geom name="{name}_foot" type="cylinder" size="{R_FOOT} {FOOT_H / 2}" pos="0 0 {FOOT_H / 2}" '
                 f'mass="{m_base / 2:.3f}" rgba="{rgba}" {fr}/>')
    x0, t = R_OUT - 0.001, HANDLE_T / 2
    top_x = (x0 + R_OUT + HANDLE_OUT) / 2
    g.append(f'<geom name="{name}_h_top" type="box" size="{(R_OUT + HANDLE_OUT - x0) / 2:.4f} {HANDLE_W / 2} {t}" '
             f'pos="{top_x:.4f} 0 {HANDLE_TOP - t:.4f}" mass="{m_handle / 3:.4f}" rgba="{rgba}" {fr}/>')
    zc = (HANDLE_TOP + HANDLE_BOT) / 2 - t
    g.append(f'<geom name="{name}_h_out" type="box" size="{t} {HANDLE_W / 2} {(HANDLE_TOP - HANDLE_BOT) / 2:.4f}" '
             f'pos="{R_OUT + HANDLE_OUT - t:.4f} 0 {zc + t:.4f}" mass="{m_handle / 3:.4f}" rgba="{rgba}" {fr}/>')
    # lower arm: diagonal from the outer bar's foot back to the body (the angular D of the photos)
    x1, z1, x2, z2 = R_OUT + HANDLE_OUT - t, HANDLE_BOT, x0, HANDLE_BOT + 0.010
    L, ang = math.hypot(x1 - x2, z1 - z2), math.atan2(z2 - z1, x2 - x1)
    g.append(f'<geom name="{name}_h_bot" type="box" size="{L / 2:.4f} {HANDLE_W / 2} {t}" '
             f'pos="{(x1 + x2) / 2:.4f} 0 {(z1 + z2) / 2:.4f}" euler="0 {-ang:.4f} 0" mass="{m_handle / 3:.4f}" '
             f'rgba="{rgba}" {fr}/>')
    joint = f'<freejoint name="{name}_free"/>' if free else ""
    body = (f'<body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}" euler="0 0 {yaw}">{joint}\n      '
            + "\n      ".join(g) + "\n    </body>")
    return body, (foot_mesh(f"{name}_footm") if foot == "mesh" else "")


def scene(foot="mesh", gap=0.01, lat=(0.0, 0.0), tilt_deg=0.0, yaw_top=0.0):
    """Two mugs on a table: 'mug_base' standing, 'mug' held above it by a weld to a mocap hand stand-in."""
    b0, m0 = mug_body("mug_base", (0, 0, 0.0005), foot=foot)
    z = SEAT_DZ + gap
    b1, m1 = mug_body("mug", (lat[0], lat[1], z), yaw=yaw_top, rgba="0.14 0.17 0.30 1", foot=foot)
    b1 = b1.replace(f'euler="0 0 {yaw_top}"', f'euler="{tilt_deg * math.pi / 180:.5f} 0 {yaw_top}"', 1)
    return f"""<mujoco model="mug_stack">
  <compiler angle="radian"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <asset>{m0}{m1}</asset>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.1" friction="{FRICTION} 0.01 0.001" condim="4" rgba="0.7 0.6 0.5 1"/>
    {b0}
    {b1}
    <body name="hand" mocap="true" pos="{lat[0]} {lat[1]} {z + H}" euler="{tilt_deg * math.pi / 180:.5f} 0 {yaw_top}"/>
  </worldbody>
  <equality><weld name="grip" body1="hand" body2="mug" solref="0.01 1"/></equality>
</mujoco>"""

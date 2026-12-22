"""Generate crawler_v5.urdf from params.py (metres, kg, radians)."""
import sys, math, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from params import *

m = lambda v: v / 1000.0
out = []
def w(s): out.append(s)
def box_inertia(mass, x, y, z): return (mass/12*(y*y+z*z), mass/12*(x*x+z*z), mass/12*(x*x+y*y))
def cyl_inertia(mass, r, h): return (mass/12*(3*r*r+h*h), mass/12*(3*r*r+h*h), mass/2*r*r)

def link(name, mass, visual, origin="0 0 0", rpy="0 0 0", color="grey", collision=True):
    if visual[0] == "box":
        geom = f'<box size="{visual[1]:.4f} {visual[2]:.4f} {visual[3]:.4f}"/>'; ixx, iyy, izz = box_inertia(mass, *visual[1:])
    else:
        geom = f'<cylinder radius="{visual[1]:.4f}" length="{visual[2]:.4f}"/>'; ixx, iyy, izz = cyl_inertia(mass, visual[1], visual[2])
    w(f'  <link name="{name}">')
    w(f'    <inertial><origin xyz="{origin}" rpy="{rpy}"/><mass value="{mass}"/><inertia ixx="{max(ixx,1e-7):.4e}" ixy="0" ixz="0" iyy="{max(iyy,1e-7):.4e}" iyz="0" izz="{max(izz,1e-7):.4e}"/></inertial>')
    w(f'    <visual><origin xyz="{origin}" rpy="{rpy}"/><geometry>{geom}</geometry><material name="{color}"/></visual>')
    if collision: w(f'    <collision><origin xyz="{origin}" rpy="{rpy}"/><geometry>{geom}</geometry></collision>')
    w('  </link>')
def empty_link(name): w(f'  <link name="{name}"/>')
def joint(name, typ, parent, child, xyz="0 0 0", rpy="0 0 0", axis=None, limit=None, mimic=None):
    w(f'  <joint name="{name}" type="{typ}">')
    w(f'    <parent link="{parent}"/><child link="{child}"/><origin xyz="{xyz}" rpy="{rpy}"/>')
    if axis: w(f'    <axis xyz="{axis}"/>')
    if limit: w(f'    <limit lower="{limit[0]}" upper="{limit[1]}" effort="{limit[2]}" velocity="{limit[3]}"/>')
    if mimic: w(f'    <mimic joint="{mimic[0]}" multiplier="{mimic[1]}" offset="0"/>')
    w('  </joint>')
def xyz(x, y, z): return f"{m(x):.4f} {m(y):.4f} {m(z):.4f}"

w('<?xml version="1.0"?>')
w('<!-- Under-vehicle inspection crawler v5 (engine-off: no thermal / ultrasound; 8x8 multi-zone ToF on head; 6 boom proximity ToF). Generated from params.py. Units: metres, kg, radians.')
w('     Frame: base_link origin on the floor at chassis centre; +x forward, +y left, +z up.')
w('     Chain: yaw (+-270 deg) -> shoulder pitch (0..110 deg) -> first half -> pitch hinge on the TOP edge (0..100 deg up) -> telescoping second half')
w('            (two stages in series, 0..250 mm total) -> stub -> head tilt (+-270 deg) -> probe gimbal (passive, +-10 deg).')
w('     Telescoping tubes show two moving stages, nested; wheels are plain cylinders (use a skid-steer controller). -->')
w('<robot name="inspection_crawler_v5">')
for n, c in [("grey", "0.5 0.5 0.5 1"), ("dark", "0.2 0.25 0.28 1"), ("blue", "0.1 0.45 0.8 1"), ("black", "0.05 0.05 0.05 1"),
             ("green", "0.18 0.49 0.2 1"), ("amber", "0.98 0.66 0.15 1"), ("purple", "0.56 0.14 0.67 1"), ("red", "0.85 0.26 0.08 1"), ("steel", "0.69 0.75 0.78 1")]:
    w(f'  <material name="{n}"><color rgba="{c}"/></material>')

# chassis + wheels
link("base_link", MASS["base"], ("box", m(BASE_L), m(BASE_W), m(BASE_Z1 - BASE_Z0)), origin=f"0 0 {m((BASE_Z0 + BASE_Z1) / 2):.4f}", color="dark")
for nm, sx, sy in [("front_left", 1, 1), ("front_right", 1, -1), ("rear_left", -1, 1), ("rear_right", -1, -1)]:
    link(f"wheel_{nm}", MASS["wheels"] / 4, ("cyl", m(WHEEL_R), m(WHEEL_W)), rpy="1.5708 0 0", color="black")
    joint(f"wheel_{nm}_joint", "continuous", "base_link", f"wheel_{nm}", xyz=xyz(sx * WHEEL_X, sy * WHEEL_Y, WHEEL_R), axis="0 1 0")
cam_mass = MASS["cameras"] / 3
link("front_camera_link", cam_mass, ("box", m(FRONT_CAM["d"]), m(FRONT_CAM["w"]), m(FRONT_CAM["h"])), color="green", collision=False)
joint("front_camera_joint", "fixed", "base_link", "front_camera_link", xyz=xyz(FRONT_CAM["x"] + FRONT_CAM["d"] / 2 - 6, 0, FRONT_CAM["z"]))
for nm, sx in (("front", 1), ("rear", -1)):
    link(f"up_camera_{nm}_link", cam_mass, ("box", m(UP_CAM["w"]), m(UP_CAM["w"]), m(UP_CAM["d"])), color="green", collision=False)
    joint(f"up_camera_{nm}_joint", "fixed", "base_link", f"up_camera_{nm}_link", xyz=xyz(sx * UP_CAM["x"], sx * UP_CAM["y"], UP_CAM["z0"] + UP_CAM["d"] / 2))
empty_link("imu_link"); joint("imu_joint", "fixed", "base_link", "imu_link", xyz=xyz(0, 0, BASE_Z0 + 10))

# yaw turntable
link("turntable_link", MASS["turntable"], ("cyl", m(TURNTABLE_D / 2), m(TURNTABLE_TOP - BASE_Z1)), origin=f"0 0 {m((TURNTABLE_TOP - BASE_Z1) / 2):.4f}", color="steel")
joint("yaw_joint", "revolute", "base_link", "turntable_link", xyz=xyz(YAW_X, 0, BASE_Z1), axis="0 0 1", limit=(-math.radians(YAW_LIMIT), math.radians(YAW_LIMIT), 5, 1.5))

# rigid first half (frame on the boom centre line)
link("boom_a_link", MASS["boom_a"] + MASS["pitch_drive"], ("box", m(L1), m(BOOM_SECT1), m(BOOM_SECT1)), origin=f"{m(L1 / 2):.4f} 0 0", color="blue")
joint("shoulder_joint", "revolute", "turntable_link", "boom_a_link", xyz=xyz(0, 0, BOOM_Z - BASE_Z1), axis="0 -1 0", limit=(0, math.radians(SHOULDER_MAX), 15, 0.8))

# pitch hinge sits on the TOP edge so the second half can stand up past the first half
link("stage1_link", MASS["stage1"], ("box", m(STAGE_L), m(BOOM_SECT1), m(BOOM_SECT1)), origin=xyz(STAGE_L / 2, 0, -BOOM_SECT1 / 2), color="blue")
joint("pitch_joint", "revolute", "boom_a_link", "stage1_link", xyz=xyz(L1, 0, BOOM_SECT1 / 2), axis="0 -1 0", limit=(0, math.radians(PITCH_MAX), 12, 0.8))

# telescoping stages (second is coupled to the first by a mimic joint)
link("stage2_link", MASS["stage2"] + MASS["telescope_drive"], ("box", m(STAGE_L), m(BOOM_SECT2), m(BOOM_SECT2)), origin=xyz(STAGE_L / 2, 0, 0), color="steel")
joint("telescope_1_joint", "prismatic", "stage1_link", "stage2_link", xyz=xyz(0, 0, -BOOM_SECT1 / 2), axis="1 0 0", limit=(0, m(STROKE_EACH), 80, 0.1))
link("stage3_link", MASS["stage3"], ("box", m(STAGE_L), m(BOOM_SECT3), m(BOOM_SECT3)), origin=xyz(STAGE_L / 2, 0, 0), color="steel")
# C-bracket: a cross piece flush with the tube end, then an arm running forward at the side of the head plate (y = +BRACKET_Y),
# so the head tilts on an axle from the side and the centre line stays free for the probe.
link("tilt_cross_link", 0.02, ("box", m(8), m(BRACKET_Y + 4), m(8)), origin=xyz(0, (BRACKET_Y + 4) / 2 - 4, 0), color="steel", collision=False)
joint("tilt_cross_joint", "fixed", "stage3_link", "tilt_cross_link", xyz=xyz(STAGE_L - 4, 0, 0))
link("tilt_arm_link", 0.02, ("box", m(STUB), m(8), m(8)), origin=xyz(STUB / 2, 0, 0), color="steel", collision=False)
joint("tilt_arm_joint", "fixed", "stage3_link", "tilt_arm_link", xyz=xyz(STAGE_L, BRACKET_Y, 0))
joint("telescope_2_joint", "prismatic", "stage2_link", "stage3_link", xyz="0 0 0", axis="1 0 0", limit=(0, m(STROKE_EACH), 80, 0.1), mimic=("telescope_1_joint", 1))

# head: tilt axis STUB beyond the tube end, +-270 degrees
link("head_link", MASS["head"], ("box", m(HEAD_T), m(HEAD_W), m(HEAD_H)), color="dark")
joint("head_tilt_joint", "revolute", "stage3_link", "head_link", xyz=xyz(STAGE_L + STUB, 0, 0), axis="0 -1 0", limit=(-math.radians(TILT_LIMIT), math.radians(TILT_LIMIT), 1.0, 2.0))
colors = {"rgb": "green", "tof": "red"}
for key, s in HEAD_SENSORS.items():
    link(f"{key}_link", 0.03, ("box", m(s["d"]), m(s["w"]), m(s["h"])), color=colors[key], collision=False)
    joint(f"{key}_joint", "fixed", "head_link", f"{key}_link", xyz=xyz(HEAD_T / 2 + s["d"] / 2, s["y"], 0))

# proximity ToF sensors on the boom (flush mounted, 1 mm proud)
for nm, (parent, px, py, pz, face) in PROX.items():
    ax, sg = face[1], (1 if face[0] == "+" else -1)
    dims = {"z": (PROX_SIZE["w"], PROX_SIZE["w"], PROX_SIZE["t"]), "y": (PROX_SIZE["w"], PROX_SIZE["t"], PROX_SIZE["w"])}[ax]
    link(f"prox_{nm}_link", MASS["prox"] / len(PROX), ("box", *[m(d) for d in dims]), color="red", collision=False)
    off = (0, 0, 0)
    joint(f"prox_{nm}_joint", "fixed", parent, f"prox_{nm}_link", xyz=xyz(px, py, pz))

# probe: two passive gimbal axes, sleeve, sprung plunger pointing along the head's +x
empty_link("probe_gimbal_a_link")
joint("probe_gimbal_pitch_joint", "revolute", "head_link", "probe_gimbal_a_link", xyz=xyz(HEAD_T / 2, 0, 0), axis="0 1 0", limit=(-math.radians(GIMBAL_LIMIT), math.radians(GIMBAL_LIMIT), 0, 1))
empty_link("probe_gimbal_b_link")
joint("probe_gimbal_yaw_joint", "revolute", "probe_gimbal_a_link", "probe_gimbal_b_link", xyz="0 0 0", axis="0 0 1", limit=(-math.radians(GIMBAL_LIMIT), math.radians(GIMBAL_LIMIT), 0, 1))
link("probe_sleeve_link", MASS["probe"], ("cyl", m(PROBE_SLEEVE_D / 2), m(PROBE_SLEEVE_L)), origin=xyz(PROBE_SLEEVE_L / 2, 0, 0), rpy="0 1.5708 0", color="steel")
joint("probe_sleeve_joint", "fixed", "probe_gimbal_b_link", "probe_sleeve_link", xyz="0 0 0")
plunger_len = PROBE_TIP - HEAD_T / 2 - PROBE_SLEEVE_L + 10            # 10 mm of plunger sits inside the sleeve
link("probe_plunger_link", 0.05, ("cyl", m(PROBE_PLUNGER_D / 2), m(plunger_len)), origin=xyz(plunger_len / 2, 0, 0), rpy="0 1.5708 0", color="steel")
joint("probe_joint", "prismatic", "probe_sleeve_link", "probe_plunger_link", xyz=xyz(PROBE_SLEEVE_L - 10, 0, 0), axis="-1 0 0", limit=(0, m(PROBE_STROKE), 50, 0.02))
empty_link("probe_tcp"); joint("probe_tcp_joint", "fixed", "probe_plunger_link", "probe_tcp", xyz=xyz(plunger_len, 0, 0))
empty_link("couplant_nozzle"); joint("couplant_nozzle_joint", "fixed", "head_link", "couplant_nozzle", xyz=xyz(HEAD_T / 2 + 6, 14, 0))
w('</robot>')

path = os.path.join(ROOT, "model", "crawler_v5.urdf")
open(path, "w").write("\n".join(out))
print("wrote", path)

"""Validate crawler_v4.urdf: structure, folded size, reach, probe loads, stability, tilt clearance."""
import sys, math, os, xml.etree.ElementTree as ET
import numpy as np
here = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(here)
sys.path.insert(0, ROOT)
from params import *

root = ET.parse(os.path.join(ROOT, "model", "crawler_v4.urdf")).getroot()
links = {l.get("name"): l for l in root.findall("link")}
joints = {j.get("name"): j for j in root.findall("joint")}
children = {j.find("child").get("link") for j in joints.values()}
roots = set(links) - children
problems = []
if len(roots) != 1: problems.append(f"roots: {roots}")
for j in joints.values():
    for tag in ("parent", "child"):
        if j.find(tag).get("link") not in links: problems.append(f"{j.get('name')}: missing link")
    if j.get("type") in ("revolute", "prismatic", "continuous") and j.find("axis") is None: problems.append(f"{j.get('name')}: no axis")
    if j.get("type") in ("revolute", "prismatic") and j.find("limit") is None: problems.append(f"{j.get('name')}: no limit")
    mi = j.find("mimic")
    if mi is not None and mi.get("joint") not in joints: problems.append(f"{j.get('name')}: bad mimic")
mass = sum(float(l.find("inertial/mass").get("value")) for l in links.values() if l.find("inertial") is not None)
print(f"links={len(links)} joints={len(joints)} root={roots} problems={problems or 'none'}; URDF mass = {mass:.1f} kg")

def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr], [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr], [-sp, cp*sr, cp*cr]])
def axis_R(axis, a):
    ax = np.array(axis, float); ax /= np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
by_child = {j.find("child").get("link"): j for j in joints.values()}
def fk(q):
    poses = {}
    def val(j):
        mi = j.find("mimic")
        if mi is not None: return float(mi.get("multiplier")) * q.get(mi.get("joint"), 0.0)
        return q.get(j.get("name"), 0.0)
    def get(name):
        if name in poses: return poses[name]
        if name not in by_child: poses[name] = (np.eye(3), np.zeros(3)); return poses[name]
        j = by_child[name]; Rp, pp = get(j.find("parent").get("link")); o = j.find("origin")
        xyz = np.array([float(v) for v in o.get("xyz").split()]); rpy = [float(v) for v in o.get("rpy").split()]
        R = Rp @ rpy_to_R(*rpy); p = pp + Rp @ xyz; v = val(j)
        ax = [float(a) for a in j.find("axis").get("xyz").split()] if j.find("axis") is not None else None
        if j.get("type") == "prismatic": p = p + R @ (np.array(ax) * v)
        elif j.get("type") in ("revolute", "continuous"): R = R @ axis_R(ax, v)
        poses[name] = (R, p); return poses[name]
    for n in links: get(n)
    return poses

def z_extent(poses):
    zmax, who = -1e9, ""
    for n, l in links.items():
        v = l.find("visual")
        if v is None: continue
        R, p = poses[n]; o = v.find("origin")
        off = np.array([float(a) for a in o.get("xyz").split()]); Rl = R @ rpy_to_R(*[float(a) for a in o.get("rpy").split()])
        c = p + R @ off; g = v.find("geometry")[0]
        if g.tag == "box":
            half = np.array([float(a) for a in g.get("size").split()]) / 2; h = np.sum(np.abs(Rl[2]) * half)
        else:
            r, L = float(g.get("radius")), float(g.get("length")); h = abs(Rl[2, 2]) * L / 2 + r * math.hypot(Rl[2, 0], Rl[2, 1])
        if (c[2] + h) * 1000 > zmax: zmax, who = (c[2] + h) * 1000, n
    return zmax, who
def xmax(poses):
    best, who = -1e9, ""
    for n, l in links.items():
        v = l.find("visual")
        if v is None: continue
        R, p = poses[n]; o = v.find("origin")
        off = np.array([float(a) for a in o.get("xyz").split()]); Rl = R @ rpy_to_R(*[float(a) for a in o.get("rpy").split()])
        c = p + R @ off; g = v.find("geometry")[0]
        if g.tag == "box":
            half = np.array([float(a) for a in g.get("size").split()]) / 2; h = np.sum(np.abs(Rl[0]) * half)
        else:
            r, L = float(g.get("radius")), float(g.get("length")); h = abs(Rl[0, 2]) * L / 2 + r * math.hypot(Rl[0, 0], Rl[0, 1])
        if (c[0] + h) * 1000 > best: best, who = (c[0] + h) * 1000, n
    return best, who

P0 = fk({})
zm, zw = z_extent(P0); xm, xw = xmax(P0)
print(f"folded: highest point {zm:.0f} mm ({zw}); furthest forward {xm:.0f} mm ({xw}); chassis front edge {BASE_L//2}")
print(f"  fits cars with real clearance >= {zm + CLEARANCE_MARGIN:.0f} mm (with a {CLEARANCE_MARGIN} mm margin)")
print(f"  folded probe tip: x={P0['probe_tcp'][1][0]*1000:.0f} z={P0['probe_tcp'][1][2]*1000:.0f} mm")

# working poses
SH = math.radians(90)
d = lambda **k: {kk: (math.radians(v) if kk.endswith(("yaw", "pitch", "tilt")) else v) for kk, v in k.items()}
Pv = fk({"shoulder_joint": math.radians(90), "pitch_joint": 0.0, "telescope_1_joint": STROKE_EACH / 1000, "head_tilt_joint": 0.0})
tip_v = Pv["probe_tcp"][1] * 1000
print(f"both halves vertical (shoulder 90, elbow 0), fully extended, head tilt 0 so the probe points up along the boom: probe tip at x={tip_v[0]:.0f} z={tip_v[2]:.0f} mm; head axis z={Pv['head_link'][1][2]*1000:.0f} mm")
Ph = fk({"pitch_joint": 0, "telescope_1_joint": STROKE_EACH / 1000})
print(f"boom horizontal, fully extended: head axis at x={Ph['head_link'][1][0]*1000:.0f} mm (from the yaw axis {Ph['head_link'][1][0]*1000 - YAW_X:.0f}); beyond front edge {Ph['head_link'][1][0]*1000 - BASE_L/2:.0f}")

# reach envelope: head axis and probe tip
pts, tips = [], []
for yaw in np.radians(np.linspace(-YAW_LIMIT, YAW_LIMIT, 37)):
    for sh in np.radians(np.linspace(0, SHOULDER_MAX, 5)):
      for pitch in np.radians(np.linspace(0, PITCH_MAX, 6)):
        for ext in np.linspace(0, STROKE_EACH, 6) / 1000:
            if sh + pitch > math.radians(180): continue   # software limit: shoulder + elbow <= 180 deg keeps the head off the floor
            P = fk({"yaw_joint": yaw, "shoulder_joint": sh, "pitch_joint": pitch, "telescope_1_joint": ext})
            pts.append(P["head_link"][1])
pts = np.array(pts) * 1000
side = pts[:, 1].max()
print(f"head axis envelope: z {pts[:,2].min():.0f} to {pts[:,2].max():.0f}; reach beyond the wheels sideways {side - OVERALL_W/2:.0f} mm; beyond front edge {pts[:,0].max() - BASE_L/2:.0f}; beyond rear edge {-pts[:,0].min() - BASE_L/2:.0f}")
print(f"  radius from the yaw axis (horizontal boom): {math.hypot(pts[:,0].max() - YAW_X, 0):.0f} mm")

# tilt clearance (boom tube end versus head sweep) at 180 degrees
clear = STUB - PROBE_TIP
print(f"tilt clearance: with the tilt axis {STUB} mm beyond the tube end and the probe tip {PROBE_TIP} mm from the axis, the probe clears the tube by {clear} mm even facing straight back. Rotation range {2*TILT_LIMIT} deg.")

# pitch-joint moment for a probe force F (N), full extension, boom at pitch angle theta (0 horizontal, 90 vertical)
L = (L1 and 0) + (STAGE_L + STROKE + STUB) / 1000
print("pitch-joint moment while pressing the probe up with 10 N at full extension (lever %.2f m):" % L)
for th in (0, 30, 60, 80, 90):
    print(f"   boom pitch {th:>2} deg: {10 * math.cos(math.radians(th)) * L:.1f} N m")
# holding moment, boom horizontal, fully extended
m_out = MASS["stage1"] + MASS["stage2"] + MASS["stage3"] + MASS["telescope_drive"] + MASS["head"] + MASS["probe"]
hold = (MASS["stage1"] * 0.075 + (MASS["stage2"] + MASS["telescope_drive"]) * 0.2 + MASS["stage3"] * 0.3 + (MASS["head"] + MASS["probe"]) * L) * 9.81
print(f"pitch-joint holding moment, boom horizontal and fully out (no probe force): about {hold:.1f} N m (mass beyond the hinge {m_out:.2f} kg)")

# stability: boom straight out sideways, fully extended
M = sum(MASS.values()); arm_m = m_out + MASS["boom_a"] + MASS["pitch_drive"]
reach = L1 + STAGE_L + STROKE + STUB
com_off = arm_m * (reach * 0.65) / M      # arm mass is centred about 65 percent of the way out
margin = OVERALL_W / 2 - WHEEL_W / 2 - com_off
W = M * 9.81
print(f"total mass {M:.1f} kg; boom out sideways shifts the centre of mass about {com_off:.0f} mm; margin to wheel contact {margin:.0f} mm")
print(f"robot weight {W:.0f} N: the wheels lift if the probe pushes up with about {W:.0f} N or more; planned 5 to 20 N = {5/W*100:.0f} to {20/W*100:.0f}%")

# shoulder joint: everything held level and fully out, plus 10 N probe push level
arm_total = MASS["boom_a"] + MASS["pitch_drive"]
sh_hold = (arm_total * 0.075 + MASS["stage1"] * (L1 + 75) / 1000 + (MASS["stage2"] + MASS["telescope_drive"]) * (L1 + 200) / 1000
           + MASS["stage3"] * (L1 + 300) / 1000 + (MASS["head"] + MASS["probe"]) * (L1 + STAGE_L + STROKE + STUB) / 1000) * 9.81
print(f"shoulder holding moment, whole arm level and fully out: about {sh_hold:.1f} N m; plus a 10 N push at the tip: {sh_hold + 10 * (L1 + STAGE_L + STROKE + STUB) / 1000:.1f} N m")
Pz = fk({"shoulder_joint": math.radians(90), "pitch_joint": math.radians(90), "telescope_1_joint": STROKE_EACH / 1000, "head_tilt_joint": 0.0})
print(f"L-shape (first half up, second half level, pointing backward; yaw 180 deg turns it to the front): head axis x={Pz['head_link'][1][0]*1000:.0f} (radius from yaw axis {abs(Pz['head_link'][1][0]*1000 - YAW_X):.0f}) z={Pz['head_link'][1][2]*1000:.0f}")
Pw = fk({"shoulder_joint": math.radians(90), "pitch_joint": math.radians(0), "telescope_1_joint": 0.0, "head_tilt_joint": 0.0})
print(f"first half up, second half folded: probe tip z={Pw['probe_tcp'][1][2]*1000:.0f} mm (reaches into a 250 mm gap)")

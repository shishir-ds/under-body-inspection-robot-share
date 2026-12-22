"""Static stability sweep: centre of mass of the whole URDF versus the wheel contact rectangle, over arm poses.
Reuses fk() from check.py. Optional probe force Fz (N, up on the robot = push on the car, tip) is added as a moment."""
import io, math, contextlib, runpy
import numpy as np
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path(__file__.rsplit("/", 1)[0] + "/check.py")
fk, links, P = g["fk"], g["links"], g["P0"]
from params import *
rpy_to_R = g["rpy_to_R"]

def com(q):
    poses = fk(q); m_tot, c = 0.0, np.zeros(3)
    for n, l in links.items():
        i = l.find("inertial")
        if i is None: continue
        m = float(i.find("mass").get("value")); R, p = poses[n]
        o = i.find("origin"); off = np.array([float(a) for a in o.get("xyz").split()]) if o is not None else np.zeros(3)
        c += m * (p + R @ off); m_tot += m
    return c / m_tot, m_tot, poses

# support polygon: wheel contact patches (centres +-WHEEL_X, +-WHEEL_Y; patch width WHEEL_W)
hx, hy = WHEEL_X / 1000, (WHEEL_Y + WHEEL_W / 2) / 1000
def margin(c):
    """smallest distance (mm) from the CoM ground point to the edge of the wheel rectangle (negative = tips)."""
    return min(hx - abs(c[0]), hy - abs(c[1])) * 1000

worst = (1e9, None)
rows = []
for yaw in np.radians(np.linspace(0, 360, 25)[:-1]):
    for sh in np.radians([0, 30, 60, 90, 110]):
        for pitch in np.radians([0, 50, 100]):
            if sh + pitch > math.pi: continue
            for ext in (0, STROKE_EACH / 1000):
                q = {"yaw_joint": yaw, "shoulder_joint": sh, "pitch_joint": pitch, "telescope_1_joint": ext}
                c, M, _ = com(q); mg = margin(c)
                rows.append((mg, math.degrees(yaw), math.degrees(sh), math.degrees(pitch), ext * 1000))
                if mg < worst[0]: worst = (mg, rows[-1])
c0, M, _ = com({})
print(f"URDF mass {M:.1f} kg; folded CoM x={c0[0]*1000:.0f} y={c0[1]*1000:.0f} z={c0[2]*1000:.0f} mm; margin to tipping {margin(c0):.0f} mm")
print(f"{len(rows)} poses swept (yaw, shoulder 0-110, elbow 0-100, extension 0/125 mm per stage, shoulder+elbow <= 180)")
mg, (_, yw, sh, pt, ex) = worst
print(f"worst margin {mg:.0f} mm at yaw {yw:.0f}, shoulder {sh:.0f}, elbow {pt:.0f}, extension {ex:.0f} mm each stage")
print(f"poses with margin < 50 mm: {sum(r[0] < 50 for r in rows)}; tipping (<0): {sum(r[0] < 0 for r in rows)}")
# tipping probe push: push up on the car with force F at the tip -> lifts wheels when F*dx > M g * margin; worst-case lever in that pose
q = {"yaw_joint": math.radians(yw), "shoulder_joint": math.radians(sh), "pitch_joint": math.radians(pt), "telescope_1_joint": ex / 1000}
c, M, poses = com(q)
print(f"in that pose: weight {M*9.81:.0f} N, CoM ground point ({c[0]*1000:.0f}, {c[1]*1000:.0f}) mm")

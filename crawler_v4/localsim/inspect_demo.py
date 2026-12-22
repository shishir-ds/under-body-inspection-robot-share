"""Inspection demo: robot inspects a car underbody with all head sensors.

Builds the inspect scene (robot + representative underbody + rust spots),
positions the robot under a chosen rust spot with the boom vertical, then:
  - reads the laser and ultrasonic rangefinders (distance up to the underbody),
  - raises the boom until the probe contacts the rust spot and reports the
    contact force, the passive gimbal angles, and that the wheels stay planted,
  - lists the RGB / thermal cameras (view them live in the viewer).

Run from anywhere:  python3 localsim/inspect_demo.py [rust_spot_name]
"""
import sys
import numpy as np
import mujoco
import build_mjcf

TARGET = sys.argv[1] if len(sys.argv) > 1 else "rust_pan_center"

build_mjcf.patch_urdf()
_, SPOTS = build_mjcf.build(inspect=True)
M = mujoco.MjModel.from_xml_path(str(build_mjcf.INSPECT_SCENE))
D = mujoco.MjData(M)

def aid(n):  return mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
def qadr(n): return M.jnt_qposadr[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_JOINT, n)]
def sensor(n):
    i = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_SENSOR, n)
    return D.sensordata[M.sensor_adr[i]]

base_q = M.jnt_qposadr[M.body_jntadr[
    mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]
plunger_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "probe_plunger_link")
plunger_geoms = {g for g in range(M.ngeom) if M.geom_bodyid[g] == plunger_body}
spot_geom = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_GEOM, TARGET)

# Overhead-inspection posture: boom low (shoulder 30 deg) with the head tilted
# 60 deg so the probe points straight up at the underbody. (A vertical boom
# reaches 436-686 mm - far above any underbody - so it is the wrong posture
# here.) Telescope then sets the tip height over the 253-377 mm band.
POSTURE = dict(pos_shoulder_joint=np.deg2rad(30), pos_pitch_joint=0.0,
               pos_head_tilt_joint=np.deg2rad(60))

def hold(**extra):
    for k, v in {**POSTURE, **extra}.items():
        D.ctrl[aid(k)] = v

def align_base_under_spot():
    """Teleport the base in x,y so the probe tip sits under the target spot."""
    t = tip_xyz()
    D.qpos[base_q] += sx - t[0]
    D.qpos[base_q + 1] += sy - t[1]

def settle(n):
    for _ in range(n):
        mujoco.mj_step(M, D)

def tip_xyz():
    g = min(plunger_geoms)
    p = D.geom_xpos[g].copy()
    p[2] += M.geom_size[g][1]          # top of the plunger cylinder
    return p

def probe_force():
    tot = 0.0; c6 = np.zeros(6)
    for i in range(D.ncon):
        c = D.contact[i]
        if spot_geom in (c.geom1, c.geom2) and \
           (c.geom1 in plunger_geoms or c.geom2 in plunger_geoms):
            mujoco.mj_contactForce(M, D, i, c6)
            tot += abs(c6[0])
    return tot

def wheel_force():
    floor = [g for g in range(M.ngeom) if M.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE]
    wb = {mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, f"wheel_{w}")
          for w in ("front_left", "front_right", "rear_left", "rear_right")}
    tot = 0.0; c6 = np.zeros(6)
    for i in range(D.ncon):
        c = D.contact[i]
        if (c.geom1 in floor or c.geom2 in floor) and \
           (M.geom_bodyid[c.geom1] in wb or M.geom_bodyid[c.geom2] in wb):
            mujoco.mj_contactForce(M, D, i, c6)
            tot += abs(c6[0])
    return tot

# ---- place the robot under the target rust spot, boom folded ----
sx, sy, sz = SPOTS[TARGET]
D.qpos[base_q:base_q + 3] = [0, 0, 0.06]
D.qpos[base_q + 3] = 1
hold(pos_telescope_1_joint=0.0)
settle(1500)
align_base_under_spot()
settle(1000)

print(f"=== Inspecting '{TARGET}' at (x={sx*1000:.0f}, y={sy*1000:.0f}, "
      f"probe target z={sz*1000:.0f} mm) ===\n")

# ---- 1. non-contact sensing: raise the head, watch the rangefinders close in ----
print("Rangefinders as the head rises toward the underbody:")
print(f"{'telescope (mm)':>14} | {'tip z (mm)':>10} | {'laser (mm)':>10} | {'ultrasonic (mm)':>15}")
tel = 0.0
while tel <= 0.125 + 1e-9:
    hold(pos_telescope_1_joint=tel)
    settle(900)
    align_base_under_spot()            # re-centre: the tip moves in x as it rises
    settle(400)
    tz = tip_xyz()[2]
    print(f"{tel*1000:>14.0f} | {tz*1000:>10.0f} | "
          f"{sensor('laser_range')*1000:>10.1f} | {sensor('ultrasonic_range')*1000:>15.1f}")
    if tz > sz - 0.006:                # tip ~6 mm below disc: stop before contact
        break
    tel += 0.01

# ---- 2. probe contact: press the spring-loaded probe by extending further ----
print("\nProbe press (arm pushes the sleeve up; the probe spring sets the force):")
print(f"{'telescope (mm)':>14} | {'probe force (N)':>15} | {'spring squeeze (mm)':>18} | "
      f"{'wheels (N)':>10}")
for extra in (0.004, 0.006, 0.008, 0.010):
    hold(pos_telescope_1_joint=tel + extra)
    settle(1200)
    align_base_under_spot()
    settle(600)
    squeeze = D.qpos[qadr("probe_joint")] * 1000
    print(f"{(tel+extra)*1000:>14.0f} | {probe_force():>15.1f} | {squeeze:>18.2f} | "
          f"{wheel_force():>10.1f}")
gp = np.degrees(D.qpos[qadr("probe_gimbal_pitch_joint")])
gy = np.degrees(D.qpos[qadr("probe_gimbal_yaw_joint")])
print(f"  passive gimbal pitch / yaw : {gp:+.2f} / {gy:+.2f} deg  (+-10 limit)")
print(f"  (planned press 5-20 N; wheels lift at ~129 N)")

# ---- 3. cameras available for live viewing ----
cams = [mujoco.mj_id2name(M, mujoco.mjtObj.mjOBJ_CAMERA, i) for i in range(M.ncam)]
print(f"\nCameras (select in the viewer): {', '.join(cams)}")
print(f"Other rust-spot targets: {', '.join(k for k in SPOTS if k != TARGET)}")
print("View the scene: mjpython localsim/sim_view.py inspect")

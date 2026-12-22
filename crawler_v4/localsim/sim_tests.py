"""Physics checks for crawler_v4 in MuJoCo (step 3 of the project notes next-steps).

  A. settle on floor folded  -> rests upright, stable
  B. drive wheels forward     -> moves, stays upright
  C. arm raised worst pose    -> does NOT tip (cross-check stability.py)
  D. probe push into floor     -> probe normal force vs the 129 N wheel-lift limit

Run after build_mjcf.py. Prints a short report; no GUI.

Note: robot self-collision is disabled in the MuJoCo model (the nested
telescope tubes overlap by design); self-collision is checked by
analysis/collide.py instead. Robot-vs-floor collision stays on.
"""
from pathlib import Path
import numpy as np
import mujoco

SCENE = Path(__file__).resolve().parents[1] / "model" / "crawler_v4_scene.xml"
M = mujoco.MjModel.from_xml_path(str(SCENE))
D = mujoco.MjData(M)

def jid(name):  # joint id
    return mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_JOINT, name)
def qadr(name):
    return M.jnt_qposadr[jid(name)]
def aid(name):
    return mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
def gid(name):
    return mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_GEOM, name)

BASE_Q = M.jnt_qposadr[M.body_jntadr[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]

ARM = ["yaw_joint", "shoulder_joint", "pitch_joint",
       "telescope_1_joint", "head_tilt_joint"]   # probe_joint is a passive spring
WHEELS = ["vel_wheel_front_left_joint", "vel_wheel_front_right_joint",
          "vel_wheel_rear_left_joint", "vel_wheel_rear_right_joint"]

def reset(base_z=0.06):
    mujoco.mj_resetData(M, D)
    D.qpos[BASE_Q:BASE_Q+3] = [0, 0, base_z]
    D.qpos[BASE_Q+3:BASE_Q+7] = [1, 0, 0, 0]

def set_arm(**targets):
    """Set position-actuator targets (rad or m) for named arm joints."""
    for j in ARM:
        a = aid("pos_" + j)
        D.ctrl[a] = targets.get(j, 0.0)

def settle(steps, drive=0.0):
    for j in WHEELS:
        D.ctrl[aid(j)] = drive
    for _ in range(steps):
        mujoco.mj_step(M, D)

def base_pose():
    p = D.qpos[BASE_Q:BASE_Q+3].copy()
    quat = D.qpos[BASE_Q+3:BASE_Q+7]
    # tilt of body z-axis from world z
    R = np.zeros(9); mujoco.mju_quat2Mat(R, quat); R = R.reshape(3, 3)
    tilt_deg = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
    return p, tilt_deg

def probe_contact_force():
    """Total normal force (N) on the probe plunger/tcp against the floor."""
    floor = gid("")  # plane has no name; find by type
    plane_ids = [g for g in range(M.ngeom) if M.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE]
    probe_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "probe_plunger_link")
    total = 0.0
    c6 = np.zeros(6)
    for i in range(D.ncon):
        con = D.contact[i]
        b1 = M.geom_bodyid[con.geom1]; b2 = M.geom_bodyid[con.geom2]
        g_on_plane = con.geom1 in plane_ids or con.geom2 in plane_ids
        g_on_probe = probe_body in (b1, b2)
        if g_on_plane and g_on_probe:
            mujoco.mj_contactForce(M, D, i, c6)
            total += abs(c6[0])  # normal component
    return total

def wheel_normal_force():
    plane_ids = [g for g in range(M.ngeom) if M.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE]
    wheel_bodies = {mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, f"wheel_{w}")
                    for w in ("front_left", "front_right", "rear_left", "rear_right")}
    total = 0.0; c6 = np.zeros(6)
    for i in range(D.ncon):
        con = D.contact[i]
        b1 = M.geom_bodyid[con.geom1]; b2 = M.geom_bodyid[con.geom2]
        if (con.geom1 in plane_ids or con.geom2 in plane_ids) and (b1 in wheel_bodies or b2 in wheel_bodies):
            mujoco.mj_contactForce(M, D, i, c6)
            total += abs(c6[0])
    return total

print("=== A. settle folded on floor ===")
reset(); set_arm(); settle(1500)
p, tilt = base_pose()
print(f"base x={p[0]*1000:.0f} y={p[1]*1000:.0f} z={p[2]*1000:.0f} mm; body tilt {tilt:.2f} deg "
      f"-> {'UPRIGHT/stable' if tilt < 5 else 'TIPPED'}")
print(f"wheel normal force total = {wheel_normal_force():.1f} N (expect ~131 N = weight)")

print("\n=== B. drive forward 2 s (wheels 10 rad/s) ===")
reset(); set_arm(); settle(800)         # settle first
x0 = D.qpos[BASE_Q]
settle(1000, drive=10.0)                # 2 s at dt=0.002
p, tilt = base_pose()
print(f"travelled {(D.qpos[BASE_Q]-x0)*1000:.0f} mm in x; body tilt {tilt:.2f} deg "
      f"-> {'stayed upright' if tilt < 10 else 'TIPPED'}")

print("\n=== C. arm raised, worst stability.py pose (yaw 180, shoulder/elbow 0, extended) ===")
reset();
set_arm(yaw_joint=np.pi, shoulder_joint=0.0, pitch_joint=0.0,
        telescope_1_joint=0.125, head_tilt_joint=0.0)
settle(2500)
p, tilt = base_pose()
print(f"body tilt {tilt:.2f} deg, base z={p[2]*1000:.0f} mm "
      f"-> {'did NOT tip (matches stability.py)' if tilt < 10 else 'TIPPED'}")

print("\n=== D. probe push-UP against car underbody: ramp force, find wheel lift-off ===")
print("    (probe presses up on the underbody; reaction tends to unload/lift wheels)")
probe_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "probe_plunger_link")
print(f"{'applied up (N)':>14} | {'wheel force (N)':>15} | {'body tilt deg':>13}")
for Fup in [0, 20, 40, 60, 80, 100, 120, 129, 140, 160]:
    # boom vertical, arm up, fully extended so the probe reaches the underbody
    reset(base_z=0.06)
    set_arm(shoulder_joint=np.deg2rad(90), pitch_joint=0.0,
            telescope_1_joint=0.125, head_tilt_joint=0.0)
    settle(1200)                                   # reach the pose, settle
    D.xfrc_applied[probe_body, 2] = Fup            # world +z force at probe body
    settle(800)
    fw = wheel_normal_force(); _, tilt = base_pose()
    lift = " <- WHEELS LIFT" if fw < 5 else ""
    print(f"{Fup:>14} | {fw:>15.1f} | {tilt:>13.2f}{lift}")
    D.xfrc_applied[probe_body, 2] = 0.0
print("  (design claim from check.py: wheels lift at ~129 N; planned push only 5-20 N)")

"""Interactive MuJoCo viewer for the crawler.

macOS needs mjpython (ships with the mujoco pip package):
    source .venv/bin/activate
    mjpython sim_view.py            # MANUAL: you drive via the Control sliders
    mjpython sim_view.py drive      # one gentle startup nudge, then it's manual
    mjpython sim_view.py pin        # MANUAL + chassis pinned to the world
    mjpython sim_view.py inspect    # load the car underbody + sensors scene

Inspect mode adds a representative car underbody above the robot with
rust-prone spots, plus the head cameras (rgb_cam, thermal_cam - cycle to them
with the viewer's camera control) and the laser/ultrasonic rangefinders. Use
the arm sliders to point the sensors up at the underbody (boom ~30 deg,
head tilt ~60 deg points the probe straight up).

Manual mode is the default: the script never touches the controls, so open
the "Control" panel (right side of the window) and drag the sliders. The six
pos_* sliders set arm joint angles / extensions; the four vel_* sliders set
each wheel's speed (rad/s) - set all four the same to drive straight, or
left vs right differently to turn. Set them back to 0 to stop.

'drive' only sets the wheels spinning once at startup; after that it is fully
manual like every other mode - set the vel_* sliders to 0 to stop. The robot
never drives on its own.

Pin mode holds the chassis rigidly fixed so you can pose the arm with no
base motion. (On a free base, moving the arm shifts the centre of mass and
the chassis settles a millimetre or two to a new contact equilibrium - real,
but distracting while studying arm kinematics.)

The camera follows the robot in every mode, so it will not drive out of
view. In the window: double-click a body then ctrl-drag to push it, space to
pause. Ctrl-C in the terminal to quit.
"""
import sys
import time
from pathlib import Path
import numpy as np
import mujoco
import mujoco.viewer

args = set(sys.argv[1:])
DRIVE = "drive" in args
PIN = "pin" in args
INSPECT = "inspect" in args            # load the car-underbody + sensors scene

if INSPECT:
    import build_mjcf
    build_mjcf.patch_urdf()
    build_mjcf.build(inspect=True)
    SCENE = build_mjcf.INSPECT_SCENE
else:
    SCENE = Path(__file__).resolve().parents[1] / "model" / "crawler_v4_scene.xml"
M = mujoco.MjModel.from_xml_path(str(SCENE))
D = mujoco.MjData(M)

# place the chassis just above the floor so it settles onto the wheels
base_qadr = M.jnt_qposadr[M.body_jntadr[
    mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]
base_dof = M.jnt_dofadr[M.body_jntadr[
    mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]
D.qpos[base_qadr:base_qadr + 3] = [0, 0, 0.06]
D.qpos[base_qadr + 3:base_qadr + 7] = [1, 0, 0, 0]
base_pose0 = D.qpos[base_qadr:base_qadr + 7].copy()

wheels = [mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_ACTUATOR, "vel_" + w)
          for w in ("wheel_front_left_joint", "wheel_front_right_joint",
                    "wheel_rear_left_joint", "wheel_rear_right_joint")]

base_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")

with mujoco.viewer.launch_passive(M, D) as viewer:
    if PIN:
        mode, hint = " (pinned base)", "drag the Control sliders to pose the arm"
    elif DRIVE:
        mode, hint = " (drive nudge)", "wheels nudged once; sliders are yours, 0 to stop"
    else:
        mode, hint = " (manual)", "open the Control panel and drag the sliders"
    print(f"viewer open{mode}: {hint}. Ctrl-C to quit")

    # Camera follows the robot in every mode so it never leaves the view.
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = base_body
    viewer.cam.distance = 1.5

    # Wheels are ALWAYS yours. Nothing in the loop writes the wheel control, so
    # the robot never moves on its own and the vel_* sliders always work.
    # 'drive' only gives a single gentle nudge at startup (override/zero it any
    # time with the sliders); every other mode leaves the wheels at 0.
    for w in wheels:
        D.ctrl[w] = 4.0 if (DRIVE and not PIN) else 0.0

    # Pace the loop to wall-clock time and render at ~60 FPS. Without this the
    # sim runs flat out, starving the UI (flicker, unresponsive controls).
    FRAME = 1.0 / 60.0
    substeps = max(1, round(FRAME / M.opt.timestep))
    while viewer.is_running():
        t0 = time.time()
        for _ in range(substeps):
            mujoco.mj_step(M, D)
            if PIN:                        # hold the chassis rigidly fixed
                D.qpos[base_qadr:base_qadr + 7] = base_pose0
                D.qvel[base_dof:base_dof + 6] = 0.0
        viewer.sync()
        rem = FRAME - (time.time() - t0)
        if rem > 0:
            time.sleep(rem)

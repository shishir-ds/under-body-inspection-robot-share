"""Build a MuJoCo simulation model from crawler_v4.urdf.

URDF is a kinematic/visual description; it needs these additions to simulate:
  1. a tiny inertia on probe_gimbal_a_link so the passive +-10 deg gimbal can
     be kept as real (compliant) joints - MuJoCo rejects massless moving bodies;
  2. a free joint on base_link so the robot can rest/tip on a floor;
  3. a ground plane + light;
  4. an equality constraint telescope_2 = telescope_1 (URDF <mimic>, which
     MuJoCo ignores);
  5. actuators: position servos on the arm joints + probe, velocity on wheels;
  6. (inspect mode only) a car-underbody plate the probe can press against.

Writes crawler_v4_sim.urdf (patched) and, by default, crawler_v4_scene.xml.
build(inspect=True) instead writes crawler_v4_inspect.xml with the underbody.
"""
from pathlib import Path
import mujoco

MODEL = Path(__file__).resolve().parents[1] / "model"
URDF = MODEL / "crawler_v4.urdf"
SIM_URDF = MODEL / "crawler_v4_sim.urdf"
SCENE = MODEL / "crawler_v4_scene.xml"
INSPECT_SCENE = MODEL / "crawler_v4_inspect.xml"

ARM_JOINTS = ["yaw_joint", "shoulder_joint", "pitch_joint",
              "telescope_1_joint", "head_tilt_joint", "probe_joint"]
WHEEL_JOINTS = ["wheel_front_left_joint", "wheel_front_right_joint",
                "wheel_rear_left_joint", "wheel_rear_right_joint"]
GIMBAL_JOINTS = ["probe_gimbal_pitch_joint", "probe_gimbal_yaw_joint"]


def patch_urdf():
    # Give the one massless moving link (probe_gimbal_a_link) a tiny inertial so
    # the passive gimbal stays as real revolute joints instead of being welded.
    # (The sleeve mass fuses into gimbal_b via its fixed joint, so only
    # gimbal_a needs this.)
    txt = URDF.read_text()
    tiny = ('<inertial><mass value="0.001"/>'
            '<inertia ixx="1e-7" ixy="0" ixz="0" iyy="1e-7" iyz="0" izz="1e-7"/>'
            '</inertial>')
    txt = txt.replace('<link name="probe_gimbal_a_link"/>',
                      f'<link name="probe_gimbal_a_link">{tiny}</link>')
    SIM_URDF.write_text(txt)
    print(f"patched -> {SIM_URDF.name} (passive gimbal kept, gimbal_a given tiny inertia)")


# head-frame sensor offsets (metres), all sensing along the head +x axis
HEAD_SENSORS = {"rgb": (0.008, -0.038, 0.0), "thermal": (0.009, -0.020, 0.0),
                "laser": (0.006, 0.020, 0.0), "mic": (0.007, 0.036, 0.0)}
CAM_QUAT = [0.70710678, 0.0, -0.70710678, 0.0]   # camera -z -> head +x (view fwd)
RAY_QUAT = [0.70710678, 0.0, 0.70710678, 0.0]    # site  +z -> head +x (rangefinder)


def _add_head_sensors(spec):
    """RGB + thermal cameras and laser + ultrasonic rangefinders on the head."""
    head = spec.body("head_link")
    # onboard inspection lamp next to the cameras (real robots light the scene;
    # the head works in the shadow under the car). Points along head +x.
    lamp = head.add_light()
    lamp.name = "head_lamp"
    lamp.pos = [0.01, 0.0, 0.0]
    lamp.dir = [1.0, 0.0, 0.0]
    lamp.diffuse = [1.0, 1.0, 1.0]
    lamp.specular = [0.5, 0.5, 0.5]
    lamp.attenuation = [1.0, 0.0, 0.0]       # constant: close-up stays lit
    # (MuJoCo shading is flat/diagnostic; photoreal RGB is the Isaac phase.)
    for cam in ("rgb", "thermal"):
        c = head.add_camera()
        c.name = cam + "_cam"
        c.pos = list(HEAD_SENSORS[cam])
        c.quat = CAM_QUAT
        c.fovy = 90.0                         # wide: the camera works up close
    for rng in ("laser", "mic"):
        s = head.add_site()
        s.name = rng + "_site"
        s.pos = list(HEAD_SENSORS[rng])
        s.quat = RAY_QUAT
        s.size = [0.004, 0, 0]
    # rangefinder sensors are injected as XML in build() (the add_sensor API
    # needs fiddly intprm defaults); the sites above are their mount points.


RANGEFINDER_XML = (
    "  <sensor>\n"
    '    <rangefinder name="laser_range" site="laser_site"/>\n'
    '    <rangefinder name="ultrasonic_range" site="mic_site"/>\n'
    "  </sensor>\n")


def build(inspect=False):
    spec = mujoco.MjSpec.from_file(str(SIM_URDF))

    # defaults for nicer contacts
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    # lift the ambient/headlight so the underbody (in shadow under the car) is
    # legible when rendered or viewed - represents shop-light bounce. (MuJoCo
    # shading is still flat; photoreal is the Isaac phase.)
    spec.visual.headlight.ambient = [0.4, 0.4, 0.4]
    spec.visual.headlight.diffuse = [0.5, 0.5, 0.5]

    # Disable self-collision among the robot's own links. The telescoping
    # stages are nested boxes that overlap by design (tubes inside tubes), so
    # treating them as solid contacts would jam the boom. Self-collision is
    # checked analytically by analysis/collide.py instead. Bitmask rule: two
    # geoms collide iff (contype1 & conaffinity2) or (contype2 & conaffinity1).
    # Robot links get contype 0 so link-vs-link never collides; the floor (and
    # any future environment geom) gets contype 1 so it still hits the links.
    for g in spec.geoms:
        g.contype, g.conaffinity = 0, 1

    # ground plane + light
    world = spec.worldbody
    world.add_light(pos=[0, 0, 2.0], dir=[0, 0, -1])
    floor = world.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1],
                           rgba=[0.8, 0.85, 0.9, 1.0])
    floor.contype, floor.conaffinity = 1, 1

    # inspect mode: a representative car underbody above the robot + the
    # head sensors (cameras to view, rangefinders for laser/ultrasonic).
    spots = {}
    if inspect:
        import underbody
        spots = underbody.add_underbody(spec)
        _add_head_sensors(spec)

    # free joint on the base so the chassis can rest/tip on the floor
    base = spec.body("base_link")
    base.add_freejoint()

    # passive +-10 deg probe gimbal: light centring spring + damping so it
    # self-aligns to a surface under contact but returns to centre when free.
    # Centring spring must hold the ~0.35 kg probe against gravity in any
    # posture (gravity torque ~0.07 N*m) yet still comply to a surface under a
    # 5-20 N press. ~2 N*m/rad keeps the free sag to a couple of degrees.
    for j in GIMBAL_JOINTS:
        jt = spec.joint(j)
        jt.stiffness = [2.0, 0.0, 0.0]    # N*m/rad centring (hinge uses [0])
        jt.damping = [0.5, 0.0, 0.0]      # heavier: keep the sprung probe from
                                          # ringing when the head tilts

    # The thickness probe is spring-loaded (6 mm stroke): the tip rests extended
    # and the arm presses the sleeve into the surface, compressing the plunger.
    # The spring force is the contact force, so probe_joint is PASSIVE (no
    # actuator) with a spring: ~3000 N/m gives ~5-20 N over the first few mm.
    pj = spec.joint("probe_joint")
    pj.stiffness = [3000.0, 0.0, 0.0]     # N/m
    pj.damping = [60.0, 0.0, 0.0]         # near-critical for the 0.05 kg plunger

    # Reflected rotor/gear inertia (armature) on the arm joints. This is real
    # for geared joints and it raises the effective inertia floor so a light
    # joint (the head tilt, bare inertia ~1e-4) can be stiff enough to hold its
    # load without the servo going numerically unstable at the 2 ms step.
    for j in ("yaw_joint", "shoulder_joint", "pitch_joint", "head_tilt_joint"):
        spec.joint(j).armature = 0.01

    # Physical joint damping. Beyond the servo's velocity feedback, the arm's
    # own flexibility (the compliant telescope mimic constraint + the sprung
    # probe) makes yaw ring as a 2-mass resonance that servo gains alone can't
    # settle. A real geared joint has this damping anyway.
    for j, c in (("yaw_joint", 5.0), ("shoulder_joint", 2.0),
                 ("pitch_joint", 1.0), ("head_tilt_joint", 0.3)):
        spec.joint(j).damping = [c, 0.0, 0.0]

    # mimic: telescope_2 follows telescope_1 (q2 = 1*q1)
    eq = spec.add_equality()
    eq.type = mujoco.mjtEq.mjEQ_JOINT
    eq.name1 = "telescope_2_joint"
    eq.name2 = "telescope_1_joint"
    eq.data[:5] = [0.0, 1.0, 0.0, 0.0, 0.0]
    eq.solref = [0.005, 1.0]   # stiff coupling so stage 2 tracks stage 1 tightly

    # actuators: position servos on arm + probe, velocity on wheels.
    # Gains are stiff enough that steady-state droop (load/kp) is negligible:
    # a leadscrew-driven joint holds position. Prismatic joints are in N/m so
    # they need a much larger number than the revolute joints in N*m/rad.
    # ctrlrange gives the viewer sliders a usable range: arm position
    # actuators span their joint limits, wheel velocity actuators +-30 rad/s.
    jrange = {jt.name: list(jt.range) for jt in spec.joints}
    PRISMATIC = {"telescope_1_joint"}
    arm_act = {}                              # joint -> (actuator handle, kp)
    # probe_joint is a passive spring (above), not actuated
    for j in [a for a in ARM_JOINTS if a != "probe_joint"]:
        a = spec.add_actuator()
        a.name = "pos_" + j
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.target = j
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        kp = 1.0e4 if j in PRISMATIC else 3.0e3  # N/m vs N*m/rad
        a.gainprm[0] = kp
        a.biasprm[1] = -kp
        a.biasprm[2] = -2.0 * (kp ** 0.5)  # provisional; retuned below
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.ctrlrange = jrange.get(j, [-3.14159, 3.14159])
        arm_act[j] = (a, kp)
    for j in WHEEL_JOINTS:
        a = spec.add_actuator()
        a.name = "vel_" + j
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.target = j
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        kv = 5.0
        a.gainprm[0] = kv
        a.biasprm[2] = -kv
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.ctrlrange = [-30.0, 30.0]

    model = spec.compile()

    # Per-joint servo gains. A fixed kp on every joint is wrong: kp=3000 on the
    # head's tiny inertia (~1e-4) gives a ~5000 rad/s servo that the 2 ms step
    # cannot resolve -> it goes unstable and rings; the same kp on the big yaw
    # inertia is under-damped. Instead set kp and the velocity gain from each
    # joint's measured inertia J = M[i,i] (via mj_mulM, pure inertia) so every
    # revolute joint shares one natural frequency OMEGA and damping ZETA:
    #   kp = J*OMEGA^2 ,  kv = 2*ZETA*J*OMEGA .
    # The telescope keeps its stiff position-hold gain; only its damping is set.
    import numpy as np
    d = mujoco.MjData(model)
    def _qadr(n): return model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
    d.qpos[_qadr("telescope_1_joint")] = 0.06      # mid extension (mid inertia)
    mujoco.mj_forward(model, d)
    OMEGA = 55.0                              # rad/s: fast, well below the step limit
    ZETA = 1.1                                # slightly over-damped: no overshoot
    e = np.zeros(model.nv); col = np.zeros(model.nv)
    for j, (handle, kp0) in arm_act.items():
        dof = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]
        e[:] = 0.0; e[dof] = 1.0
        mujoco.mj_mulM(model, d, col, e)      # col = M @ e_dof ; col[dof] = M[dof,dof]
        Jeff = max(col[dof], 1e-9)
        if j == "telescope_1_joint":          # keep the stiff leadscrew hold
            handle.biasprm[2] = -2.0 * ZETA * (kp0 * Jeff) ** 0.5
        else:
            kp = Jeff * OMEGA ** 2
            handle.gainprm[0] = kp
            handle.biasprm[1] = -kp
            handle.biasprm[2] = -2.0 * ZETA * Jeff * OMEGA
    model = spec.compile()                    # recompile with the tuned gains

    xml = spec.to_xml()
    if inspect:                              # add the rangefinder sensors
        xml = xml.replace("</mujoco>", RANGEFINDER_XML + "</mujoco>")
        model = mujoco.MjModel.from_xml_string(xml)
    out = INSPECT_SCENE if inspect else SCENE
    print(f"compiled: nbody={model.nbody} nu={model.nu} neq={model.neq} "
          f"ngeom={model.ngeom} ncam={model.ncam} nsensor={model.nsensor}")
    print(f"total mass = {sum(model.body_mass):.3f} kg")
    out.write_text(xml)
    print(f"wrote -> {out.name}")
    return model, spots


if __name__ == "__main__":
    patch_urdf()
    build()

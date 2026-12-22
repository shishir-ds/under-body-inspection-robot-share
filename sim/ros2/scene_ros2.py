"""Isaac Sim scene (garage + XUV700-style underbody + crawler_v5) with a ROS 2 bridge written in plain rclpy (the rclpy bundled with Isaac, extension isaacsim.ros2.core).
Ground truth comes from the simulator. The base is moved kinematically from /cmd_vel (no wheel physics), the arm holds a folded posture.
Publishes:  /clock  /gt_tf (world -> every link, ground truth; not /tf, so Nav2 can own the TF tree)  /joint_states  /odom_gt  /wheel_odom (noisy dead reckoning)  /imu/data
            /front_camera/image_raw  /up_camera_front/image_raw  /up_camera_rear/image_raw  /head_rgb/image_raw  /head_rgb/depth  /head_tof/range (8x8)  /front_tof /front_left_tof /front_right_tof /up_tof_front /up_tof_rear (8x8 ToF for the autonomous stack)  + camera_info
Subscribes: /cmd_vel (geometry_msgs/Twist: linear.x m/s, angular.z rad/s)
Env: DEMO=1 drives forward by itself; DURATION=<s> stops after that many seconds of sim time (0 = run until killed); SAVE_EVERY=<camera frames> writes PNGs to /output/ros_scene (0 = off).
Run:  sim/container/dev_container.sh run sim/ros2/scene_ros2.py -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib"""
import sys, os, re, json, math, time
sys.stdout.reconfigure(line_buffering=True); sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
sys.path.append("/robot/sim/ros2/auto"); import sensors as S
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
import omni.kit.app
omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.core", True)
import numpy as np, torch, warp as wp
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors.camera import Camera, CameraCfg
from isaaclab.utils.math import matrix_from_quat, quat_from_matrix
from isaaclab_physx.renderers import IsaacRtxRendererCfg
from pxr import Gf, UsdGeom, UsdLux
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo, JointState, Imu, Range
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

DEMO, DURATION, SAVE_EVERY = bool(os.environ.get("DEMO")), float(os.environ.get("DURATION", "0")), int(os.environ.get("SAVE_EVERY", "0"))
OUT = "/output/ros_scene"; os.makedirs(OUT, exist_ok=True)
VIDF = float(os.environ.get("VIDF", "0")); VOUT = "/output/vid_frames"; vid_next = 0.0      # VIDF=<s>: every s sim seconds save chase / up / front camera JPEGs for the video
if VIDF: os.makedirs(VOUT, exist_ok=True)
ROBOT_USD = "/output/crawler_v5_isaac_usd/crawler_v5_isaac/crawler_v5_isaac.usda"
data = json.load(open("/robot/sim/scene/underbody_geoms.json"))
T = lambda x: x.torch if hasattr(x, "torch") else (wp.to_torch(x) if isinstance(x, wp.array) else x)
DT = 1 / 60
# scripted sequence shared by the localisation / map run (ARM_DEMO=1, driven by /cmd_vel from eval_loc.py) and the video mode: drive 0-16 s (ends mid-car, x about 0.3 m; further on the spare tyre hangs only 12 cm above the floor), stop, raise the arm 17-21 s, hold to 23 s, lower to 27 s
ARM_DEMO = bool(os.environ.get("ARM_DEMO"))
def arm_at(t):
    k = min(max((t - 17) / 4, 0), 1) if t < 23 else min(max((27 - t) / 4, 0), 1); k = k * k * (3 - 2 * k)
    return {"shoulder_joint": 0.5 * k, "pitch_joint": 0.3 * k, "telescope_1_joint": 0.08 * k}
PATH_V = [(0, 8, 0.20, 0.0), (8, 12, 0.20, 0.15), (12, 16, 0.20, -0.15)]      # (t0, t1, vx, wz); same table as localisation/eval_loc.py
def path_v(t):
    for t0, t1, vx, wz in PATH_V:
        if t0 <= t < t1: return vx, wz
    return 0.0, 0.0

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=DT, device="cuda:0"))
stage = sim.stage if hasattr(sim, "stage") else __import__("omni.usd").usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World"); UsdGeom.Xform.Define(stage, "/World/car"); UsdGeom.Xform.Define(stage, "/World/garage")

# ---------------- garage: floor, three walls, ceiling lights
SHAPES = []          # (kind, centre, rotation matrix local->world, half extents / (radius, half height)): used by the proximity ray casts
def box(path, size, pos, rgb):
    SHAPES.append(("box", np.array(pos, float), np.eye(3), np.array(size, float) / 2))
    c = UsdGeom.Cube.Define(stage, path); c.GetSizeAttr().Set(1.0); x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos)); x.AddScaleOp().Set(Gf.Vec3d(*size)); c.CreateDisplayColorAttr([Gf.Vec3f(*rgb)]); return c
box("/World/garage/floor", (14, 10, 0.1), (0, 0, -0.05), (0.42, 0.42, 0.44))
box("/World/garage/wall_back", (0.2, 10, 3.5), (7, 0, 1.75), (0.75, 0.75, 0.72)); box("/World/garage/wall_left", (14, 0.2, 3.5), (0, 5, 1.75), (0.75, 0.75, 0.72)); box("/World/garage/wall_right", (14, 0.2, 3.5), (0, -5, 1.75), (0.75, 0.75, 0.72))
box("/World/garage/lift_post_a", (0.25, 0.25, 2.0), (-1.1, 2.6, 1.0), (0.9, 0.55, 0.1)); box("/World/garage/lift_post_b", (0.25, 0.25, 2.0), (1.1, 2.6, 1.0), (0.9, 0.55, 0.1))   # a bit of clutter for localisation
box("/World/garage/toolbox", (0.6, 0.4, 0.8), (-4.0, -3.5, 0.4), (0.7, 0.1, 0.1))
UsdLux.DomeLight.Define(stage, "/World/garage/dome").CreateIntensityAttr(400.0)
for i, x in enumerate((-2.5, 0.0, 2.5)):
    L = UsdLux.RectLight.Define(stage, f"/World/garage/light_{i}"); L.CreateIntensityAttr(18000.0); L.CreateWidthAttr(0.5); L.CreateHeightAttr(5.0)
    UsdGeom.Xformable(L).AddTranslateOp().Set(Gf.Vec3d(x, 0, 3.3))

# ---------------- car underbody (boxes / cylinders from the MuJoCo layout; MuJoCo part names kept as prim names)
def col(g):
    n = g["name"]; r, gg, b = g["rgba"][:3]
    if n.startswith("rust"): return (0.45, 0.2, 0.08)
    if "wheel" in n or "spare_tyre" in n: return (0.03, 0.03, 0.03)
    return (r * 0.55 + 0.1, gg * 0.55 + 0.1, b * 0.55 + 0.1)
N_GARAGE = len(SHAPES); used = set()
for g in data["geoms"]:
    nm = re.sub(r"\W", "_", g["name"]) or "geom"; base = nm; k = 1
    while nm in used: nm = f"{base}_{k}"; k += 1
    used.add(nm); sx, sy, sz = g["size"][:3]
    if g["type"] == "box": prim = UsdGeom.Cube.Define(stage, f"/World/car/{nm}"); prim.GetSizeAttr().Set(1.0); scale = Gf.Vec3d(2 * sx, 2 * sy, 2 * sz)
    else: prim = UsdGeom.Cylinder.Define(stage, f"/World/car/{nm}"); prim.GetRadiusAttr().Set(sx); prim.GetHeightAttr().Set(2 * sy); scale = None
    w_, a_, b_, c_ = g["quat"]; SHAPES.append(("box" if g["type"] == "box" else "cyl", np.array(g["pos"], float), matrix_from_quat(torch.tensor([[a_, b_, c_, w_]], dtype=torch.float64))[0].numpy(), np.array([sx, sy, sz], float)))
    x = UsdGeom.Xformable(prim); x.AddTranslateOp().Set(Gf.Vec3d(*g["pos"])); w, qx, qy, qz = g["quat"]; x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, qx, qy, qz))
    if scale is not None: x.AddScaleOp().Set(scale)
    prim.CreateDisplayColorAttr([Gf.Vec3f(*col(g))])
print(f"[scene] {len(used)} underbody prims", flush=True)

# ---------------- underbody clutter: bolts, brackets, ribs, hangers on the downward faces, so visual odometry has something to track
# (a flat-shaded panel has no features; a real underbody never looks like that). Not added to the proximity ray shapes (visual only).
crng = np.random.default_rng(7); PAL = [(0.12, 0.12, 0.13), (0.55, 0.56, 0.58), (0.30, 0.17, 0.08), (0.05, 0.05, 0.05), (0.35, 0.36, 0.20), (0.62, 0.40, 0.12), (0.25, 0.27, 0.30)]
n_cl = 0; CLUTTER = []
for kind_, c_, R_, h_ in list(SHAPES[N_GARAGE:]):
    if kind_ != "box" or R_[2, 2] < 0.99: continue
    top_z = c_[2] + h_[2]; bot_z = c_[2] - h_[2]
    if bot_z > 0.45 or h_[0] * h_[1] * 4 < 0.02: continue
    for _ in range(min(int(h_[0] * h_[1] * 4 * 1200), 1500)):
        u, v = crng.uniform(-h_[0], h_[0]), crng.uniform(-h_[1], h_[1]); sz = crng.uniform(0.006, 0.03, 3); sz[2] = crng.uniform(0.004, 0.02)
        pos = (c_[0] + u, c_[1] + v, bot_z - sz[2] / 2); rgb = PAL[crng.integers(len(PAL))]; shade = crng.uniform(0.7, 1.2)
        box(f"/World/car/clutter_{n_cl}", tuple(sz), pos, tuple(min(1.0, q * shade) for q in rgb)); SHAPES.pop(); CLUTTER.append((pos, tuple(sz))); n_cl += 1
print(f"[scene] {n_cl} clutter prims", flush=True)
def _sh(sh): return [sh[0], [float(v) for v in sh[1]], [float(v) for v in np.asarray(sh[2]).ravel()], [float(v) for v in sh[3]]]
json.dump({"garage": [_sh(x) for x in SHAPES[:N_GARAGE]], "car": [_sh(x) for x in SHAPES[N_GARAGE:]], "clutter": [[[float(v) for v in p], [float(v) / 2 for v in z]] for p, z in CLUTTER]}, open("/output/scene_shapes.json", "w"))   # ground truth for scoring maps

# ---------------- robot (kinematic base, arm held folded)
START = (-2.8, 0.0, 0.0)          # x, y, heading (rad): in front of the car, facing it
cfg = ArticulationCfg(prim_path="/World/robot", spawn=sim_utils.UsdFileCfg(usd_path=ROBOT_USD), init_state=ArticulationCfg.InitialStateCfg(pos=(START[0], START[1], 0.06)),
                      actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=40.0)})
robot = Articulation(cfg)

# ---------------- cameras: (name, link, forward axis, down axis in the link frame, w, h, focal mm, data types)
CAMS = {
    "front_camera":    ("front_camera_link",    (1, 0, 0), (0, 0, -1), 640, 480, 14.0, ["rgb"]),
    "up_camera_front": ("up_camera_front_link", (0, 0, 1), (-1, 0, 0), 640, 480, 14.0, ["rgb", "distance_to_image_plane"]),
    "up_camera_rear":  ("up_camera_rear_link",  (0, 0, 1), (1, 0, 0),  640, 480, 14.0, ["rgb"]),
    "head_rgb":        ("rgb_link",             (1, 0, 0), (0, -1, 0), 640, 480, 18.0, ["rgb", "distance_to_image_plane"]),
    "head_tof":        ("tof_link",             (1, 0, 0), (0, -1, 0), 128, 128, 29.0, ["rgb", "distance_to_image_plane"]),   # NB: a depth-only camera makes every camera in the scene return black (found by bisecting)
}
APERTURE = 24.0
cams = {n: Camera(CameraCfg(prim_path=f"/World/cam_{n}", update_period=0, height=h, width=w, data_types=dt, renderer_cfg=IsaacRtxRendererCfg(),
                            spawn=sim_utils.PinholeCameraCfg(focal_length=f, horizontal_aperture=APERTURE, clipping_range=(0.02, 30.0)))) for n, (_, _, _, w, h, f, dt) in
        {k: (v[0], v[1], v[2], v[3], v[4], v[5], v[6]) for k, v in CAMS.items()}.items()}
overview = Camera(CameraCfg(prim_path="/World/cam_overview", update_period=0, height=540, width=960, data_types=["rgb"], renderer_cfg=IsaacRtxRendererCfg(),
                            spawn=sim_utils.PinholeCameraCfg(focal_length=16.0, horizontal_aperture=24.0, clipping_range=(0.05, 60.0))))
viewcam = Camera(CameraCfg(prim_path="/World/cam_view", update_period=0, height=720, width=1280, data_types=["rgb"], renderer_cfg=IsaacRtxRendererCfg(),
                           spawn=sim_utils.PinholeCameraCfg(focal_length=14.0, horizontal_aperture=24.0, clipping_range=(0.03, 60.0))))
vcams = {k: Camera(CameraCfg(prim_path=f"/World/cam_video_{k}", update_period=0, height=360, width=640, data_types=["rgb"], renderer_cfg=IsaacRtxRendererCfg(),
                             spawn=sim_utils.PinholeCameraCfg(focal_length=13.0, horizontal_aperture=24.0, clipping_range=(0.03, 60.0)))) for k in ("A", "B")}   # video mode only
sim.reset()
overview.set_world_poses_from_view(torch.tensor([[5.5, -4.2, 2.0]], device="cuda:0"), torch.tensor([[0.0, 0.0, 0.3]], device="cuda:0"))
jn = list(robot.joint_names); bn = list(robot.body_names)
HOLD = torch.zeros(1, len(jn), device="cuda:0")          # folded posture: every joint at 0
wheel_j = [i for i, n in enumerate(jn) if n.startswith("wheel_")]

def R_opt(fwd, down):
    f = np.array(fwd, float); d = np.array(down, float); r = np.cross(d, f)
    return torch.tensor(np.stack([r, d, f], axis=1), dtype=torch.float32, device="cuda:0")      # columns: right, down, forward in the link frame
ROPT = {n: R_opt(v[1], v[2]) for n, v in CAMS.items()}
# small LEDs next to the cameras (the plan has a ring light on the head; the base cameras need one too, the garage lights do not reach under the car)
LED = {}
for n in ("up_camera_front", "up_camera_rear", "head_rgb"):
    L = UsdLux.SphereLight.Define(stage, f"/World/led_{n}"); L.CreateRadiusAttr(0.012); L.CreateIntensityAttr(float(os.environ.get("LED_INTENSITY", "20000"))); L.CreateTreatAsPointAttr(True)
    LED[n] = UsdGeom.Xformable(L).AddTranslateOp()
LAMP = None
if VIDF:
    _L = UsdLux.SphereLight.Define(stage, "/World/chase_lamp"); _L.CreateRadiusAttr(0.03); _L.CreateIntensityAttr(float(os.environ.get("LAMP_INTENSITY", "60000"))); _L.CreateTreatAsPointAttr(True); LAMP = UsdGeom.Xformable(_L).AddTranslateOp()
LED_FWD = {n: torch.tensor(CAMS[n][2], dtype=torch.float32, device="cuda:0") for n in LED}
def place_cameras():
    P = T(robot.data.body_pos_w)[0]; Q = T(robot.data.body_quat_w)[0]
    for n, (link, *_rest) in CAMS.items():
        i = bn.index(link); Rl = matrix_from_quat(Q[i][None])[0]; q = quat_from_matrix((Rl @ ROPT[n])[None])
        cams[n].set_world_poses(positions=P[i][None], orientations=q, convention="ros")
        if n in LED: pl = (P[i] + Rl @ LED_FWD[n] * 0.03).cpu().numpy(); LED[n].Set(Gf.Vec3d(float(pl[0]), float(pl[1]), float(pl[2])))

# ---------------- proximity ToF sensors (crawler_v5/params.py PROX): single-zone VL53L-class, ray cast with PhysX
PROX = {"boom_a_top": (0, 0, 1), "boom_a_left": (0, 1, 0), "boom_a_right": (0, -1, 0), "elbow_top": (0, 0, 1), "elbow_left": (0, 1, 0), "elbow_right": (0, -1, 0)}   # sensing axis in the link frame
PROX_MIN, PROX_MAX, PROX_FOV = 0.02, 2.0, 0.785          # m, m, rad (VL53L5CX: 4 m, 45 deg; capped at 2 m here, the arm only needs the near field)
def ray_hit(o, d, shape):
    """distance along unit ray (o, d) to one box / z-axis cylinder, or inf"""
    kind, c, Rm, h = shape; ol = Rm.T @ (o - c); dl = Rm.T @ d
    if kind == "box":
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-h - ol) / dl; t2 = (h - ol) / dl
        par = np.abs(dl) < 1e-12
        if np.any(par & (np.abs(ol) > h)): return np.inf
        tn = np.max(np.where(par, -np.inf, np.minimum(t1, t2))); tf = np.min(np.where(par, np.inf, np.maximum(t1, t2)))
        return (tn if tn >= 0 else (0.0 if tf >= 0 else np.inf)) if tn <= tf else np.inf
    r, hz = h[0], h[1]                                     # cylinder: axis = local z (USD default), half height from size[1]
    best = np.inf; a = dl[0] ** 2 + dl[1] ** 2; b = 2 * (ol[0] * dl[0] + ol[1] * dl[1]); cc = ol[0] ** 2 + ol[1] ** 2 - r * r
    if a > 1e-12:
        disc = b * b - 4 * a * cc
        if disc >= 0:
            for t in ((-b - disc ** 0.5) / (2 * a), (-b + disc ** 0.5) / (2 * a)):
                if t >= 0 and abs(ol[2] + t * dl[2]) <= hz: best = min(best, t)
    if abs(dl[2]) > 1e-12:
        for zc in (-hz, hz):
            t = (zc - ol[2]) / dl[2]
            if t >= 0 and (ol[0] + t * dl[0]) ** 2 + (ol[1] + t * dl[1]) ** 2 <= r * r: best = min(best, t)
    return best
prox_log = {}
prox_idx = {n: bn.index(f"prox_{n}_link") for n in PROX}
def prox_range(origin, direction):
    best = PROX_MAX
    for sh in SHAPES:
        if np.linalg.norm(sh[1] - origin) > 4.5: continue      # cheap cull
        best = min(best, ray_hit(origin, direction, sh))
    return best

# ---------------- ROS 2
rclpy.init(); node = Node("isaac_sim_bridge")
pub = lambda typ, topic, depth=10: node.create_publisher(typ, topic, depth)
p_clock, p_tf, p_js, p_odom, p_wodom, p_imu = pub(Clock, "/clock"), pub(TFMessage, "/gt_tf"), pub(JointState, "/joint_states"), pub(Odometry, "/odom_gt"), pub(Odometry, "/wheel_odom"), pub(Imu, "/imu/data")
p_img = {"front_camera": pub(Image, "/front_camera/image_raw"), "up_camera_front": pub(Image, "/up_camera_front/image_raw"), "up_camera_rear": pub(Image, "/up_camera_rear/image_raw"),
         "head_rgb": pub(Image, "/head_rgb/image_raw")}
p_prox = {n: pub(Range, f"/prox_{n}/range") for n in PROX}
p_depth, p_tof, p_updepth = pub(Image, "/head_rgb/depth"), pub(Image, "/head_tof/range"), pub(Image, "/up_camera_front/depth")
p_tofs = {n: pub(Image, f"/{n}/range") for n in S.TOF}      # autonomous stack: 3 forward + 2 upward 8x8 ToF (sensors.py), ray cast against the scene shapes
ZD = {n: S.zone_dirs(n) for n in S.TOF}
TSH = [(k_, c_, R_, (h_[:2] if k_ == 'cyl' else h_)) for k_, c_, R_, h_ in SHAPES]      # cylinders as (radius, half height)
p_info = {n: pub(CameraInfo, f"/{n}/camera_info") for n in ("front_camera", "up_camera_front", "up_camera_rear", "head_rgb", "head_tof")}
cmd = {"vx": 0.0, "wz": 0.0, "t": -1e9}
def on_cmd(m): cmd.update(vx=float(m.linear.x), wz=float(m.angular.z), t=step * DT)   # sim time, so a slow sim does not time the command out
node.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
def stamp(t): s = int(t); return {"sec": s, "nanosec": int((t - s) * 1e9)}
def hdr(msg, t, frame): msg.header.stamp.sec, msg.header.stamp.nanosec = stamp(t).values(); msg.header.frame_id = frame; return msg
def image_msg(arr, enc, t, frame):
    m = Image(); hdr(m, t, frame); m.height, m.width = arr.shape[:2]; m.encoding = enc; m.is_bigendian = 0
    m.step = arr.shape[1] * (arr.shape[2] if arr.ndim == 3 else 1) * arr.dtype.itemsize; m.data = arr.tobytes(); return m
def info_msg(name, t, frame):
    _, _, _, w, h, f, _ = CAMS[name]; fx = f / APERTURE * w; m = CameraInfo(); hdr(m, t, frame); m.width, m.height = w, h
    m.k = [fx, 0.0, w / 2, 0.0, fx, h / 2, 0.0, 0.0, 1.0]; m.p = [fx, 0.0, w / 2, 0.0, 0.0, fx, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]; m.distortion_model = "plumb_bob"; m.d = [0.0] * 5
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]; return m

# ---------------- main loop
x, y, psi = START; R_W, TRACK = 0.032, 0.416; wheel_ang = 0.0; wx, wy, wpsi = START      # wx.. = dead-reckoned (noisy) pose
rng = np.random.default_rng(0); step = 0; t0 = time.time(); frames = 0; last_log = 0
print("[bridge] running; drive with:  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'", flush=True)
def put_root():
    robot.write_root_pose_to_sim_index(root_pose=torch.tensor([[x, y, 0.06, 0, 0, math.sin(psi / 2), math.cos(psi / 2)]], device="cuda:0"))
    robot.write_root_velocity_to_sim_index(root_velocity=torch.zeros(1, 6, device="cuda:0"))
    pos = HOLD.clone()
    for i in wheel_j: pos[0, i] = wheel_ang
    robot.write_joint_state_to_sim(pos, torch.zeros_like(pos)); robot.set_joint_position_target(pos)
put_root()
if os.environ.get("VIEWS"):      # VIEWS=1: render a few stills of the whole scene with the robot (pictures for people), then exit
    os.makedirs(f"{OUT}/../views", exist_ok=True); UsdLux.DomeLight.Define(stage, "/World/garage/dome").CreateIntensityAttr(1500.0)
    A_FOLD = {}; A_UP = {"shoulder_joint": 1.0, "pitch_joint": 0.6, "telescope_1_joint": 0.1, "telescope_2_joint": 0.1}; A_LOW = {"shoulder_joint": 0.5, "pitch_joint": 0.3}
    VIEWS = [("side_robot_under_car", (-0.8, 0.0, 0.0), A_FOLD, (-0.8, -2.4, 0.17), (-0.8, 0.0, 0.17)),
             ("front_low_into_car", (-2.5, 0.0, 0.0), A_FOLD, (-4.4, 0.45, 0.22), (0.0, 0.0, 0.2)),
             ("three_quarter_low", (-0.3, 0.0, 0.0), A_FOLD, (3.4, -2.4, 0.7), (-0.3, 0.0, 0.2)),
             ("arm_raised_outside", (-2.4, 0.0, 0.0), A_UP, (-1.4, -1.0, 0.45), (-2.4, 0.0, 0.15)),
             ("arm_raised_under_car", (0.0, 0.0, 0.0), A_LOW, (0.0, -2.2, 0.2), (0.0, 0.0, 0.18)),
             ("overview", (-0.8, 0.0, 0.0), A_FOLD, (5.5, -4.2, 2.0), (0.0, 0.0, 0.3))]
    from PIL import Image as PI
    for name, (rx, ry, rp), arm, eye, tgt in VIEWS:
        x, y, psi = rx, ry, rp; HOLD = torch.zeros(1, len(jn), device="cuda:0")
        for k, v in arm.items(): HOLD[0, jn.index(k)] = v
        put_root()
        for _ in range(10): put_root(); robot.write_data_to_sim(); sim.step(); robot.update(DT)
        place_cameras(); viewcam.set_world_poses_from_view(torch.tensor([eye], device="cuda:0", dtype=torch.float32), torch.tensor([tgt], device="cuda:0", dtype=torch.float32))
        for _ in range(6): sim.step(); viewcam.update(dt=DT)
        PI.fromarray(viewcam.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).save(f"{OUT}/../views/{name}.png"); print(f"[views] {name}", flush=True)
    print("[views] done", flush=True); app.close(); sys.exit(0)

if os.environ.get("VIDEO"):      # VIDEO=1: the same scripted sequence as the localisation / map run, rendered to frames; panel B stays empty (the top-down panel is added afterwards from the recorded data)
    from PIL import Image as PI, ImageDraw, ImageFont
    os.makedirs(f"{OUT}/../video", exist_ok=True); UsdLux.DomeLight.Define(stage, "/World/garage/dome").CreateIntensityAttr(600.0)
    try: FONT = ImageFont.load_default(size=20)
    except Exception: FONT = ImageFont.load_default()
    FPS, SUB = 15, 4
    def phase(t): return "Driving in under the car" if t < 16 else ("Stopped" if t < 17 else ("Arm raising to inspect the floor pan" if t < 21 else ("Arm raised" if t < 23 else ("Arm lowering" if t < 27 else "Done"))))
    n = int(28 * FPS); t = 0.0
    def cap(img, text):
        d = ImageDraw.Draw(img); d.rectangle([0, 0, img.width, 28], fill=(0, 0, 0)); d.text((8, 3), text, fill=(255, 255, 255), font=FONT); return img
    for f in range(n):
        for _ in range(SUB):
            vx, wz = path_v(t); x += vx * math.cos(psi) * DT; y += vx * math.sin(psi) * DT; psi += wz * DT; wheel_ang += vx / R_W * DT; HOLD = torch.zeros(1, len(jn), device="cuda:0")
            for k_, v_ in arm_at(t).items(): HOLD[0, jn.index(k_)] = v_
            put_root(); robot.write_data_to_sim(); sim.step(); robot.update(DT); t += DT
        place_cameras(); dev = "cuda:0"; f32 = torch.float32
        vcams["A"].set_world_poses_from_view(torch.tensor([[x + 0.2, -1.15, 0.13]], device=dev, dtype=f32), torch.tensor([[x + 0.15, 0.0, 0.15]], device=dev, dtype=f32))
        for c in (vcams["A"], cams["up_camera_front"], cams["front_camera"]): c.update(dt=DT * SUB)
        panels = {"A": (vcams["A"], "Side view"), "U": (cams["up_camera_front"], "Up camera (looks at the underbody)"), "F": (cams["front_camera"], "Front camera")}
        for k, (c, label) in panels.items():
            img = PI.fromarray(c.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).resize((640, 360)); cap(img, f"{label}   t = {t:4.1f} s   {phase(t)}" if k == "A" else label).save(f"{OUT}/../video/{k}_{f:04d}.png")
        if f % 60 == 0: print(f"[video] frame {f}/{n} t={t:.1f}", flush=True)
    print("[video] done", flush=True); app.close(); sys.exit(0)
while app.is_running():
    t = step * DT
    rclpy.spin_once(node, timeout_sec=0.0)
    vx, wz = (cmd["vx"], cmd["wz"]) if t - cmd["t"] < 0.5 else (0.0, 0.0)
    if DEMO and t < 8.0: vx, wz = 0.25, 0.0
    if ARM_DEMO:
        HOLD = torch.zeros(1, len(jn), device="cuda:0")
        for k_, v_ in arm_at(t).items(): HOLD[0, jn.index(k_)] = v_
    x += vx * math.cos(psi) * DT; y += vx * math.sin(psi) * DT; psi += wz * DT; wheel_ang += vx / R_W * DT
    nvx, nwz = vx * (0.97 + rng.normal(0, 0.03)), wz * (1 + rng.normal(0, 0.05)) + 0.01 * (abs(vx) > 0) + rng.normal(0, 0.002)   # wheel slip: 3 % short on speed, +0.01 rad/s yaw bias while driving
    wx += nvx * math.cos(wpsi) * DT; wy += nvx * math.sin(wpsi) * DT; wpsi += nwz * DT
    put_root(); robot.write_data_to_sim(); sim.step(); robot.update(DT); step += 1; t = step * DT
    if step % 2 == 0:       # 30 Hz state topics
        c = Clock(); c.clock.sec, c.clock.nanosec = stamp(t).values(); p_clock.publish(c)
        P = T(robot.data.body_pos_w)[0].cpu().numpy(); Q = T(robot.data.body_quat_w)[0].cpu().numpy()
        tf = TFMessage()
        for i, b in enumerate(bn):
            m = TransformStamped(); hdr(m, t, "world"); m.child_frame_id = b; m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, P[i])
            m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = map(float, Q[i]); tf.transforms.append(m)
        p_tf.publish(tf)
        js = JointState(); hdr(js, t, ""); js.name = jn; js.position = [float(v) for v in T(robot.data.joint_pos)[0].cpu().numpy()]; js.velocity = [float(v) for v in T(robot.data.joint_vel)[0].cpu().numpy()]; p_js.publish(js)
        for pb, (px, py, ppsi, v, w_) in ((p_odom, (x, y, psi, vx, wz)), (p_wodom, (wx, wy, wpsi, nvx, nwz))):
            o = Odometry(); hdr(o, t, "world" if pb is p_odom else "odom"); o.child_frame_id = "base_link"; o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = px, py, 0.06
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(ppsi / 2), math.cos(ppsi / 2); o.twist.twist.linear.x, o.twist.twist.angular.z = v, w_
            o.pose.covariance = [0.0] * 36; o.twist.covariance = [0.0] * 36
            for k_, v_ in ((0, 0.05), (7, 0.05), (14, 1e3), (21, 1e3), (28, 1e3), (35, 0.1)): o.pose.covariance[k_] = v_
            for k_, v_ in ((0, 0.01), (7, 0.01), (14, 1e3), (21, 1e3), (28, 1e3), (35, 0.02)): o.twist.covariance[k_] = v_
            pb.publish(o)
        im = Imu(); hdr(im, t, "imu_link"); im.orientation_covariance = [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]; im.angular_velocity_covariance = [1e-5, 0, 0, 0, 1e-5, 0, 0, 0, 1e-5]; im.linear_acceleration_covariance = [4e-4, 0, 0, 0, 4e-4, 0, 0, 0, 4e-4]; ipsi = psi + float(rng.normal(0, 0.02)); im.orientation.z, im.orientation.w = math.sin(ipsi / 2), math.cos(ipsi / 2); im.angular_velocity.z = wz + float(rng.normal(0, 0.003)); im.linear_acceleration.z = 9.81 + float(rng.normal(0, 0.02)); im.linear_acceleration.x = float(rng.normal(0, 0.02)); p_imu.publish(im)
    if step % 4 == 0:       # 15 Hz proximity sensors
        P = T(robot.data.body_pos_w)[0]; Q = T(robot.data.body_quat_w)[0]
        for n, ax in PROX.items():
            i = prox_idx[n]; Rl = matrix_from_quat(Q[i][None])[0].cpu().numpy(); dvec = Rl @ np.array(ax, float); o = P[i].cpu().numpy() + dvec * 0.002
            r = prox_range(o, dvec); r = PROX_MAX if r >= PROX_MAX else max(PROX_MIN, r + float(rng.normal(0, 0.003 + 0.01 * r)))
            m = Range(); hdr(m, t, f"prox_{n}_link"); m.radiation_type = Range.INFRARED; m.field_of_view = PROX_FOV; m.min_range = PROX_MIN; m.max_range = PROX_MAX; m.range = float(r); p_prox[n].publish(m)
            if step % 120 == 0: prox_log[n] = round(float(r), 3)
    if step % 120 == 0 and prox_log: print(f"[prox] t={t:.1f} base_x={x:.2f} " + " ".join(f"{k}={v}" for k, v in prox_log.items()), flush=True)
    if step % 12 == 0:      # 5 Hz autonomous-stack ToF (VL53L5CX-class 8x8, 1 m, 3 % noise)
        c_, s_ = math.cos(psi), math.sin(psi); Rb = np.array([[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]])
        for n_, (pos_, _f, _d) in S.TOF.items():
            o_ = Rb @ np.array(pos_) + np.array([x, y, S.BASE_Z]); V_ = ZD[n_]; D_ = (Rb @ V_.T).T; nn_ = np.linalg.norm(D_, axis=1)
            tt_ = S.cast(o_, D_ / nn_[:, None], [sh for sh in TSH if np.linalg.norm(sh[1] - o_) < S.TOF_RANGE * 1.6 + np.linalg.norm(sh[3])])
            b_ = S.postprocess(np.where(np.isfinite(tt_), tt_ / nn_, 0.0), rng).reshape(8, 8); p_tofs[n_].publish(image_msg(b_, "32FC1", t, f"{n_}_link"))
    if step % 12 == 0:      # 5 Hz cameras
        place_cameras(); frames += 1
        for n, cam in cams.items():
            cam.update(dt=DT * 12); o = cam.data.output; link = CAMS[n][0]
            if "rgb" in o:
                rgb = o["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)
                if n in p_img: p_img[n].publish(image_msg(rgb, "rgb8", t, link))
                if SAVE_EVERY and frames % SAVE_EVERY == 1: from PIL import Image as PI; PI.fromarray(rgb).save(f"{OUT}/{n}_{frames:04d}.png")
                if VIDF and n == "up_camera_front" and t >= vid_next - 1e-6: from PIL import Image as PI; PI.fromarray(rgb).save(f"{VOUT}/{n}_{int(round(t * 10)):06d}.jpg", quality=85)
            if "distance_to_image_plane" in o:
                d = np.nan_to_num(o["distance_to_image_plane"][0].cpu().numpy().squeeze().astype(np.float32), posinf=0.0, neginf=0.0)
                if n == "head_rgb": p_depth.publish(image_msg(d, "32FC1", t, link))
                elif n == "up_camera_front": p_updepth.publish(image_msg(d, "32FC1", t, link))
                else:           # ToF: 8 x 8 zones, the nearest valid return in each 8 x 8 pixel block
                    k = d.shape[0] // 8; b = d.reshape(8, k, 8, k).transpose(0, 2, 1, 3).reshape(8, 8, k * k); b = np.where(b > 0.02, b, np.inf).min(-1); b[~np.isfinite(b)] = 0.0; p_tof.publish(image_msg(b.astype(np.float32), "32FC1", t, link))
            p_info[n].publish(info_msg(n, t, link))
        if VIDF and t >= vid_next - 1e-6:       # chase camera 0.55 m behind the robot, low, looking along its heading (lamp moves with it)
            from PIL import Image as PI; fw = np.array([math.cos(psi), math.sin(psi)]); dv = "cuda:0"; f32 = torch.float32
            eye = [x - 0.80 * fw[0], y - 0.80 * fw[1], 0.20]; tgt = [x + 0.5 * fw[0], y + 0.5 * fw[1], 0.07]; LAMP.Set(Gf.Vec3d(x - 0.30 * fw[0], y - 0.30 * fw[1], 0.16))
            vcams["A"].set_world_poses_from_view(torch.tensor([eye], device=dv, dtype=f32), torch.tensor([tgt], device=dv, dtype=f32)); vcams["A"].update(dt=DT * 12)
            PI.fromarray(vcams["A"].data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).save(f"{VOUT}/chase_{int(round(t * 10)):06d}.jpg", quality=85); vid_next += VIDF
        if SAVE_EVERY and frames % SAVE_EVERY == 1:
            overview.update(dt=DT * 12); from PIL import Image as PI; PI.fromarray(overview.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).save(f"{OUT}/overview_{frames:04d}.png")
    if t - last_log >= 5: last_log = t; print(f"[bridge] sim {t:5.1f} s  wall {time.time() - t0:5.1f} s  base ({x:.2f}, {y:.2f}, {math.degrees(psi):.0f} deg)  wheel-odom ({wx:.2f}, {wy:.2f})", flush=True)
    if DURATION and t >= DURATION: break
print("[bridge] done", flush=True); rclpy.shutdown(); app.close()

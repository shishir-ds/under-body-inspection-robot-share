"""Bisect why cameras return black: floor + lights + one camera, with optional parts switched on by env. ROS=1 enable the ROS 2 extension, ROBOT=1 spawn crawler_v5, KINEMATIC=1 also write the root pose every step, NSTEP=<n> steps."""
import sys, os, math
sys.stdout.reconfigure(line_buffering=True); sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
if os.environ.get("ROS"):
    import omni.kit.app; omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.core", True)
import torch, numpy as np
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors.camera import Camera, CameraCfg
from isaaclab_physx.renderers import IsaacRtxRendererCfg
from pxr import Gf, UsdGeom, UsdLux
tag = "+".join(k for k in ("ROS", "ROBOT", "KINEMATIC", "CAR", "MULTICAM", "JOINTS", "GARAGE") if os.environ.get(k)) or "base"
sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 60, device="cuda:0")); stage = sim.stage if hasattr(sim, "stage") else __import__("omni.usd").usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World")
c = UsdGeom.Cube.Define(stage, "/World/floor"); c.GetSizeAttr().Set(1.0); x = UsdGeom.Xformable(c); x.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05)); x.AddScaleOp().Set(Gf.Vec3d(14, 10, 0.1)); c.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])
b = UsdGeom.Cube.Define(stage, "/World/box"); b.GetSizeAttr().Set(1.0); x = UsdGeom.Xformable(b); x.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.3)); x.AddScaleOp().Set(Gf.Vec3d(0.6, 0.6, 0.6)); b.CreateDisplayColorAttr([Gf.Vec3f(0.8, 0.2, 0.1)])
UsdLux.DomeLight.Define(stage, "/World/dome").CreateIntensityAttr(400.0)
L = UsdLux.RectLight.Define(stage, "/World/light"); L.CreateIntensityAttr(18000.0); L.CreateWidthAttr(0.5); L.CreateHeightAttr(5.0); UsdGeom.Xformable(L).AddTranslateOp().Set(Gf.Vec3d(0, 0, 3.3))
if os.environ.get("CAR"):
    import json, re
    data = json.load(open("/robot/sim/scene/underbody_geoms.json")); UsdGeom.Xform.Define(stage, "/World/car"); used = set()
    for g in data["geoms"]:
        nm = re.sub(r"\W", "_", g["name"]) or "geom"; k = 1; base = nm
        while nm in used: nm = f"{base}_{k}"; k += 1
        used.add(nm); sx, sy, sz = g["size"][:3]
        if g["type"] == "box": pr = UsdGeom.Cube.Define(stage, f"/World/car/{nm}"); pr.GetSizeAttr().Set(1.0); sc = Gf.Vec3d(2 * sx, 2 * sy, 2 * sz)
        else: pr = UsdGeom.Cylinder.Define(stage, f"/World/car/{nm}"); pr.GetRadiusAttr().Set(sx); pr.GetHeightAttr().Set(2 * sy); sc = None
        x = UsdGeom.Xformable(pr); x.AddTranslateOp().Set(Gf.Vec3d(*g["pos"])); w, qx, qy, qz = g["quat"]; x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, qx, qy, qz))
        if sc is not None: x.AddScaleOp().Set(sc)
        pr.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.55)])
if os.environ.get("GARAGE"):
    for nm, sz, pos in (("wb", (0.2, 10, 3.5), (7, 0, 1.75)), ("wl", (14, 0.2, 3.5), (0, 5, 1.75)), ("wr", (14, 0.2, 3.5), (0, -5, 1.75))):
        w = UsdGeom.Cube.Define(stage, f"/World/{nm}"); w.GetSizeAttr().Set(1.0); x = UsdGeom.Xformable(w); x.AddTranslateOp().Set(Gf.Vec3d(*pos)); x.AddScaleOp().Set(Gf.Vec3d(*sz))
robot = None
if os.environ.get("ROBOT"):
    robot = Articulation(ArticulationCfg(prim_path="/World/robot", spawn=sim_utils.UsdFileCfg(usd_path="/output/crawler_v5_isaac_usd/crawler_v5_isaac/crawler_v5_isaac.usda"),
                         init_state=ArticulationCfg.InitialStateCfg(pos=(-2.8, 0, 0.06)), actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=40.0)}))
cam = Camera(CameraCfg(prim_path="/World/cam", update_period=0, height=360, width=640, data_types=["rgb"], renderer_cfg=IsaacRtxRendererCfg(),
                       spawn=sim_utils.PinholeCameraCfg(focal_length=16.0, horizontal_aperture=24.0, clipping_range=(0.05, 60.0))))
extra = []
if os.environ.get("MULTICAM"):
    for n, dt in [x for x in (("c1", ["rgb"]), ("c2", ["rgb"]), ("c3", ["rgb", "distance_to_image_plane"]), ("c4", ["distance_to_image_plane"]), ("c5", ["rgb"])) if x[0] in os.environ["MULTICAM"].split(",")]:
        extra.append(Camera(CameraCfg(prim_path=f"/World/cam_{n}", update_period=0, height=64 if n == "c4" else 360 if n == "c5" else 480, width=64 if n == "c4" else 640, data_types=dt, renderer_cfg=IsaacRtxRendererCfg(),
                                      spawn=sim_utils.PinholeCameraCfg(focal_length=14.0, horizontal_aperture=24.0, clipping_range=(0.02, 30.0)))))
sim.reset(); cam.set_world_poses_from_view(torch.tensor([[4.0, -3.0, 2.0]], device="cuda:0"), torch.tensor([[0.0, 0.0, 0.3]], device="cuda:0"))
for i in range(int(os.environ.get("NSTEP", "40"))):
    if robot is not None and os.environ.get("KINEMATIC"):
        robot.write_root_pose_to_sim_index(root_pose=torch.tensor([[-2.8, 0, 0.06, 0, 0, 0, 1.0]], device="cuda:0")); robot.write_root_velocity_to_sim_index(root_velocity=torch.zeros(1, 6, device="cuda:0")); robot.write_data_to_sim()
    if robot is not None and os.environ.get("JOINTS"): pj = torch.zeros(1, len(robot.joint_names), device="cuda:0"); robot.write_joint_state_to_sim(pj, torch.zeros_like(pj)); robot.set_joint_position_target(pj)
    sim.step()
    if robot is not None: robot.update(1 / 60)
    if i % 10 == 9:
        for e in extra: e.set_world_poses_from_view(torch.tensor([[4.0, -3.0, 2.0]], device="cuda:0"), torch.tensor([[0.0, 0.0, 0.3]], device="cuda:0")); e.update(dt=1 / 6)
        cam.update(dt=1 / 6); a = cam.data.output["rgb"][0].cpu().numpy()[..., :3]; print(f"[dbg:{tag}] step {i + 1} rgb max {a.max()} mean {a.mean():.1f}", flush=True)
from PIL import Image; Image.fromarray(a.astype(np.uint8)).save(f"/output/ros_scene/debug_{tag}.png"); print(f"[dbg:{tag}] done", flush=True); app.close()

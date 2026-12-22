"""Isaac Lab check of crawler_v4.urdf: import, joint list/limits, mimic joint, drive poses, compare probe tip with check.py, whole-robot CoM.
Run:  sim/container/run_in_container.sh sim/demo/load_urdf_check.py"""
import os, sys
sys.stdout.reconfigure(line_buffering=True)
sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, device="cuda:0").app

import math, torch
import isaaclab.sim as sim_utils
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg

conv = UrdfConverter(UrdfConverterCfg(
    asset_path=os.environ.get("URDF", "/robot/crawler_v4/model/crawler_v4.urdf"), usd_dir=os.environ.get("USD_DIR", "/output/crawler_v4_usd"), force_usd_conversion=True,
    fix_base=False, merge_fixed_joints=False, make_instanceable=False,
    joint_drive=UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=400.0, damping=40.0))))
print("[urdf] usd:", conv.usd_path, flush=True)

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device="cuda:0"))
sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
sim_utils.DomeLightCfg(intensity=2000).func("/World/light", sim_utils.DomeLightCfg(intensity=2000))
cfg = ArticulationCfg(
    prim_path="/World/robot", spawn=sim_utils.UsdFileCfg(usd_path=conv.usd_path),
    init_state=ArticulationCfg.InitialStateCfg(pos=(0, 0, 0.05)),
    actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=40.0)})
robot = Articulation(cfg)
sim.reset()
print("[urdf] bodies:", len(robot.body_names), "joints:", robot.joint_names, flush=True)
lim = robot.data.joint_pos_limits.torch[0] if hasattr(robot.data.joint_pos_limits, "torch") else robot.data.joint_pos_limits[0]
for n, l in zip(robot.joint_names, lim.tolist()):
    print(f"[urdf] {n:24s} limits {l[0]:+.3f} .. {l[1]:+.3f}")

import warp as wp
T = lambda x: x.torch if hasattr(x, "torch") else (wp.to_torch(x) if isinstance(x, wp.array) else x)
masses = T(robot.root_view.get_masses()) if hasattr(robot, "root_view") else None
m = masses[0].to("cuda:0") if masses is not None else None
print("[urdf] total mass kg:", None if m is None else round(float(m.sum()), 2), flush=True)
names = list(robot.body_names)
jn = list(robot.joint_names)
def pose(**q):
    pos = torch.zeros(1, len(jn), device="cuda:0")
    for k, v in q.items(): pos[0, jn.index(k)] = v
    if "telescope_1_joint" in q: pos[0, jn.index("telescope_2_joint")] = q["telescope_1_joint"]   # mimic joint, multiplier 1
    robot.write_root_pose_to_sim_index(root_pose=torch.tensor([[0, 0, 0.05, 0, 0, 0, 1.0]], device="cuda:0")) if hasattr(robot, "write_root_pose_to_sim_index") else None
    robot.write_joint_state_to_sim(pos, torch.zeros_like(pos))
    robot.set_joint_position_target(pos)
    sim.step(); robot.update(1 / 120)
    bp = T(robot.data.body_pos_w)[0]; com = (bp * m[:, None]).sum(0) / m.sum() if m is not None else None
    return bp, com
d = math.radians
tests = {"folded": {}, "up, extended (check.py: tip x=-80, z=686)": dict(shoulder_joint=d(90), telescope_1_joint=0.125),
         "level, extended": dict(telescope_1_joint=0.125), "L-shape": dict(shoulder_joint=d(90), pitch_joint=d(90), telescope_1_joint=0.125)}
for name, q in tests.items():
    bp, com = pose(**q)
    tip = bp[names.index("probe_plunger_link")] if "probe_plunger_link" in names else bp[-1]
    base = bp[names.index("base_link")]
    print(f"[urdf] {name}: plunger body (mm, rel base) x={1000*float(tip[0]-base[0]):.0f} y={1000*float(tip[1]-base[1]):.0f} z={1000*float(tip[2]-base[2]):.0f}; CoM x={1000*float(com[0]-base[0]):.0f} y={1000*float(com[1]-base[1]):.0f}", flush=True)
app.close()

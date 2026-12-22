"""Phase A step 1: crawler_v4.urdf -> USD for Isaac Sim, with the 2 kg mass bug fixed.
Cause: probe_gimbal_a_link and probe_gimbal_b_link are massless links in the URDF; PhysX gives each a default 1 kg (15.38 vs 13.38 kg).
Fix (same idea as crawler_v4/localsim/build_mjcf.py): convert a patched COPY with a 1 g inertial on both links; the design URDF is untouched.
Run: sim/container/run_in_container.sh sim/scene/robot_to_usd.py   -> /output/crawler_v4_isaac_usd/crawler_v4_isaac/crawler_v4_isaac.usda
For crawler_v5:  dev_container.sh run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5   -> /output/crawler_v5_isaac_usd/crawler_v5_isaac/crawler_v5_isaac.usda"""
import sys, re, os
ROBOT = os.environ.get("ROBOT", "crawler_v4")      # crawler_v4 (default) or crawler_v5
sys.stdout.reconfigure(line_buffering=True)
sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, device="cuda:0").app
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
from pxr import Usd, UsdPhysics

src = open(f"/robot/{ROBOT}/model/{ROBOT}.urdf").read()
tiny = '<inertial><mass value="0.001"/><inertia ixx="1e-7" ixy="0" ixz="0" iyy="1e-7" iyz="0" izz="1e-7"/></inertial>'
n = 0
for name in ("probe_gimbal_a_link", "probe_gimbal_b_link"):
    src, k = re.subn(rf'<link name="{name}"/>', f'<link name="{name}">{tiny}</link>', src); n += k
print("patched massless links:", n)
open(f"/output/{ROBOT}_isaac.urdf", "w").write(src)
conv = UrdfConverter(UrdfConverterCfg(
    asset_path=f"/output/{ROBOT}_isaac.urdf", usd_dir=f"/output/{ROBOT}_isaac_usd", force_usd_conversion=True,
    fix_base=False, merge_fixed_joints=False, make_instanceable=False,
    joint_drive=UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=400.0, damping=40.0))))
print("usd:", conv.usd_path)
st = Usd.Stage.Open(conv.usd_path)
bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
masses = [(p.GetName(), UsdPhysics.MassAPI(p).GetMassAttr().Get() if p.HasAPI(UsdPhysics.MassAPI) else None) for p in bodies]
print(f"rigid bodies {len(bodies)}; without authored mass: {[n for n, m in masses if m is None]}; authored total {sum(m or 0 for _, m in masses):.3f} kg")
app.close()

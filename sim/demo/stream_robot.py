"""Stream the crawler under a stand-in car underbody to the Isaac Sim WebRTC Streaming Client, with the arm sweeping through poses.
Run: ISAACSIM_HOST=<vm public ip> sim/demo/stream.sh      (then connect the client to the same IP)"""
import math, os, sys
sys.stdout.reconfigure(line_buffering=True)
from isaacsim import SimulationApp
ip = os.environ.get("ISAACSIM_HOST", "")
# passed as a startup arg like runheadless.sh does, so the extension sees it before it opens the stream
app = SimulationApp({"headless": True, "hide_ui": False,
                     "extra_args": [f"--/exts/omni.kit.livestream.app/primaryStream/publicIp={ip}"] if ip else []})
from isaacsim.core.experimental.utils.app import enable_extension
if ip: app.set_setting("/exts/omni.kit.livestream.app/primaryStream/publicIp", ip)
app.set_setting("/app/window/drawMouse", True)
enable_extension("omni.kit.livestream.app")

import omni.kit.app, omni.usd, omni.timeline
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, PhysxSchema

USD = sys.argv[1] if len(sys.argv) > 1 else "/output/crawler_v4_usd/crawler_v4/crawler_v4.usda"
ctx = omni.usd.get_context(); ctx.new_stage(); stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.Xform.Define(stage, "/World")
scene = UsdPhysics.Scene.Define(stage, "/World/physics"); scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)

def box(path, size, pos, color, collide=True, opacity=1.0):
    c = UsdGeom.Cube.Define(stage, path); c.GetSizeAttr().Set(1.0)
    x = UsdGeom.Xformable(c); x.AddTranslateOp().Set(Gf.Vec3d(*pos)); x.AddScaleOp().Set(Gf.Vec3d(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if opacity < 1.0: c.CreateDisplayOpacityAttr([opacity])
    if collide: UsdPhysics.CollisionAPI.Apply(c.GetPrim())
box("/World/ground", (20, 20, 0.1), (0, 0, -0.05), (0.35, 0.35, 0.37))
# stand-in car: underbody pan 0.175 m above the floor (the robot is 75 mm high folded), side skirts, four tyres, a few "parts" hanging down
box("/World/car/pan", (4.4, 1.7, 0.04), (0, 0, 0.195), (0.55, 0.5, 0.45), opacity=0.3)   # see-through so the crawler underneath is visible
box("/World/car/body", (4.4, 1.7, 0.5), (0, 0, 0.47), (0.2, 0.3, 0.6), collide=False, opacity=0.08)
for i, (x, y) in enumerate([(1.3, 0.75), (1.3, -0.75), (-1.3, 0.75), (-1.3, -0.75)]):
    c = UsdGeom.Cylinder.Define(stage, f"/World/car/tyre{i}"); c.GetRadiusAttr().Set(0.32); c.GetHeightAttr().Set(0.22); c.GetAxisAttr().Set("Y")
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(x, y, 0.32)); c.CreateDisplayColorAttr([Gf.Vec3f(0.05, 0.05, 0.05)]); c.CreateDisplayOpacityAttr([0.5])
box("/World/car/exhaust", (2.0, 0.08, 0.08), (0, 0.25, 0.14), (0.4, 0.35, 0.3), collide=False)
box("/World/car/rust_patch", (0.3, 0.3, 0.005), (0.4, -0.2, 0.172), (0.55, 0.25, 0.1), collide=False)
UsdLux.DomeLight.Define(stage, "/World/dome").CreateIntensityAttr(900)
lamp = UsdLux.DistantLight.Define(stage, "/World/sun"); lamp.CreateIntensityAttr(2500); UsdGeom.Xformable(lamp).AddRotateXYZOp().Set(Gf.Vec3f(-50, 20, 0))

robot = stage.DefinePrim("/World/crawler", "Xform"); robot.GetReferences().AddReference(USD)
UsdGeom.Xformable(robot).AddTranslateOp().Set(Gf.Vec3d(0.9, 0.0, 0.04))
UsdGeom.Xformable(robot).AddRotateZOp().Set(0.0)
set_camera_view(eye=[2.3, -1.3, 0.7], target=[0.7, 0.0, 0.2])   # three-quarter view of the crawler under the pan

joints = {}
for p in stage.Traverse():
    if p.GetPath().pathString.startswith("/World/crawler") and (p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)):
        joints[p.GetName()] = p
print("joints:", sorted(joints), flush=True)
def drive(name):
    j = joints.get(name)
    if j is None: return None
    api = UsdPhysics.DriveAPI.Get(j, "angular" if j.IsA(UsdPhysics.RevoluteJoint) else "linear")
    return api.GetTargetPositionAttr() if api else None
tg = {n: drive(n) for n in ("yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "telescope_2_joint", "head_tilt_joint")}
print("drivable:", [n for n, a in tg.items() if a], flush=True)
def setj(**q):
    for n, v in q.items():
        a = tg.get(n)
        if a: a.Set(float(v))     # degrees for revolute, metres for prismatic

omni.timeline.get_timeline_interface().play()
# keyframes: (seconds, yaw, shoulder, pitch, extension m, head tilt) in degrees; the arm is held by the PD drives
KEYS = [(0, 0, 0, 0, 0, 0), (4, 0, 0, 0, .125, 0), (8, 90, 0, 0, .125, 0), (12, 90, 60, 0, .125, 0), (16, 90, 90, 0, .125, 90),
        (20, 180, 90, 90, .125, 0), (24, 270, 60, 40, .06, 180), (28, 0, 0, 0, 0, 0)]
def interp(t):
    t %= KEYS[-1][0]
    for a, b in zip(KEYS, KEYS[1:]):
        if a[0] <= t <= b[0]:
            f = (t - a[0]) / (b[0] - a[0]); f = f * f * (3 - 2 * f)
            return [x + (y - x) * f for x, y in zip(a[1:], b[1:])]
import time
t0 = time.time(); n = 0
print("streaming; connect the WebRTC client", flush=True)
while app.is_running():
    yaw, sh, pi, ext, tilt = interp(time.time() - t0)
    setj(yaw_joint=yaw, shoulder_joint=sh, pitch_joint=pi, telescope_1_joint=ext, telescope_2_joint=ext, head_tilt_joint=tilt)
    app.update(); n += 1
    if n % 1200 == 0: print("frame", n, flush=True)
app.close()

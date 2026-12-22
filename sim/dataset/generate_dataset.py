"""ISAAC_PLAN Phase A step 2: photoreal-ish underbody scene + robot under it + head cameras, rendered once to PNG.
Builds /World/car/* from sim/scene/underbody_geoms.json (MuJoCo part names kept as labels), references the patched robot USD,
poses the robot in the overhead-inspection posture (shoulder 30 deg, head tilt 60 deg) under the rust spot, and renders
the head RGB camera at three lamp strengths plus two outside views, with depth and semantic segmentation where available.
One long run on purpose: every container start recompiles RTX shaders (about 11 min).
Run: sim/container/run_in_container.sh sim/dataset/generate_dataset.py      -> /output/scene/*  and /output/scene_underbody.usd"""
import sys, os, re, json, math, time
sys.stdout.reconfigure(line_buffering=True)
sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app

import torch, warp as wp
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors.camera import Camera, CameraCfg
from isaaclab.sensors.camera.utils import create_pointcloud_from_depth
from isaaclab_physx.renderers import IsaacRtxRendererCfg
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, UsdPhysics

OUT = "/output/scene"; os.makedirs(OUT, exist_ok=True)
ROBOT_USD = "/output/crawler_v4_isaac_usd/crawler_v4_isaac/crawler_v4_isaac.usda"
data = json.load(open("/robot/sim/scene/underbody_geoms.json"))
T = lambda x: x.torch if hasattr(x, "torch") else (wp.to_torch(x) if isinstance(x, wp.array) else x)

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device="cuda:0"))
stage = sim.stage if hasattr(sim, "stage") else __import__("omni.usd").usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World"); UsdGeom.Xform.Define(stage, "/World/car")

# ---------- ground (collides, so the wheels rest on it)
g = UsdGeom.Cube.Define(stage, "/World/ground"); g.GetSizeAttr().Set(1.0)
gx = UsdGeom.Xformable(g); gx.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05)); gx.AddScaleOp().Set(Gf.Vec3d(30, 30, 0.1))
UsdPhysics.CollisionAPI.Apply(g.GetPrim())

# ---------- materials (UsdPreviewSurface; real MDL is a later step) and part labels
def label_of(name): return re.sub(r"(_-?\d+)+$|_(l|r|fl|fr|rl|rr)$", "", name)
def surface(label, rgba):
    r, gr, b = rgba[:3]
    if label.startswith("rust"): return (0.45, 0.20, 0.08), 0.0, 0.95
    if any(k in label for k in ("wheel", "spare_tyre")): return (0.03, 0.03, 0.03), 0.0, 0.9
    if any(k in label for k in ("heat_shield", "engine_undercover", "transmission_pan", "rotor", "muffler", "resonator", "exhaust", "tailpipe", "catalytic")):
        return (r * 0.9, gr * 0.9, b * 0.9), 0.85, 0.38
    if any(k in label for k in ("hose", "cable", "line", "mount", "tank", "abs")): return (r * 0.6, gr * 0.6, b * 0.6), 0.0, 0.8
    if "caliper" in label: return (r, gr, b), 0.3, 0.45
    if label in ("floor_pan", "center_tunnel", "rocker", "spare_well"): return (r * 0.55, gr * 0.55, b * 0.55), 0.1, 0.55
    return (r * 0.5, gr * 0.5, b * 0.5), 0.75, 0.5          # bare / e-coated steel
mats, shaders = {}, []
def material(key, color, metal, rough, opac=1.0):
    if key in mats: return mats[key]
    p = f"/World/Looks/m{len(mats)}"; m = UsdShade.Material.Define(stage, p); sh = UsdShade.Shader.Define(stage, p + "/s")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal)); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough)); sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opac))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface"); mats[key] = m; shaders.append((sh, color, metal, rough, key[0:3])); return m

def round_cylinder(path, r, half, n=64):
    """n-sided mesh cylinder along z. Barrel and the two caps use separate vertices so the barrel is smooth-shaded and the caps stay flat."""
    m = UsdGeom.Mesh.Define(stage, path); ang = [2 * math.pi * i / n for i in range(n)]
    ring = lambda z: [Gf.Vec3f(r * math.cos(a), r * math.sin(a), z) for a in ang]
    pts = ring(-half) + ring(half) + ring(-half) + ring(half)            # barrel bottom, barrel top, cap bottom, cap top
    nrm = [Gf.Vec3f(math.cos(a), math.sin(a), 0) for a in ang] * 2 + [Gf.Vec3f(0, 0, -1)] * n + [Gf.Vec3f(0, 0, 1)] * n
    cnt, idx = [], []
    for i in range(n): j = (i + 1) % n; cnt.append(4); idx += [i, j, j + n, i + n]
    cnt += [n, n]; idx += [2 * n + i for i in range(n - 1, -1, -1)] + [3 * n + i for i in range(n)]
    m.CreatePointsAttr(pts); m.CreateFaceVertexCountsAttr(cnt); m.CreateFaceVertexIndicesAttr(idx); m.CreateSubdivisionSchemeAttr("none")
    m.CreateNormalsAttr(nrm); m.SetNormalsInterpolation("vertex")
    return m
XRAY = bool(os.environ.get("XRAY"))      # see-through floor pan, for videos where the robot hides under it
import materials as M, itertools, collections
def bbox_of(gm):
    """axis-aligned world bounding box (lo, hi) of a MuJoCo box/cylinder geom dict"""
    sx, sy, sz = gm["size"][:3]; w, x, y, z = gm["quat"]
    R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    he = (sx, sx, sy) if gm["type"] == "cylinder" else (sx, sy, sz)
    cs = [[gm["pos"][i] + sum(R[i][j] * sg[j] * he[j] for j in range(3)) for i in range(3)] for sg in itertools.product((-1, 1), repeat=3)]
    return [min(c[i] for c in cs) for i in range(3)], [max(c[i] for c in cs) for i in range(3)]
tmats, thandles = {}, []
def texset(lab):
    """label -> (texture set, tile size m, tint strength toward the MuJoCo colour, metallic override or None = use map)"""
    if os.environ.get("LOOK2"):             # version 2: lighter, grimier surfaces like real undersides
        if lab.startswith("rust"): return "RustCrust", 0.12, 0.0, None
        if lab.startswith("wheel") or lab == "spare_tyre": return "TyreDust", 0.5, 0.0, 0.0
        if lab in ("floor_pan", "center_tunnel", "rocker", "spare_well") or any(k in lab for k in ("heat_shield", "undercover", "transmission_pan", "bumper", "skid", "tunnel", "undertray")): return "UnderCoat", 0.6, 0.0, None
    if lab.startswith("rust"): return "Metal041B", 0.25, 0.0, None
    if lab.startswith("wheel") or lab == "spare_tyre": return "PLAIN_RUBBER", 0.3, 0.0, 0.0
    if any(k in lab for k in ("hose", "cable", "line", "mount", "abs")): return "PLAIN_RUBBER", 0.2, 0.3, 0.0
    if any(k in lab for k in ("muffler", "resonator", "tailpipe", "exhaust", "catalytic")): return "Metal063", 0.4, 0.2, None
    if "rotor" in lab: return "Metal049A", 0.3, 0.1, None
    if "caliper" in lab: return "Metal055A", 0.2, 0.35, None
    if "tank" in lab: return "Metal046B", 0.5, 0.2, None
    if any(k in lab for k in ("heat_shield", "undercover", "transmission_pan")): return "Metal055A", 0.5, 0.2, None
    if lab in ("floor_pan", "center_tunnel", "rocker", "spare_well"): return "Metal063", 0.7, 0.2, None
    return ("Metal055A", "Metal046B", "Metal063")[sum(map(ord, lab)) % 3], 0.5, 0.1, None
used, labels = set(), {}
for gm in data["geoms"]:
    name = re.sub(r"\W", "_", gm["name"]) or "geom"; base = name; k = 1
    while name in used: name = f"{base}_{k}"; k += 1
    used.add(name); path = f"/World/car/{name}"; sx, sy, sz = gm["size"][:3]
    PLAIN = bool(os.environ.get("PLAIN"))
    if PLAIN:
        if gm["type"] == "box": prim = UsdGeom.Cube.Define(stage, path); prim.GetSizeAttr().Set(1.0)
        else: prim = round_cylinder(path, sx, sy)
    else: prim = M.box_mesh(stage, path, sx, sy, sz) if gm["type"] == "box" else M.cylinder_mesh(stage, path, sx, sy)
    x = UsdGeom.Xformable(prim); x.AddTranslateOp().Set(Gf.Vec3d(*gm["pos"]))
    w, qx, qy, qz = gm["quat"]; x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, qx, qy, qz))
    if PLAIN and gm["type"] == "box": x.AddScaleOp().Set(Gf.Vec3d(2 * sx, 2 * sy, 2 * sz))
    lab = label_of(gm["name"]); labels[name] = lab
    op = 1.0 if (XRAY and lab == "floor_pan") else 0.35 if (XRAY and (lab.startswith("wheel") or lab == "spare_tyre")) else 1.0
    if PLAIN:
        c, mt, rg = surface(lab, gm["rgba"]); UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(material((round(c[0], 2), round(c[1], 2), round(c[2], 2), mt, rg, op), c, mt, rg, op))
    else:
        sid, tile, tint_k, met = texset(lab); tint = tuple(round(1 - tint_k + tint_k * v, 1) for v in gm["rgba"][:3]); key = (sid, tile, tint, met)
        if key not in tmats:
            if sid == "PLAIN_RUBBER": tmats[key] = M.plain_material(stage, f"/World/Looks/t{len(tmats)}", tuple(0.035 * t for t in tint), roughness=0.85)     # tyres / hoses: dark rubber (the free rubber sets are gym flooring with white flecks)
            else: tmats[key] = M.textured_material(stage, f"/World/Looks/t{len(tmats)}", sid, tile_m=tile, tint=tint, metallic=met); thandles.append(tmats[key][1])
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(tmats[key][0])
json.dump(labels, open(f"{OUT}/part_labels.json", "w"), indent=1)
print(f"[scene] {len(used)} underbody prims, {len(mats)} materials, {len(set(labels.values()))} label classes", flush=True)

# semantic labels for Replicator segmentation (Isaac Sim 6: UsdSemantics.LabelsAPI)
from pxr import UsdSemantics
for n, lab in labels.items(): UsdSemantics.LabelsAPI.Apply(stage.GetPrimAtPath(f"/World/car/{n}"), "class").CreateLabelsAttr().Set([lab])
print(f"[scene] semantic labels applied to {len(labels)} prims", flush=True)

DATASET = bool(os.environ.get("DATASET")); DEFPREVIEW = bool(os.environ.get("DEFPREVIEW"))
pool, D = [], None
if DATASET or DEFPREVIEW:       # defect library (sim/dataset/defects.py): oil, grease, rust, tyre / strut / spring / arm / rotor defects, each its own labelled instance
    import random as _rnd, defects as DF
    D = DF.Defects(stage, {g["name"]: g for g in data["geoms"]}, bbox_of, _rnd.Random(int(os.environ.get("SEED", 0)) + 7)); D.build()

# ---------- lights: dim shop dome + a soft distant light; the head lamp is added on the robot below
dome = UsdLux.DomeLight.Define(stage, "/World/dome"); dome.CreateIntensityAttr(350)
sun = UsdLux.DistantLight.Define(stage, "/World/sun"); sun.CreateIntensityAttr(1200); UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-60, 25, 0))
ufill = UsdLux.SphereLight.Define(stage, "/World/underfill"); ufill.CreateRadiusAttr(0.1); ufill.CreateIntensityAttr(0.0); ufill_t = UsdGeom.Xformable(ufill).AddTranslateOp(); ufill_t.Set(Gf.Vec3d(0, 0, 0.15))      # work light under the car (dataset: random position / brightness, off in 1 of 4 images)

# ---------- garage: textured concrete floor, four walls, ceiling with strip lights (replaces the white void; used by the dataset, or GARAGE=1)
GARAGE = bool(os.environ.get("DATASET")) or bool(os.environ.get("GARAGE"))
garage_floor = []; garage_walls = []; strips = []
if GARAGE:
    UsdGeom.Xform.Define(stage, "/World/garage"); UsdGeom.Imageable(stage.GetPrimAtPath("/World/ground")).MakeInvisible()      # keep the collision cube, show a textured floor instead
    for i, sid in enumerate(("Concrete034", "Concrete048", "Asphalt031")):
        garage_floor.append(M.textured_material(stage, f"/World/Looks/floor{i}", sid, tile_m=1.2, metallic=0.0))
    wall_m = M.textured_material(stage, "/World/Looks/wall", "Concrete046", tile_m=1.5, tint=(0.8, 0.8, 0.8), metallic=0.0); garage_walls.append(wall_m[1])
    def slab(name, hx, hy, hz, pos, mat):
        pr = M.box_mesh(stage, f"/World/garage/{name}", hx, hy, hz); UsdGeom.Xformable(pr).AddTranslateOp().Set(Gf.Vec3d(*pos)); UsdShade.MaterialBindingAPI.Apply(pr.GetPrim()).Bind(mat); return pr
    floor_prim = slab("floor", 9.0, 7.0, 0.05, (0, 0, -0.05), garage_floor[0][0])
    for nm, hx, hy, pos in (("wall_n", 0.1, 7.0, (9.0, 0, 1.7)), ("wall_s", 0.1, 7.0, (-9.0, 0, 1.7)), ("wall_e", 9.0, 0.1, (0, 7.0, 1.7)), ("wall_w", 9.0, 0.1, (0, -7.0, 1.7))): slab(nm, hx, hy, 1.7, pos, wall_m[0])
    slab("ceiling", 9.0, 7.0, 0.1, (0, 0, 3.5), wall_m[0])
    for i, (lx, ly) in enumerate(((-5, -3), (-5, 3), (0, -3), (0, 3), (5, -3), (5, 3), (0, 0))):
        rl = UsdLux.RectLight.Define(stage, f"/World/garage/strip{i}"); rl.CreateWidthAttr(1.6); rl.CreateHeightAttr(0.2); rl.CreateIntensityAttr(8000.0)
        UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(lx, ly, 3.38)); strips.append(rl)

# ---------- robot
cfg = ArticulationCfg(prim_path="/World/robot", spawn=sim_utils.UsdFileCfg(usd_path=ROBOT_USD),
                      init_state=ArticulationCfg.InitialStateCfg(pos=(0, 0, 0.06)),
                      actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=4000.0, damping=200.0)})
robot = Articulation(cfg)
head = next(p for p in stage.Traverse() if p.GetName() == "head_link" and str(p.GetPath()).startswith("/World/robot"))
print("[scene] head prim:", head.GetPath(), flush=True)
# LED ring light around the camera lens: 8 small lights on a 14 mm circle, just ahead of the sensor housing, shining along the camera axis (head +x) in a wide soft cone
class _All:
    def __init__(self, attrs): self.attrs = attrs
    def Set(self, v):
        for a in self.attrs: a.Set(float(v) / len(self.attrs))          # `v` is the TOTAL intensity of the ring
class RingLamp:
    def __init__(self, lights): self.lights = lights
    def GetIntensityAttr(self): return _All([l.GetIntensityAttr() for l in self.lights])
_ring = []
for _i in range(8):
    _a = 2 * math.pi * _i / 8; _l = UsdLux.SphereLight.Define(stage, f"{head.GetPath()}/ring{_i}"); _l.CreateRadiusAttr(0.004); _l.CreateIntensityAttr(3e5 / 8)
    _x = UsdGeom.Xformable(_l); _x.AddTranslateOp().Set(Gf.Vec3d(0.0165, -0.038 + 0.014 * math.cos(_a), 0.014 * math.sin(_a))); _x.AddRotateYOp().Set(-90.0)
    _s = UsdLux.ShapingAPI.Apply(_l.GetPrim()); _s.CreateShapingConeAngleAttr(80.0); _s.CreateShapingConeSoftnessAttr(0.6); _ring.append(_l)
lamp = RingLamp(_ring)
FREE = os.environ.get("FREE") == "1"      # dataset camera detached from the arm: placed anywhere near the target part (same lens / image size / ring light as the head camera)
if FREE:
    _fc = UsdGeom.Camera.Define(stage, "/World/cam_free"); _fc.CreateFocalLengthAttr(12.0); _fc.CreateHorizontalApertureAttr(18.0); _fc.CreateVerticalApertureAttr(24.0); _fc.CreateClippingRangeAttr(Gf.Vec2f(0.005, 20.0))
    UsdGeom.Xformable(_fc).AddTransformOp().Set(Gf.Matrix4d(1.0))
    _fr = UsdGeom.Xform.Define(stage, "/World/free_ring"); _frt = UsdGeom.Xformable(_fr).AddTransformOp(); _frt.Set(Gf.Matrix4d(1.0)); _fring = []
    for _i in range(8):
        _a = 2 * math.pi * _i / 8; _l = UsdLux.SphereLight.Define(stage, f"/World/free_ring/ring{_i}"); _l.CreateRadiusAttr(0.004); _l.CreateIntensityAttr(3e5 / 8)
        UsdGeom.Xformable(_l).AddTranslateOp().Set(Gf.Vec3d(0.014 * math.cos(_a), 0.014 * math.sin(_a), -0.0165))        # light shines along local -z = camera forward
        _s = UsdLux.ShapingAPI.Apply(_l.GetPrim()); _s.CreateShapingConeAngleAttr(80.0); _s.CreateShapingConeSoftnessAttr(0.6); _fring.append(_l)
    head_lamp = lamp; lamp = RingLamp(_fring)
def head_cam(name, y):
    c = UsdGeom.Camera.Define(stage, f"{head.GetPath()}/{name}"); c.CreateFocalLengthAttr(12.0); c.CreateHorizontalApertureAttr(24.0)
    c.CreateClippingRangeAttr(Gf.Vec2f(0.005, 20.0)); x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(0.0155, y, 0.0)); x.AddRotateYOp().Set(-90.0)      # camera -z -> head +x (same as the MuJoCo head cams)
    return str(c.GetPath())
cam_head = head_cam("rgb_cam", -0.038)
def world_cam(name, eye, target):
    c = UsdGeom.Camera.Define(stage, f"/World/{name}"); c.CreateFocalLengthAttr(18.0); c.CreateHorizontalApertureAttr(24.0); c.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50.0))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse(); UsdGeom.Xformable(c).AddTransformOp().Set(m); return f"/World/{name}"
cam_side = world_cam("cam_side", (2.6, -2.2, 0.5), (0.0, 0.0, 0.2))       # low three-quarter view under the pan
cam_under = world_cam("cam_under", (0.7, -0.45, 0.05), (0.0, 0.0, 0.30))      # looking straight up from floor level
stage.GetRootLayer().Export("/output/scene_underbody.usd"); print("[scene] saved /output/scene_underbody.usd", flush=True)

# ---------- pose, align the probe under the rust spot, render
def sensor(path, w, h):   # wraps the camera prim already authored above (spawn=None); Isaac Lab drives the renderer
    return Camera(CameraCfg(prim_path=path, update_period=0, height=h, width=w, spawn=None,
                            data_types=["rgb", "distance_to_image_plane", "semantic_segmentation"],
                            renderer_cfg=IsaacRtxRendererCfg(colorize_semantic_segmentation=True)))
VIDEO = bool(os.environ.get("VIDEO"))
def free_cam(path):
    return Camera(CameraCfg(prim_path=path, update_period=0, height=720, width=1280, data_types=["rgb"], renderer_cfg=IsaacRtxRendererCfg(),
                            spawn=sim_utils.PinholeCameraCfg(focal_length=22.0, horizontal_aperture=24.0, clipping_range=(0.02, 60.0))))
TOUR = bool(os.environ.get("TOUR"))
extra = {"closeup": free_cam("/World/cam_closeup"), "orbit": free_cam("/World/cam_orbit")} if (VIDEO or TOUR or bool(os.environ.get("DEFPREVIEW"))) else {}
cams = {"head": sensor(cam_head, 1280, 720), "side": sensor(cam_side, 1280, 720), "under": sensor(cam_under, 1280, 720)}
if DATASET:
    cams["ds"] = Camera(CameraCfg(prim_path=cam_head, update_period=0, height=720, width=960, spawn=None, data_types=["rgb", "instance_segmentation_fast", "distance_to_image_plane"],
                                  renderer_cfg=IsaacRtxRendererCfg(colorize_instance_segmentation=False)))
if DATASET and FREE:
    cams["free"] = Camera(CameraCfg(prim_path="/World/cam_free", update_period=0, height=960, width=720, spawn=None, data_types=["rgb", "instance_segmentation_fast", "distance_to_image_plane"],
                                    renderer_cfg=IsaacRtxRendererCfg(colorize_instance_segmentation=False)))
sim.reset()
jn = list(robot.joint_names); bn = list(robot.body_names)
def set_joints(**q):
    pos = torch.zeros(1, len(jn), device="cuda:0")
    for k, v in q.items(): pos[0, jn.index(k)] = v
    if "telescope_1_joint" in q: pos[0, jn.index("telescope_2_joint")] = q["telescope_1_joint"]
    global HOLD; HOLD = pos
    robot.write_joint_state_to_sim(pos, torch.zeros_like(pos)); robot.set_joint_position_target(pos)
def root_at(x, y):
    robot.write_root_pose_to_sim_index(root_pose=torch.tensor([[x, y, 0.06, 0, 0, 0, 1.0]], device="cuda:0"))
d = math.radians; TEL = 0.06
def step(n=1):
    for _ in range(n):
        robot.set_joint_position_target(HOLD); robot.write_data_to_sim(); sim.step(); robot.update(1 / 120)
posture = dict(shoulder_joint=d(30), pitch_joint=0.0, head_tilt_joint=d(60), telescope_1_joint=TEL)
spot = data["rust_spots"]["rust_pan_center"]
root_at(0, 0); set_joints(**posture)
step(10)
tip = T(robot.data.body_pos_w)[0][bn.index("probe_plunger_link")].cpu().tolist()
print(f"[scene] plunger at ({tip[0]:.3f},{tip[1]:.3f},{tip[2]:.3f}); rust spot {spot}", flush=True)
root_at(spot[0] - tip[0], spot[1] - tip[1]); set_joints(**posture)
step(120)
tip = T(robot.data.body_pos_w)[0][bn.index("probe_plunger_link")].cpu().tolist()
for b in ("base_link", "head_link", "stage3_link", "probe_plunger_link"):
    p = T(robot.data.body_pos_w)[0][bn.index(b)].cpu().tolist(); print(f"[scene] {b} at ({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})", flush=True)
from isaaclab.utils.math import quat_apply
for b in ("boom_a_link", "stage3_link", "head_link"):
    q = T(robot.data.body_quat_w)[0][bn.index(b)][None]; ex = torch.tensor([[1.0, 0, 0]], device="cuda:0")
    print(f"[scene] {b} local +x in world (quat_apply):", [round(v, 2) for v in quat_apply(q, ex)[0].cpu().tolist()], flush=True)
pan = [g for g in data["geoms"] if g["name"].startswith("floor_pan")]
for g in pan[:3]: print("[scene] pan geom", g["name"], g["pos"], g["size"], flush=True)
print(f"[scene] after alignment plunger z={tip[2]:.3f} (spot underside z={spot[2]:.3f}); gap {1000*(spot[2]-tip[2]):.0f} mm", flush=True)

import numpy as np
def save(arr, path):
    from PIL import Image
    Image.fromarray(arr).save(path)
def shoot(tag, names):
    step(3)
    for n in names:
        c = cams[n]; c.update(dt=1 / 120); o = c.data.output
        rgb = o["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8); save(rgb, f"{OUT}/{n}_{tag}_rgb.png")
        dp = np.nan_to_num(o["distance_to_image_plane"][0].cpu().numpy().squeeze(), posinf=0)
        print(f"[scene] {n}/{tag}: rgb mean {rgb.mean():.1f}; depth min/max {dp[dp > 0].min() if (dp > 0).any() else 0:.3f}/{dp.max():.3f}", flush=True)
        sg = o["semantic_segmentation"][0].cpu().numpy(); save(sg[..., :3].astype(np.uint8), f"{OUT}/{n}_{tag}_seg.png")
        info = c.data.info.get("semantic_segmentation") if hasattr(c.data, "info") and c.data.info else None
        if info and tag == "overview": json.dump(info, open(f"{OUT}/{n}_seg_info.json", "w"), indent=1, default=str)

if DEFPREVIEW:
    from PIL import Image
    # one close-up per defect type (3 random draws each), to check every defect looks right before generating data. Run: -e DEFPREVIEW=1
    root_at(-4.0, 3.0); step(5); dome.GetIntensityAttr().Set(900); lamp.GetIntensityAttr().Set(1e-3); pv = extra["orbit"]; PVD = f"{OUT}/../defects_preview"; os.makedirs(PVD, exist_ok=True)
    fl = UsdLux.SphereLight.Define(stage, "/World/previewfill"); fl.CreateRadiusAttr(0.03); fl.CreateIntensityAttr(1.5e6); UsdGeom.Xformable(fl).AddTranslateOp().Set(Gf.Vec3d(0, 0, 1))
    for _ in range(3): pv.update(dt=1 / 120)
    for t in DF.TYPES:
        for k in range(3):
            ov = D.apply(want=[t])
            if not ov: continue
            path = next(iter(ov)); (fx, fy, fz), nn = D.focus[path]
            if t == "tyre_worn": eye, tgt = (fx - 0.8, fy, 0.12), (fx - 0.2, fy, 0.2)                     # tread seen from the front
            elif t.startswith("tyre"): eye, tgt = (fx, fy + (0.9 if fy > 0 else -0.9), max(0.25, fz)), (fx, fy, fz)       # sidewall from outside
            else: eye, tgt = (fx - 0.32, (fy * 0.3 if abs(fy) > 0.15 else fy - 0.3), max(0.07, fz - 0.12)), (fx, fy, fz)  # from inboard, below
            fl.GetPrim().GetAttribute("xformOp:translate").Set(Gf.Vec3d(eye[0] + 0.05, eye[1], eye[2] + 0.05))
            pv.set_world_poses_from_view(torch.tensor([eye], device="cuda:0"), torch.tensor([tgt], device="cuda:0")); step(2); pv.update(dt=1 / 120); pv.update(dt=1 / 120)
            Image.fromarray(pv.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).save(f"{PVD}/{t}_{k}.jpg", quality=92)
        print(f"[defects] preview {t} done", flush=True)
    app.close(); sys.exit(0)

if TOUR or DATASET:
    # ---- animated inspection tour: the robot drives in under the car on its wheels and inspects many parts, one continuous video.
    # Animation, not physics: base pose and joints are written each frame, wheels spin by distance / radius. Run PLAN_ONLY=1 first to check the route.
    from PIL import Image, ImageDraw, ImageFont, ImageOps
    import itertools
    FPS = int(os.environ.get("FPS", 24)); WR, HB = 0.032, 0.208; SHORT = bool(os.environ.get("SHORT")); V_MAX, W_MAX = (0.4, 1.4) if SHORT else (0.22, 0.9)
    tm = lambda x: x * (0.45 if SHORT else 1.0); TAG = os.environ.get("TAG", "")
    lamp.GetIntensityAttr().Set(2e3)
    bz = float(T(robot.data.body_pos_w)[0][bn.index("base_link")][2]) + 0.002     # resting height found by the physics settle above
    zero6 = torch.zeros(1, 6, device="cuda:0")
    WHEELS = {"wheel_front_left_joint": 1, "wheel_rear_left_joint": 1, "wheel_front_right_joint": -1, "wheel_rear_right_joint": -1}
    def put(x, y, psi, sh, tel, tilt, wl, wr, yaw=0.0):
        q = torch.zeros(1, len(jn), device="cuda:0")
        for k, v in (("shoulder_joint", sh), ("telescope_1_joint", tel), ("telescope_2_joint", tel), ("head_tilt_joint", tilt), ("yaw_joint", yaw)): q[0, jn.index(k)] = v
        for k, side in WHEELS.items(): q[0, jn.index(k)] = wl if side > 0 else wr
        robot.write_root_pose_to_sim_index(root_pose=torch.tensor([[x, y, bz, 0, 0, math.sin(psi / 2), math.cos(psi / 2)]], device="cuda:0"))
        robot.write_root_velocity_to_sim_index(root_velocity=zero6)
        robot.write_joint_state_to_sim(q, torch.zeros_like(q)); robot.set_joint_position_target(q); robot.write_data_to_sim()
        sim.step(); robot.update(1 / 120)
    # -- calibration: where the plunger tip is (relative to the base, yaw 0) for each shoulder / telescope setting, head tilted so the probe points straight up
    cal = []
    for shd in range(0, 111, 5):
        for tl in [i * 0.01 for i in range(0, 14)]:
            put(0, 0, 0, d(shd), tl, d(90 - shd), 0, 0); put(0, 0, 0, d(shd), tl, d(90 - shd), 0, 0)
            tp = T(robot.data.body_pos_w)[0][bn.index("probe_plunger_link")].cpu().tolist()
            cal.append((shd, tl, tp[0], tp[1], tp[2]))
    zs = [c[4] for c in cal]; print(f"[tour] probe-tip height reachable: {min(zs):.3f} .. {max(zs):.3f} m", flush=True)
    # -- targets: (name, xy, underside z)
    def bbox(gm):
        sx, sy, sz = gm["size"][:3]; w, x, y, z = gm["quat"]
        R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        he = (sx, sx, sy) if gm["type"] == "cylinder" else (sx, sy, sz)
        cs = [[gm["pos"][i] + sum(R[i][j] * sg[j] * he[j] for j in range(3)) for i in range(3)] for sg in itertools.product((-1, 1), repeat=3)]
        return [min(c[i] for c in cs) for i in range(3)], [max(c[i] for c in cs) for i in range(3)]
    G = {g["name"]: g for g in data["geoms"]}; RS = data["rust_spots"]

    if DATASET:
        # ---- Phase B: synthetic dataset with domain randomisation, COCO-style annotations + masks. Run: -e DATASET=1 -e N=200 -e SEED=0
        import random, json as _json
        from PIL import Image
        N = int(os.environ.get("N", 200)); rng = random.Random(int(os.environ.get("SEED", 0))); DSD = f"{OUT}/../{os.environ.get('DS_DIR', 'dataset')}"
        for sub in ("images", "masks"): os.makedirs(f"{DSD}/{sub}", exist_ok=True)
        CLS = lambda l: "rust" if l.startswith("rust") else l
        classes = sorted({CLS(l) for l in labels.values()} | {"robot", "tyre_groove"} | set(DF.TYPES)); cid = {c: i + 1 for i, c in enumerate(classes)}      # 0 = background
        prim_class = {f"/World/car/{n}": CLS(l) for n, l in labels.items()}
        ov_now = [{}]
        path_of_ = lambda v: v if isinstance(v, str) else next((x for x in v.values() if isinstance(x, str)), "") if isinstance(v, dict) else ""
        def class_of(path):
            if path in ov_now[0]: return ov_now[0][path]
            if "/groove" in path: return "tyre_groove"
            if path in prim_class: return prim_class[path]
            return "robot" if path.startswith("/World/robot") else None
        tyres = [(bbox(G[n])[0], bbox(G[n])[1]) for n in G if n.startswith("wheel_") or n == "spare_tyre"]
        parts = [g for g in G.values() if g["name"] not in RS and not g["name"].startswith(("wheel_", "spare")) and 0.12 < bbox(g)[0][2] < 0.45 and abs(g["pos"][1]) < 0.6 and abs(g["pos"][0]) < 1.4]
        parts += [dict(g, pos=[g["pos"][0], math.copysign(0.5, g["pos"][1]), g["pos"][2]]) for g in G.values() if g["name"].startswith("wheel_")] * 2     # aim at the tyres too (from inboard)
        boxes = [g for g in G.values() if g["type"] == "box" and bbox(g)[0][2] < 0.33 and not g["name"].startswith(("wheel_", "spare"))]
        bright = lambda: rng.uniform
        kcount = collections.Counter(); targeted = collections.Counter(); why = collections.Counter(); att = collections.Counter(); saved_t = collections.Counter(); chg_hist = collections.deque(maxlen=25); idl_hist = collections.deque(maxlen=25); recent = collections.deque(maxlen=40); unhealthy = False;      # why: rejected tries by (reason, target part)
        cname_ = {v: k for k, v in cid.items()}
        up_ = lambda a_: a_ if FREE else np.rot90(a_, -1)       # head camera is mounted rotated 90 deg: make images upright (the free camera already is)
        susp = [dict(g, pos=[g["pos"][0], g["pos"][1] * 0.7, g["pos"][2]]) for g in G.values() if g["name"].startswith(("shock_", "coil_", "rotor_", "lower_arm", "trailing_arm", "front_arm"))]
        wheelt = [p_ for p_ in parts if p_["name"].startswith("wheel_")]
        import scipy.ndimage as ndi
        HEALTHY = os.environ.get("HEALTHY") == "1"       # no defects at all: healthy tyres / shocks / parts as negatives (half wheels, quarter shocks and suspension, quarter other parts)
        TIGHT = os.environ.get("TIGHT", "1") != "0"; CHG = float(os.environ.get("CHG", "0.12")); MINPX = int(os.environ.get("MINPX", "60")); MINSIDE = int(os.environ.get("MINSIDE", "6"))
        SWAP = ("tyre_worn", "tyre_cut", "tyre_bulge", "strut_leak")      # whole-part material swaps: one box around everything that changed, not many fragments
        GROW = int(os.environ.get("GROW", "25"))      # changed pixels closer than this many px belong to the same patch
        def tight_boxes(m, changed, grow=None, merge=False):
            grow = GROW if grow is None else grow
            """Defect boxes from what really changed: pixels of this defect's mask that differ between the render with and without defects.
            Each connected changed region gets its own tight box; regions that are too small or too thin are dropped (a defect that cannot be seen gets no label)."""
            ch = m & changed
            if int(ch.sum()) < MINPX: return []
            if merge:
                ys, xs = np.where(ch); w, h = int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)
                return [(ch, [int(xs.min()), int(ys.min()), w, h], int(ch.sum()))] if min(w, h) >= MINSIDE else []
            lab, n = ndi.label((ndi.binary_dilation(ch, iterations=grow) & m) | ch); res = []
            for i in range(1, n + 1):
                comp = (lab == i) & ch; ar = int(comp.sum())
                if ar < MINPX: continue
                ys, xs = np.where(comp); w, h = int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)
                if min(w, h) >= MINSIDE: res.append((comp, [int(xs.min()), int(ys.min()), w, h], ar))
            return res
        coco = dict(images=[], annotations=[], categories=[dict(id=cid[c], name=c) for c in classes]); ann_id = 1; made = 0; tries = 0; info_shown = False
        if os.environ.get("CALIB"):       # measure the camera direction for known yaw / tilt (psi = 0, shoulder 30 deg)
            from isaaclab.utils.math import quat_apply as _q0
            for yw, tl in ((0, 0), (90, 0), (-90, 0), (0, 30), (0, -30), (0, 60)):
                put(0, 0, 0, math.radians(30), 0.06, math.radians(tl), 0, 0, math.radians(yw)); put(0, 0, 0, math.radians(30), 0.06, math.radians(tl), 0, 0, math.radians(yw))
                hq0 = T(robot.data.body_quat_w)[0][bn.index("head_link")][None]; f0 = _q0(hq0, torch.tensor([[1.0, 0, 0]], device="cuda:0"))[0].cpu().numpy()
                print(f"[calib] yaw={yw:4d} tilt={tl:4d} -> camera heading {math.degrees(math.atan2(f0[1], f0[0])):7.1f} deg, elevation {math.degrees(math.asin(max(-1, min(1, float(f0[2]))))):6.1f} deg", flush=True)
            app.close(); sys.exit(0)
        for _ in range(3): cams["ds"].update(dt=1 / 120)
        MIN_PER = int(os.environ.get("MIN_PER", 0)); MAX_TRIES = int(os.environ.get("MAX_TRIES", N * 40))
        while (made < N or any(kcount[k] < MIN_PER for k in DF.TYPES)) and tries < MAX_TRIES:
            tries += 1
            needy = [k for k in DF.TYPES if kcount[k] < MIN_PER and not (targeted[k] >= 80 and kcount[k] < 0.05 * targeted[k])]; first = min(needy, key=lambda k: kcount[k]) if needy else None      # skip types that stay invisible after many targeted tries
            # -- random scene: lights, materials, rust patches
            if GARAGE:
                UsdShade.MaterialBindingAPI.Apply(floor_prim.GetPrim()).Bind(rng.choice(garage_floor)[0]); fh = rng.choice(garage_floor)[1]
                lit = rng.random() < 0.8                                                        # sometimes the garage is dark: only the robot's ring light
                for st_ in strips: st_.GetIntensityAttr().Set(rng.uniform(2000, 30000) if lit else 0.0)
                for h in garage_walls: h["color"].GetInput("scale").Set(Gf.Vec4f(*[rng.uniform(0.5, 1.1)] * 3, 1.0))
            dome.GetIntensityAttr().Set(rng.uniform(0, 250) if GARAGE else rng.uniform(80, 1500)); sun.GetIntensityAttr().Set(0 if GARAGE else rng.choice([0, rng.uniform(300, 2500)]))
            if GARAGE and os.environ.get("UFILL", "1") != "0":
                ufill.GetIntensityAttr().Set(10 ** rng.uniform(4.5, 6.2) if rng.random() > 0.25 else 0.0); ufill_t.Set(Gf.Vec3d(rng.uniform(-1.2, 1.2), rng.uniform(-0.5, 0.5), rng.uniform(0.08, 0.22)))
            UsdGeom.Xformable(sun).GetOrderedXformOps()[0].Set(Gf.Vec3f(rng.uniform(-80, -30), rng.uniform(-60, 60), 0))
            for sh, col, mt, rg, _k in shaders:       # PLAIN materials
                f = rng.uniform(0.6, 1.4); sh.GetInput("diffuseColor").Set(Gf.Vec3f(*[min(1.0, c * f * rng.uniform(0.9, 1.1)) for c in col])); sh.GetInput("roughness").Set(float(min(1.0, max(0.15, rg + rng.uniform(-0.25, 0.25)))))
            for h in thandles:                         # textured materials: brightness / tint and roughness scale on the texture nodes
                f = rng.uniform(0.9, 1.9) if os.environ.get("LOOK2") else rng.uniform(0.6, 1.5); rs = rng.uniform(0.7, 1.4); tt = [min(2.8, t * f * rng.uniform(0.9, 1.1)) for t in h["tint"]]
                h["color"].GetInput("scale").Set(Gf.Vec4f(*tt, 1.0)); h["rough"].GetInput("scale").Set(Gf.Vec4f(rs, rs, rs, 1.0))
            if os.environ.get("FOCUS"): first = os.environ["FOCUS"]
            r_ = rng.random()
            grp = {"tyre_cut": wheelt, "tyre_bulge": wheelt, "tyre_worn": wheelt, "strut_leak": [x for x in susp if x["name"].startswith("shock_")], "strut_bent": [x for x in susp if x["name"].startswith("shock_")],
                   "spring_broken": [x for x in susp if x["name"].startswith("coil_")], "rotor_worn": [x for x in susp if x["name"].startswith("rotor_")], "arm_bent": [x for x in susp if x["name"].startswith(("lower_arm", "trailing_arm", "front_arm"))]}.get(first)
            g = (rng.choice({"shock": [x for x in susp if x["name"].startswith("shock_")], "coil": [x for x in susp if x["name"].startswith("coil_")], "rotor": [x for x in susp if x["name"].startswith("rotor_")], "arm": [x for x in susp if x["name"].startswith(("lower_arm", "trailing_arm", "front_arm"))], "surface": parts, "wheel": wheelt}[os.environ["HEALTHY_GROUP"]]) if os.environ.get("HEALTHY_GROUP") else rng.choice(wheelt) if r_ < 0.5 else rng.choice(susp) if r_ < 0.75 else rng.choice(parts)) if HEALTHY else rng.choice(grp) if (grp and (r_ < 0.7 or os.environ.get("FOCUS"))) else rng.choice(wheelt) if r_ < 0.8 else rng.choice(susp) if r_ < 0.9 else rng.choice(parts)       # extra views of tyres and suspension so those defects get seen
            # -- random robot pose: probe tip near a random part, head tilted obliquely so the camera sees along the underside
            if FREE:       # free camera: no arm limits. Robot parked out of the way; camera + ring light placed 18-60 cm from the part, looking at it from below / the side
                cal_ = None; c = (0, 0.0, 0.0, 0.0, 0.0); bx, by, psi, tilt, yaw_ = -2.7, 0.0, 0.0, 0.0, 0.0; att[g["name"]] += 1
                grp_ = [G[n_] for n_ in G if re.sub(r"_-?\d+$", "", n_) == re.sub(r"_-?\d+$", "", g["name"])] if g["name"].startswith("coil_") else [G[g["name"]]]       # a spring is several coil rings: aim at the whole spring
                lo_ = np.min([bbox(x_)[0] for x_ in grp_], axis=0); hi_ = np.max([bbox(x_)[1] for x_ in grp_], axis=0); ctr = (lo_ + hi_) / 2; ext = hi_ - lo_
                if g["name"].startswith("wheel_"): ctr = np.array(G[g["name"]]["pos"], dtype=float); ctr[1] -= math.copysign(0.11, ctr[1])
                aim_ = ctr + np.array([rng.uniform(-0.3, 0.3) * ext[0], rng.uniform(-0.3, 0.3) * ext[1], rng.uniform(-0.3, 0.3) * ext[2]]) * 0.2
                big = float(np.sort(ext)[-1]) if not g["name"].startswith("wheel_") else 0.35
                dist_ = min(0.65, max(0.32 if g["name"].startswith("rotor_") else 0.15 if g["name"].startswith("coil_") else 0.20, big * rng.uniform(*((0.6, 1.2) if g["name"].startswith("coil_") else (0.9, 1.7))))); az_ = rng.uniform(0, 2 * math.pi); el_ = math.radians(rng.uniform(-62, 12))
                if g["name"].startswith("wheel_"): az_ = math.atan2(-math.copysign(1, G[g["name"]]["pos"][1]), 0.0) + rng.uniform(-1.0, 1.0)      # wheels: look at the inner face
                eye_ = aim_ + dist_ * np.array([math.cos(az_) * math.cos(el_), math.sin(az_) * math.cos(el_), math.sin(el_)])
                if not (0.05 <= eye_[2] <= 0.28): why[("free_eye_height", g["name"])] += 1; continue
                if any(lo[0] - 0.03 < eye_[0] < hi[0] + 0.03 and lo[1] - 0.03 < eye_[1] < hi[1] + 0.03 and lo[2] - 0.03 < eye_[2] < hi[2] + 0.03 for lo, hi in tyres): why[("free_eye_in_tyre", g["name"])] += 1; continue
                free_eye, free_aim = eye_, aim_
            else:
                zlo = 0.30 if g["name"].startswith(("wheel_", "shock_", "rotor_", "coil_")) else bbox(g)[0][2]       # for these the robot is parked beside the part, so any arm height is fine
                cs = [c for c in cal if 10 <= c[0] <= 80 and zlo - 0.30 <= c[4] <= zlo - 0.05]       # keep a 5-30 cm stand-off below the part (not contact range, where the ring light's bulbs mirror in the steel)
                att[g["name"]] += 1
                if not cs: why[("no_arm_setting", g["name"])] += 1; continue
                c = rng.choice(cs); psi = rng.uniform(-0.5, 0.5) + rng.choice([0.0, math.pi])
                tx, ty = g["pos"][0] + rng.uniform(-0.2, 0.2), g["pos"][1] + rng.uniform(-0.2, 0.2)
                bx, by = tx - (math.cos(psi) * c[2] - math.sin(psi) * c[3]), ty - (math.sin(psi) * c[2] + math.cos(psi) * c[3])
                gx_, gy_ = G[g["name"]]["pos"][0], G[g["name"]]["pos"][1]
                if g["name"].startswith("wheel_"): bx, by, psi = (gx_ - rng.uniform(0.25, 0.42) if gx_ > 0 else gx_ + rng.uniform(-0.15, 0.15)), math.copysign(rng.uniform(0.0, 0.12), gy_), rng.choice([0.0, math.pi]) + rng.uniform(-0.15, 0.15)       # park the robot near the car centre line, ~55 cm from the tyre face, so the arm can hold a 25-30 cm standoff
                elif g["name"].startswith("shock_"): bx, by, psi = gx_ - math.copysign(rng.uniform(0.40, 0.55), gx_), math.copysign(rng.uniform(0.10, 0.20), gy_), rng.choice([0.0, math.pi]) + rng.uniform(-0.15, 0.15)
                if any(any(lo[0] - 0.02 < bx + math.cos(psi) * a - math.sin(psi) * b < hi[0] + 0.02 and lo[1] - 0.02 < by + math.sin(psi) * a + math.cos(psi) * b < hi[1] + 0.02
                           for a in (-0.3, 0.0, 0.3) for b in (-0.226, 0.0, 0.226)) for lo, hi in tyres): why[("robot_overlaps_tyre", g["name"])] += 1; continue
                side_target = g["name"].startswith(("wheel_", "shock_")) and not os.environ.get("NOAIM")
                if side_target:           # choose the arm setting so the camera sits ~40 cm back from the tyre face / shock (arm reach matches the distance)
                    tp_ = np.array(G[g["name"]]["pos"], dtype=float)
                    if g["name"].startswith("wheel_"): tp_[1] -= math.copysign(0.11, tp_[1])                    # aim at the inner tyre face, not the wheel centre
                    Ox_, Oy_ = bx + math.cos(psi) * (-0.08), by + math.sin(psi) * (-0.08); Ldes = max(0.12, math.hypot(tp_[0] - Ox_, tp_[1] - Oy_) - (rng.uniform(0.30, 0.50) if g["name"].startswith("wheel_") else rng.uniform(0.10, 0.22)))
                    c = min([cc for cc in cal if 0 <= cc[0] <= 80 and cc[4] <= 0.25], key=lambda cc: abs(cc[2] + 0.08 - Ldes))          # head must stay below the floor pan (z 0.30)
                tilt = math.radians(90 - c[0]) - math.radians(rng.uniform(15, 75))
                yaw_ = 0.0
                if not os.environ.get("NOAIM"):          # turn the turntable and tilt the head so the camera looks AT the chosen part (the arm has yaw + tilt for exactly this)
                    from isaaclab.utils.math import quat_apply as _qa
                    aimpt = tp_ if side_target else np.array(G[g["name"]]["pos"], dtype=float)
                    # The head always lies on the line from the turntable axis along the camera heading, so to look at a target: heading = direction turntable -> target (no iteration),
                    # tilt from the height difference. L / head height come from one probe pose (yaw 0, base at origin).
                    put(0, 0, 0, math.radians(c[0]), c[1], 0.0, 0, 0, 0.0); hp0 = T(robot.data.body_pos_w)[0][bn.index("head_link")].cpu().numpy(); Lh = float(hp0[0]) + 0.08; zh = float(hp0[2])
                    Ox, Oy = bx + math.cos(psi) * (-0.08), by + math.sin(psi) * (-0.08); hh = math.atan2(aimpt[1] - Oy, aimpt[0] - Ox); yaw_ = (hh - psi + math.pi) % (2 * math.pi) - math.pi
                    head_x, head_y = Ox + Lh * math.cos(hh), Oy + Lh * math.sin(hh); dh = (aimpt[0] - head_x) * math.cos(hh) + (aimpt[1] - head_y) * math.sin(hh)
                    if dh < 0.12: why[("too_close_to_turntable", g["name"])] += 1; continue              # target too close to the turntable for the head to look back at it: skip this pose
                    tilt = math.atan2(aimpt[2] - zh, dh) - math.radians(c[0])
                    for _it in range(2):                 # refine for the small camera offset from the head link
                        put(bx, by, psi, math.radians(c[0]), c[1], tilt, 0, 0, yaw_); hq_ = T(robot.data.body_quat_w)[0][bn.index("head_link")][None]; hp_ = T(robot.data.body_pos_w)[0][bn.index("head_link")].cpu().numpy()
                        fx_ = _qa(hq_, torch.tensor([[1.0, 0, 0]], device="cuda:0"))[0].cpu().numpy(); fy_ = _qa(hq_, torch.tensor([[0, 1.0, 0]], device="cuda:0"))[0].cpu().numpy()
                        dv = aimpt - (hp_ + 0.0155 * fx_ - 0.038 * fy_)
                        yaw_ += ((math.atan2(dv[1], dv[0]) - math.atan2(fx_[1], fx_[0])) + math.pi) % (2 * math.pi) - math.pi
                        tilt += math.atan2(dv[2], math.hypot(dv[0], dv[1])) - math.asin(max(-1.0, min(1.0, float(fx_[2]))))
                    if os.environ.get("DEBUG"):
                        put(bx, by, psi, math.radians(c[0]), c[1], tilt, 0, 0, yaw_); hq_ = T(robot.data.body_quat_w)[0][bn.index("head_link")][None]; hp_ = T(robot.data.body_pos_w)[0][bn.index("head_link")].cpu().numpy()
                        fx_ = _qa(hq_, torch.tensor([[1.0, 0, 0]], device="cuda:0"))[0].cpu().numpy(); dv = aimpt - hp_
                        print(f"[dbg4] aim at {g['name']}: base=({bx:.2f},{by:.2f}) psi={math.degrees(psi):.0f} yaw={math.degrees(yaw_):.0f} tilt={math.degrees(tilt):.0f} | dist head->target {np.linalg.norm(dv):.2f} m | aim error {math.degrees(math.acos(max(-1, min(1, float(fx_ @ dv) / np.linalg.norm(dv))))):.1f} deg | head z {hp_[2]:.2f}", flush=True)
                    tilt += math.radians(rng.uniform(-8, 8)); yaw_ += math.radians(rng.uniform(-8, 8))        # small jitter: the target isn't always dead centre
            settle = lambda: put(bx, by, psi, math.radians(c[0]), c[1], tilt, 0, 0, yaw_)       # re-writes the exact pose, then steps once: no drift between passes
            settle(); settle()
            # -- pass 1: clean scene. Find what the camera really sees, with 3D points, then put defects ON visible surfaces.
            D.clear(); cam = cams["free" if FREE else "ds"]
            if FREE:
                head_lamp.GetIntensityAttr().Set(0.0)
                _f = free_aim - free_eye; _f = _f / np.linalg.norm(_f); _up = np.array([0.0, 0.0, 1.0]); _r = np.cross(_f, _up); _r = _r / max(np.linalg.norm(_r), 1e-6); _u = np.cross(_r, _f)
                _m = Gf.Matrix4d(_r[0], _r[1], _r[2], 0, _u[0], _u[1], _u[2], 0, -_f[0], -_f[1], -_f[2], 0, free_eye[0], free_eye[1], free_eye[2], 1)       # USD camera: +x right, +y up, -z forward; row-vector convention
                _frt.Set(_m); cam.set_world_poses_from_view(torch.tensor([free_eye.tolist()], dtype=torch.float32, device="cuda:0"), torch.tensor([free_aim.tolist()], dtype=torch.float32, device="cuda:0"))
            settle(); settle(); cam.update(dt=1 / 120); cam.update(dt=1 / 120); out = cam.data.output     # settle so the render matches this pose
            inst0 = out["instance_segmentation_fast"][0].cpu().numpy().squeeze().astype(np.int64); inf0 = cam.data.info
            idl0 = (inf0.get("instance_segmentation_fast") or {}).get("idToLabels", {}) if isinstance(inf0, dict) else {}
            cnt = np.bincount(inst0.ravel(), minlength=1); vis = {}
            for k, v in idl0.items():
                try: iid = int(k)
                except ValueError: continue
                pth = v if isinstance(v, str) else next((x for x in v.values() if isinstance(x, str)), "") if isinstance(v, dict) else ""
                if iid < len(cnt) and cnt[iid] >= 300 and pth.startswith("/World/car/"): vis[pth] = iid
            # camera pose from the head link (Isaac Lab's camera sensor keeps a stale pose for a camera mounted on a moving arm); camera = head frame offset, looks along head +x, ROS axes: right = head +z, down = head -y, forward = head +x
            from isaaclab.utils.math import quat_apply
            if FREE: campos = free_eye; ex_w, ey_w, ez_w = _r, -_u, _f
            hq = T(robot.data.body_quat_w)[0][bn.index("head_link")][None]; hp = T(robot.data.body_pos_w)[0][bn.index("head_link")].cpu().numpy()
            ax = lambda v: quat_apply(hq, torch.tensor([v], dtype=torch.float32, device="cuda:0"))[0].cpu().numpy()
            hx_, hy_, hz_ = ax([1, 0, 0]), ax([0, 1, 0]), ax([0, 0, 1])
            if not FREE: campos = hp + 0.0155 * hx_ - 0.038 * hy_; ex_w, ey_w, ez_w = hz_, -hy_, hx_
            Kc = T(cam.data.intrinsic_matrices)[0].cpu().numpy(); dep0 = out["distance_to_image_plane"][0].cpu().numpy().squeeze(); Hh, Ww = dep0.shape
            uu, vv = np.meshgrid(np.arange(Ww), np.arange(Hh)); dz = dep0[..., None]
            Pw = campos + ez_w * dz + ex_w * ((uu - Kc[0, 2]) / Kc[0, 0])[..., None] * dz + ey_w * ((vv - Kc[1, 2]) / Kc[1, 1])[..., None] * dz
            if FREE and os.environ.get("DEBUG"):       # pose check: 3D points rebuilt from the target's pixels must land inside the part's known box
                _pre = "/World/car/" + re.sub(r"_-?\d+$", "", re.sub(r"\W", "_", g["name"])); _ids = [iid_ for pth_, iid_ in vis.items() if pth_.startswith(_pre)]
                _mk = np.isin(inst0, _ids)
                if _mk.sum() > 50:
                    _c = Pw[_mk].mean(0); _uv = np.argwhere(_mk).mean(0)
                    print(f"[free] {g['name']}: target px {int(_mk.sum())}, centroid at (row {_uv[0]:.0f}/{inst0.shape[0]}, col {_uv[1]:.0f}/{inst0.shape[1]}) | rebuilt 3D {np.round(_c, 2).tolist()} vs part box lo {np.round(lo_, 2).tolist()} hi {np.round(hi_, 2).tolist()} | eye {np.round(free_eye, 2).tolist()} aim {np.round(free_aim, 2).tolist()}", flush=True)
                else: print(f"[free] {g['name']}: target not visible ({int(_mk.sum())} px)", flush=True)
            def surf(iid):                                  # random visible pixel of instance iid -> (world point, normal facing the camera, distance)
                mk = inst0 == iid; inner = mk.copy()
                for dy_, dx_ in ((14, 0), (-14, 0), (0, 14), (0, -14)): inner &= np.roll(mk, (dy_, dx_), (0, 1))          # keep pixels well inside the part, not on its silhouette edge
                ys, xs = np.nonzero(inner if inner.sum() > 50 else mk); j = rng.randrange(len(ys)); y, x = int(ys[j]), int(xs[j]); H, W = inst0.shape; d = 4
                pt = Pw[y, x]; nrm = np.cross(Pw[y, min(x + d, W - 1)] - Pw[y, max(x - d, 0)], Pw[min(y + d, H - 1), x] - Pw[max(y - d, 0), x]); L = np.linalg.norm(nrm)
                if not (np.isfinite(pt).all() and np.isfinite(L) and L > 1e-9): return None
                nrm = nrm / L; view = campos - pt; return (pt, nrm if np.dot(nrm, view) > 0 else -nrm, float(np.linalg.norm(view)))
            def cyl_normal(gm, pt):         # exact outward normal of a cylinder geom at a surface point (depth-gradient normals fail on thin parts)
                from pxr import Gf as _G
                R = _G.Rotation(_G.Quatd(*gm["quat"])); axv = R.TransformDir(_G.Vec3d(0, 0, 1)); ax_ = np.array([axv[0], axv[1], axv[2]]); rel = np.asarray(pt) - np.array(gm["pos"]); a_ = float(rel @ ax_)
                if abs(a_) >= gm["size"][1] - 0.006: return ax_ * math.copysign(1.0, a_)
                rad_ = rel - a_ * ax_; return rad_ / max(np.linalg.norm(rad_), 1e-9)
            names = {pth.split("/")[3]: iid for pth, iid in vis.items() if "/groove" not in pth and "/wearband" not in pth}
            wheels = [n for n in names if n.startswith("wheel_")]; others = [n for n in names if not n.startswith(("wheel_", "spare"))]
            cand = {"oil_leak": others, "grease": others, "rust": others, "tyre_cut": wheels, "tyre_bulge": wheels, "tyre_worn": [n for n in wheels if n in D.groove],
                    "strut_leak": [n for n in names if n.startswith("shock_")], "strut_bent": [n for n in names if n.startswith("shock_")], "spring_broken": [n for n in names if n.startswith("coil_")],
                    "arm_bent": [n for n in names if n.startswith(("lower_arm", "trailing_arm", "front_arm"))], "rotor_worn": [n for n in names if n.startswith("rotor_")]}
            if os.environ.get("DEBUG"):
                gg = {re.sub(r"\W", "_", n): gm for n, gm in G.items()}
                for nm in list(names)[:4]:
                    sp = surf(names[nm])
                    if sp is None or nm not in gg: continue
                    lo, hi = bbox(gg[nm]); print(f"[dbg] {nm}: pixel-point {np.round(sp[0], 3).tolist()} | part bbox lo {np.round(lo, 3).tolist()} hi {np.round(hi, 3).tolist()} | dist {sp[2]:.3f} | campos {np.round(campos, 3).tolist()}", flush=True)
            feas = [k for k in DF.TYPES if cand[k]]
            chosen = [] if HEALTHY else [os.environ["FORCE"]] if os.environ.get("FORCE") and cand.get(os.environ["FORCE"]) else ([first] if first and cand.get(first) else []) + [k for k in sorted(feas, key=lambda k: kcount[k] + rng.random() * 3) if k != first][:rng.choice([0, 1, 1, 2])]
            for kind in chosen:      # favour the defect types seen least so far
                if not cand[kind]: why[("no_visible_host", g["name"])] += 1; continue
                for _ in range(rng.randint(2, 5) if kind in ("oil_leak", "grease", "rust") else 1):
                    nm = rng.choice(cand[kind])
                    if kind in ("tyre_worn", "tyre_cut", "tyre_bulge", "strut_leak", "strut_bent", "spring_broken", "arm_bent", "rotor_worn"): D.place(kind, name=nm)
                    else:
                        sp = surf(names[nm])
                        if sp is not None and (nm.startswith(("shock_", "wheel_"))) and nm.replace("-", "_") in {re.sub(r"\W", "_", n_): n_ for n_ in G}:
                            gm_ = G[{re.sub(r"\W", "_", n_): n_ for n_ in G}[nm]]; nn_ = cyl_normal(gm_, sp[0]); sp = (sp[0], nn_ if np.dot(nn_, campos - sp[0]) > 0 else -nn_, sp[2])
                        if sp is not None:
                            rad_ = min(0.3 * 2 * sp[2], rng.uniform(0.012, 0.06) if kind != "tyre_cut" else rng.uniform(0.012, 0.03)); rad_ = min(0.14, max(rad_, 0.035 * sp[2])) if kind.startswith("tyre") or kind == "strut_leak" else rad_; okp = D.place(kind, point=sp[0], normal=sp[1], radius=rad_)
                            if os.environ.get("DEBUG"):
                                rel = np.asarray(sp[0]) - campos; zc = float(rel @ ez_w); print(f"[dbg3] {kind} on {nm}: placed={okp} radius={rad_:.3f} dist={sp[2]:.3f} normal.view={float(np.dot(sp[1], -rel / max(np.linalg.norm(rel), 1e-9))):.2f} px=({Kc[0, 2] + Kc[0, 0] * float(rel @ ex_w) / zc:.0f},{Kc[1, 2] + Kc[1, 1] * float(rel @ ey_w) / zc:.0f}) last={list(D.active)[-1].split('/')[-1] if D.active else None}", flush=True)
            dd = out["distance_to_image_plane"][0].cpu().numpy().squeeze(); dd = dd[np.isfinite(dd) & (dd > 0.01) & (dd < 3.0)]; dmed = float(np.median(dd)) if dd.size else 0.2
            lamp.GetIntensityAttr().Set(min(1e9, max(500.0, (0.2 if FREE else 1.0) * 3000.0 * (dmed / 0.02) ** 2 * 10 ** rng.uniform(-0.3, 0.5))))       # ring light scaled to the working distance (inverse-square)
            ov = dict(D.active); ov_now[0] = ov
            if os.environ.get("DEBUG") and any(v in ("oil_leak", "grease", "rust", "tyre_cut", "strut_leak", "tyre_bulge", "tyre_worn") for v in ov.values()):
                os.makedirs(f"{DSD}/debug", exist_ok=True); Image.fromarray(np.clip(out["rgb"][0].cpu().numpy()[..., :3].astype(np.float32) * (90.0 / max(1.0, float(out["rgb"][0].cpu().numpy()[..., :3].mean()))), 0, 255).astype(np.uint8)).save(f"{DSD}/debug/t{tries}_pass1.jpg"); dbg_t = tries
                print("[dbg] placed:", {k.split('/')[-1]: v for k, v in ov.items()}, "| pass-1 image saved as t%d" % tries, flush=True)
            # -- pass 2: same pose, defects in place (a physics step is needed so the scene edits reach the renderer)
            settle(); settle(); cam.update(dt=1 / 120); cam.update(dt=1 / 120); out = cam.data.output
            if os.environ.get("DEBUG") and os.path.exists(f"{DSD}/debug/t{tries}_pass1.jpg"): Image.fromarray(np.clip(out["rgb"][0].cpu().numpy()[..., :3].astype(np.float32) * (90.0 / max(1.0, float(out["rgb"][0].cpu().numpy()[..., :3].mean()))), 0, 255).astype(np.uint8)).save(f"{DSD}/debug/t{tries}_pass2.jpg")
            rgb = np.ascontiguousarray(up_(out["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8))); inst = np.ascontiguousarray(up_(out["instance_segmentation_fast"][0].cpu().numpy().squeeze().astype(np.int64)))   # head camera is mounted rotated 90 deg: make images upright
            inf = cam.data.info
            if not info_shown: print("[ds] info keys:", list(inf.keys()) if isinstance(inf, dict) else type(inf), flush=True); info_shown = True
            idl = (inf.get("instance_segmentation_fast") or {}).get("idToLabels", {}) if isinstance(inf, dict) else {}
            changed = None
            if TIGHT and ov:       # pass 3: identical pose and ring light, defects removed -> which pixels did the defects really change?
                raw2 = rgb; D.clear(); settle(); settle(); cam.update(dt=1 / 120); cam.update(dt=1 / 120)
                for _ in range(int(os.environ.get("P3FR", "4"))): settle(); cam.update(dt=1 / 120)       # material swaps need extra frames to reach the renderer
                raw3 = np.ascontiguousarray(up_(cam.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)))
                l2 = ((raw2.astype(np.float32) / 255.0) ** 2.2).mean(-1); l3 = ((raw3.astype(np.float32) / 255.0) ** 2.2).mean(-1)
                changed = np.abs(l2 - l3) / (l2 + l3 + 4e-3) > CHG; chg_hist.append(float(changed.mean())); idl_hist.append(len(idl))
                if os.environ.get("P3SAVE"):
                    os.makedirs(f"{DSD}/debug", exist_ok=True); Image.fromarray(raw3).save(f"{DSD}/debug/{made:06d}_clean.jpg"); Image.fromarray((changed * 255).astype(np.uint8)).save(f"{DSD}/debug/{made:06d}_changed.png")
            if os.environ.get("DEBUG"):
                paths2 = {(v if isinstance(v, str) else str(v)): k for k, v in idl.items()}; cnt2 = np.bincount(inst.ravel(), minlength=1)
                print("[dbg] vis names:", sorted(names)[:6], "| placed:", {k.split('/')[-1]: v for k, v in ov.items()}, "| defect paths in pass-2 info:", [(p.split('/')[-1], int(cnt2[int(k)]) if int(k) < len(cnt2) else -1) for p, k in paths2.items() if '/World/defects' in p or 'wearband' in p][:8], flush=True)
            if os.environ.get("DEBUG"):
                cnt2 = np.bincount(inst.ravel(), minlength=1); pm = {path_of_(v): int(k) for k, v in idl.items()}
                print("[dbg2] placed -> instance px:", {k.split('/')[-1]: (int(cnt2[pm[k]]) if k in pm and pm[k] < len(cnt2) else 'NOT IN INFO') for k in ov}, flush=True)
            # camera auto-exposure + tone mapping: work in linear light, scale to a mid-grey target, compress highlights (Reinhard), back to sRGB-ish gamma
            lin = (rgb.astype(np.float32) / 255.0) ** 2.2; meter = lin[inst > 1] if int((inst > 1).sum()) > 2000 else lin
            if FREE:       # free camera: meter on the target part only, so glare and bright floor don't darken it
                _tp = "/World/car/" + re.sub(r"\W", "_", g["name"]); _tm = np.zeros(inst.shape, bool)
                for _k, _v in idl.items():
                    try:
                        if path_of_(_v) == _tp or (g["name"].startswith("coil_") and path_of_(_v).startswith(re.sub(r"_-?\d+$", "", _tp))): _tm |= inst == int(_k)       # a spring = all its rings
                    except ValueError: pass
                if int(_tm.sum()) > 500: meter = lin[_tm]
            gain = min(300.0, max(0.5, rng.uniform(0.10, 0.25) / max(float(np.median(meter)) if os.environ.get("AEMODE", "median") == "median" else float(meter.mean()), 1e-4))); lin = lin * gain       # meter on the car's parts, not the bright garage walls
            lin = lin * (1.0 + lin / 4.0) / (1.0 + lin); rgb = (np.clip(lin, 0.0, 1.0) ** (1 / 2.2) * 255).astype(np.uint8)
            mask = np.zeros(inst.shape, np.uint8); anns = []; full_px = {}
            for k, v in idl.items():
                path = v if isinstance(v, str) else next((x for x in v.values() if isinstance(x, str)), "") if isinstance(v, dict) else ""
                cl = class_of(path)
                try: m = inst == int(k)
                except ValueError: continue
                if cl is None or m.sum() < (60 if cl in DF.TYPES else 120): continue
                ys, xs = np.where(m); full_px[path] = int(m.sum())
                if changed is not None and cl in DF.TYPES:
                    for comp, bb, ar in tight_boxes(m, changed, merge=cl in SWAP):
                        mask[comp] = cid[cl]; anns.append(dict(id=ann_id, image_id=made, category_id=cid[cl], bbox=bb, area=ar, iscrowd=0, prim=path, bbox_full=[int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)])); ann_id += 1
                    continue
                mask[m] = cid[cl]
                anns.append(dict(id=ann_id, image_id=made, category_id=cid[cl], bbox=[int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)], area=int(m.sum()), iscrowd=0, prim=path)); ann_id += 1
            tname = re.sub(r"\W", "_", g["name"]); tgt = "/World/car/" + tname; tgt_px = full_px.get(tgt, 0) + sum(a["area"] for a in anns if a["prim"] == tgt and tgt not in full_px); bg = float((inst <= 1).mean())
            if FREE and g["name"].startswith("coil_"): tgt_px = sum(v_ for k_, v_ in full_px.items() if k_.startswith("/World/car/" + re.sub(r"_-?\d+$", "", tname)))       # whole spring, not one ring
            _fr_ = float(os.environ.get("FREE_MINFRAC", "0.05")) * (0.4 if g["name"].startswith("coil_") else 1.0) * rgb.shape[0] * rgb.shape[1]       # springs are small: lower threshold
            _why = "few_annotations" if len(anns) < 4 else "too_dark" if rgb.mean() < 4 else "background" if bg > 0.35 else "target_small" if (tgt_px < 250 and not g["name"].startswith("wheel_")) or (FREE and tgt_px < _fr_) else None
            if _why:
                why[("quality_" + _why, g["name"])] += 1
                if FREE:       # keep a few rejected images (reason in the file name) to see what the filter dislikes
                    os.makedirs(f"{DSD}/rejected", exist_ok=True)
                    if len(os.listdir(f"{DSD}/rejected")) < 24: Image.fromarray(rgb).save(f"{DSD}/rejected/{tries:04d}_{_why}_{tname}.jpg", quality=85)
                continue
            vis_types = {cname_[a["category_id"]] for a in anns if cname_[a["category_id"]] in DF.TYPES}; kcount.update(vis_types); saved_t[g["name"]] += 1; targeted[first] += 1 if first else 0; Image.fromarray(rgb).save(f"{DSD}/images/{made:06d}.jpg", quality=95); Image.fromarray(mask).save(f"{DSD}/masks/{made:06d}.png")
            coco["images"].append(dict(id=made, defects=sorted(vis_types), defects_placed=sorted(set(ov.values())), file_name=f"images/{made:06d}.jpg", mask=f"masks/{made:06d}.png", width=rgb.shape[1], height=rgb.shape[0], target=g["name"])); coco["annotations"] += anns; made += 1
            recent.append((bool(ov), bool(vis_types)))
            if len(recent) == 40 and sum(1 for p_, v_ in recent if p_) >= 10 and sum(1 for p_, v_ in recent if p_ and v_) < 0.15 * sum(1 for p_, v_ in recent if p_):       # health check: defects are being placed but none are seen -> this process has gone bad; stop so a fresh one can take over
                print(f"[ds] HEALTH: only {sum(1 for p_, v_ in recent if p_ and v_)} of the last {sum(1 for p_, v_ in recent if p_)} placed-defect images show a visible defect; stopping this batch", flush=True); unhealthy = True; break
            if made % 25 == 0:
                _json.dump(coco, open(f"{DSD}/annotations.json", "w")); _json.dump(cid, open(f"{DSD}/classes.json", "w"), indent=1)       # checkpoint
                print("[ds] target attempts/saved:", {n_: f"{att[n_]}/{saved_t[n_]}" for n_ in sorted(att) if n_.startswith(("wheel_", "shock_", "coil_", "rotor_", "lower_arm", "trailing_arm", "front_arm"))}, "| rejections:", {f"{r_}:{n_}": c_ for (r_, n_), c_ in why.most_common(30)}, flush=True)
                print(f"[ds] health: changed-pixel fraction {np.mean(chg_hist) if chg_hist else 0:.4f}, instance ids per image {np.mean(idl_hist) if idl_hist else 0:.0f}", flush=True)
                print(f"[ds] {made}/{N} images, {ann_id - 1} annotations, {tries} tries | images per defect type: " + " ".join(f"{k}={kcount[k]}/{targeted[k]}" for k in DF.TYPES) + " (visible/targeted)", flush=True)
        _json.dump(coco, open(f"{DSD}/annotations.json", "w")); _json.dump(cid, open(f"{DSD}/classes.json", "w"), indent=1)
        print("[ds] final target attempts/saved:", {n_: f"{att[n_]}/{saved_t[n_]}" for n_ in sorted(att)}, "| rejections:", {f"{r_}:{n_}": c_ for (r_, n_), c_ in why.most_common(30)}, flush=True)
        print(f"[ds] done: {made} images, {ann_id - 1} annotations, {len(classes)} classes -> {DSD}", flush=True); app.close(); sys.exit(3 if unhealthy else 0)
    ORDER = os.environ.get("STOPS", "rust_crossmember,transmission_pan,catalytic_converter,rust_rocker_L,rust_pan_seam,rust_pan_center,fuel_tank,resonator,muffler").split(",")
    targets, skipped = [], []
    for nm in ORDER:
        if nm in RS: xy, zt = RS[nm][:2], RS[nm][2]
        else: lo, hi = bbox(G[nm]); xy, zt = G[nm]["pos"][:2], lo[2]
        cands = [c for c in cal if abs(c[4] - zt) <= 0.004 and 10 <= c[0] <= 85]
        if not cands: skipped.append((nm, round(zt, 3))); continue
        c = min(cands, key=lambda c: (abs(c[4] - zt) * 1000 + abs(c[0] - 35) * 0.05))
        targets.append(dict(name=nm, xy=xy, z=zt, sh=c[0], tel=c[1], off=(c[2], c[3])))
    print("[tour] stops:", [t["name"] for t in targets], "| unreachable (skipped):", skipped, flush=True)
    # -- base goal + heading per stop (fixed point: heading = direction of travel, goal = target - R(heading) * tip offset)
    cur = (float(os.environ.get("START_X", -2.7)), 0.0); prev = cur; goals = []
    for t in targets:
        psi = 0.0; gxy = (t["xy"][0] - t["off"][0], t["xy"][1] - t["off"][1])
        for _ in range(8):
            if math.hypot(gxy[0] - prev[0], gxy[1] - prev[1]) > 0.1: psi = math.atan2(gxy[1] - prev[1], gxy[0] - prev[0])
            gxy = (t["xy"][0] - (math.cos(psi) * t["off"][0] - math.sin(psi) * t["off"][1]), t["xy"][1] - (math.sin(psi) * t["off"][0] + math.cos(psi) * t["off"][1]))
        t["goal"], t["psi"] = gxy, psi; prev = gxy
    # -- timeline of per-frame states
    fr = []; S = dict(x=cur[0], y=cur[1], psi=0.0, sh=0.0, tel=0.0, tilt=0.0, wl=0.0, wr=0.0)
    def emit(cap, ph, zoom=0.0): fr.append(dict(S, cap=cap, ph=ph, zoom=zoom))
    ss = lambda u: u * u * (3 - 2 * u)
    def wait(sec, cap, ph, zoom=0.0):
        for _ in range(int(tm(sec) * FPS)): emit(cap, ph, zoom)
    def turn_to(g, cap, zoom=0.0):
        dpsi = (g - S["psi"] + math.pi) % (2 * math.pi) - math.pi; n = max(1, int(abs(dpsi) / W_MAX * FPS)); p0 = S["psi"]; prev_u = 0.0
        for i in range(1, n + 1):
            u = ss(i / n); dp = dpsi * (u - prev_u); prev_u = u; S["psi"] = p0 + dpsi * u
            w = dp * FPS; S["wl"] += (-w * HB) / WR / FPS; S["wr"] += (w * HB) / WR / FPS; emit(cap, "turn", zoom)
    def drive_to(gx, gy, cap, zoom=0.0):
        dist = math.hypot(gx - S["x"], gy - S["y"])
        if dist < 0.01: return
        n = max(1, int(dist / V_MAX * FPS * (1.0 if SHORT else 1.4))); x0, y0 = S["x"], S["y"]; prev_u = 0.0
        for i in range(1, n + 1):
            u = ss(i / n); S["x"] = x0 + (gx - x0) * u; S["y"] = y0 + (gy - y0) * u
            S["wl"] += dist * (u - prev_u) / WR; S["wr"] = S["wl"]; prev_u = u; emit(cap, "drive", zoom)
    def arm_to(sh, tel, tilt, sec, cap, ph, zoom=1.0):
        a = (S["sh"], S["tel"], S["tilt"]); n = max(1, int(tm(sec) * FPS))
        for i in range(1, n + 1):
            u = ss(i / n); S["sh"], S["tel"], S["tilt"] = [a[k] + ((sh, tel, tilt)[k] - a[k]) * u for k in range(3)]; emit(cap, ph, zoom)
    wait(4.0, "Under-body inspection robot approaching the car", "start")
    for k, t in enumerate(targets):
        tag = f"stop {k + 1}/{len(targets)}: {t['name']}"
        turn_to(t["psi"], f"{tag} | turning to line up"); drive_to(*t["goal"], f"{tag} | driving in")
        tilt_up = math.radians(90) - math.radians(t["sh"]); sh_r = math.radians(t["sh"])
        arm_to(sh_r, t["tel"], tilt_up, 3.5, f"{tag} | unfolding arm", "unfold")
        wait(3.5, f"{tag} | probe contact", "contact", 1.0)
        arm_to(sh_r, t["tel"], tilt_up - math.radians(55), 2.5, f"{tag} | head camera scanning", "scan")
        wait(2.0, f"{tag} | head camera scanning", "scan", 1.0)
        arm_to(sh_r, t["tel"], tilt_up, 2.0, f"{tag} | probe contact", "contact")
        arm_to(0.0, 0.0, 0.0, 3.0, f"{tag} | folding arm", "fold", 0.5)
    wait(5.0, "Inspection complete", "end")
    print(f"[tour] {len(fr)} frames at {FPS} fps = {len(fr) / FPS:.0f} s ({len(fr) / FPS / 60:.1f} min)", flush=True)
    # -- route check: robot footprint vs tyres (xy boxes) along the whole route
    tyres = [(bbox(G[n])[0], bbox(G[n])[1], n) for n in G if n.startswith("wheel_") or n == "spare_tyre"]
    bad = set()
    for f in fr[::3]:
        c, sn = math.cos(f["psi"]), math.sin(f["psi"])
        for a in [i * 0.05 - 0.30 for i in range(13)]:
            for b in (-0.226, 0.226):
                for lx, ly in ((a, b), (b * 300 / 226, a * 226 / 300)):
                    px, py = f["x"] + c * lx - sn * ly, f["y"] + sn * lx + c * ly
                    for lo, hi, n in tyres:
                        if lo[0] - 0.02 < px < hi[0] + 0.02 and lo[1] - 0.02 < py < hi[1] + 0.02: bad.add(n)
    print("[tour] footprint hits tyres:", sorted(bad) or "none", flush=True)
    if os.environ.get("PLAN_ONLY"): app.close(); sys.exit(0)
    # -- render
    FD = f"{OUT}/tour_frames{TAG}"; os.makedirs(FD, exist_ok=True)
    try: FONT = ImageFont.load_default(size=30); FONT2 = ImageFont.load_default(size=22)
    except Exception: FONT = FONT2 = ImageFont.load_default()
    for nm in ("wheel_front_R", "wheel_rear_R", "spare_tyre"):         # near-side wheels hidden in the tour so the side camera can see the robot
        UsdGeom.Imageable(stage.GetPrimAtPath(f"/World/car/{nm}")).MakeInvisible()
    for _ in range(3): [c.update(dt=1 / 120) for c in (extra["orbit"], cams["head"])]
    cx = fr[0]["x"]; zoom = 0.0; t0 = time.time(); chase = extra["orbit"]; PREVIEW = bool(os.environ.get("PREVIEW"))
    keep = {i + 20 for i in range(1, len(fr)) if fr[i]["ph"] == "contact" and fr[i - 1]["ph"] == "unfold"} if PREVIEW else None
    for i, f in enumerate(fr):
        if keep is not None:
            if i not in keep: continue
            cx, zoom = f["x"], f["zoom"]
        put(f["x"], f["y"], f["psi"], f["sh"], f["tel"], f["tilt"], f["wl"], f["wr"])
        cx += (f["x"] - cx) * 0.08; zoom += (f["zoom"] - zoom) * 0.06; dist = 1.9 - 0.4 * zoom
        # low camera near floor level, looking in under the car; from the front or rear when the robot is by the front / rear tyres, else from the side
        fa = ss(min(1.0, max(0.0, (-0.3 - cx) / 0.8))); ra = 0.0
        sd = 1.7 - 0.3 * zoom
        ex = (cx - 0.3) * (1 - fa - ra) + (cx - 2.2) * fa + (cx + 1.5) * ra
        ey = (f["y"] - sd) * (1 - fa - ra) + f["y"] * fa + (f["y"] - 0.6) * ra
        chase.set_world_poses_from_view(torch.tensor([[ex, ey, 0.17]], device="cuda:0"), torch.tensor([[cx, f["y"], 0.15]], device="cuda:0"))
        chase.update(dt=1 / FPS); cams["head"].update(dt=1 / FPS)
        im = Image.fromarray(chase.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8))
        hd = Image.fromarray(cams["head"].data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8)).resize((400, 225))
        hd = ImageOps.autocontrast(hd, cutoff=1, preserve_tone=True)              # auto-exposure for the inset
        dr = ImageDraw.Draw(im); dr.rectangle((0, 0, im.width, 78), fill=(12, 12, 16))
        dr.text((18, 8), "Under-body inspection robot  -  animated tour (Isaac Sim; near-side wheels hidden for the camera)", font=FONT2, fill=(170, 170, 180)); dr.text((18, 36), f["cap"], font=FONT, fill=(255, 255, 255))
        im.paste(hd, (im.width - 420, im.height - 245)); dr.rectangle((im.width - 421, im.height - 246, im.width - 19, im.height - 19), outline=(255, 255, 255), width=2)
        dr.text((im.width - 414, im.height - 276), "head camera", font=FONT2, fill=(255, 255, 255))
        im.save(f"{FD}/{i:05d}.jpg", quality=90)
        if i % 120 == 0: print(f"[tour] frame {i}/{len(fr)}  {time.time() - t0:.0f} s elapsed", flush=True)
    print("[tour] done", flush=True); app.close(); sys.exit(0)

if VIDEO:
    import shutil
    FPS, SUB = 30, 4                                   # 4 physics steps (dt 1/120) per frame
    lamp.GetIntensityAttr().Set(3e3)
    final = dict(posture); folded = dict(shoulder_joint=0.0, pitch_joint=0.0, head_tilt_joint=0.0, telescope_1_joint=0.0)
    def target(q):
        pos = torch.zeros(1, len(jn), device="cuda:0")
        for k, v in q.items(): pos[0, jn.index(k)] = v
        pos[0, jn.index("telescope_2_joint")] = q["telescope_1_joint"]; return pos
    def lerp(a, b, t): return {k: a[k] + (b[k] - a[k]) * t for k in a}
    ease = lambda t: t * t * (3 - 2 * t)
    def pose_at(t):             # 0-3 s unfold to the overhead posture, 3-4 s hold, 4-6 s head tilt sweep 60 -> 0 -> 60 deg
        if t < 3: return lerp(folded, final, ease(t / 3))
        if t < 4: return final
        u = (t - 4) / 2; tilt = d(60) * (1 - math.sin(math.pi * u)); return {**final, "head_tilt_joint": tilt}
    def look(cam, eye, tgt): cam.set_world_poses_from_view(torch.tensor([eye], device="cuda:0"), torch.tensor([tgt], device="cuda:0"))
    def record(name, seconds, cam_names, cam_pose):
        root = f"{OUT}/video_frames/{name}"; shutil.rmtree(root, ignore_errors=True)
        for c in cam_names: os.makedirs(f"{root}/{c}")
        HOLD_set = lambda q: globals().__setitem__("HOLD", target(q))
        set_joints(**folded); HOLD_set(folded); step(30)
        for f in range(int(seconds * FPS)):
            t = f / FPS; HOLD_set(pose_at(t)); step(SUB)
            for c in cam_names:
                cam = extra.get(c) or cams[c]
                if c in extra: look(cam, *cam_pose(c, t))
                cam.update(dt=SUB / 120); save(cam.data.output["rgb"][0].cpu().numpy()[..., :3].astype(np.uint8), f"{root}/{c}/{f:04d}.png")
        for c in cam_names: print(f"[scene] frames for {name}/{c}: {int(seconds * FPS)} in {root}/{c}", flush=True)   # encode on the host: sim/demo/make_videos.sh
    for _ in range(3): [c.update(dt=1 / 120) for c in list(extra.values()) + [cams["head"]]]
    # arm motion: a fixed close-up beside the arm, plus what the head camera sees
    record("arm_motion", 6, ["closeup", "head"], lambda c, t: ((0.45, -0.75, 0.10), (-0.12, 0.0, 0.20)))
    # whole robot + chassis: slow 360 deg orbit at low height (floor pan is see-through when XRAY=1)
    record("robot_chassis_orbit", 12, ["orbit"], lambda c, t: ((0.2 + 2.8 * math.cos(2 * math.pi * t / 12), 2.8 * math.sin(2 * math.pi * t / 12), 0.45), (0.0, 0.0, 0.22)))
    print("[scene] videos done", flush=True); app.close(); sys.exit(0)

t0 = time.time()
for _ in range(3): cams["head"].update(dt=1 / 120)       # warm up the renderer
for k, inten in (("lamp_lo", 3e2), ("lamp_mid", 3e3), ("lamp_hi", 3e4)):
    lamp.GetIntensityAttr().Set(inten); shoot(k, ["head"])
lamp.GetIntensityAttr().Set(3e3)
for tilt in (20, 0):          # oblique looks: camera axis 50 / 30 deg above horizontal, so it sees along the pan, not 12 mm of it
    set_joints(**{**posture, "head_tilt_joint": d(tilt)}); step(60); shoot(f"tilt{tilt}", ["head"])
shoot("overview", ["side", "under"])
print(f"[scene] done in {time.time() - t0:.0f} s; outputs in /output/scene", flush=True)
app.close()

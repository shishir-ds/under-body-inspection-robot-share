"""Minimal render check: ground + cube + light + Isaac Lab Camera sensor, saves one PNG. Isolates the renderer from the scene.
Run: sim/container/dev_container.sh start; sim/container/dev_container.sh run sim/scene/render_probe.py"""
import sys, os, time, faulthandler
sys.stdout.reconfigure(line_buffering=True); sys.path.append("/project")
faulthandler.dump_traceback_later(300, repeat=True, file=sys.stderr)       # shows where a hang is
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
import numpy as np, torch
import isaaclab.sim as sim_utils
from isaaclab.sensors.camera import Camera, CameraCfg
from isaaclab_physx.renderers import IsaacRtxRendererCfg
from PIL import Image
os.makedirs("/output/scene", exist_ok=True)
sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device="cuda:0"))
sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
sim_utils.DomeLightCfg(intensity=1000.0).func("/World/dome", sim_utils.DomeLightCfg(intensity=1000.0))
sim_utils.CuboidCfg(size=(0.3, 0.3, 0.3), visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.2, 0.1)),
                    semantic_tags=[("class", "cube")]).func("/World/cube", sim_utils.CuboidCfg(size=(0.3, 0.3, 0.3), visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.2, 0.1)), semantic_tags=[("class", "cube")]), translation=(0, 0, 0.15))
cam = Camera(CameraCfg(prim_path="/World/cam", update_period=0, height=360, width=640, data_types=["rgb", "distance_to_image_plane", "semantic_segmentation"],
                       renderer_cfg=IsaacRtxRendererCfg(colorize_semantic_segmentation=True),
                       spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, horizontal_aperture=24.0, clipping_range=(0.02, 50.0))))
sim.reset()
cam.set_world_poses_from_view(torch.tensor([[1.5, -1.5, 1.0]], device="cuda:0"), torch.tensor([[0.0, 0.0, 0.15]], device="cuda:0"))
for i in range(6):
    t = time.time(); sim.step(); cam.update(dt=1 / 120)
    rgb = cam.data.output["rgb"][0].cpu().numpy()
    print(f"[probe] frame {i}: {time.time() - t:.1f} s, rgb {rgb.shape} mean {rgb[..., :3].mean():.1f}", flush=True)
Image.fromarray(rgb[..., :3].astype(np.uint8)).save("/output/scene/probe_rgb.png")
seg = cam.data.output["semantic_segmentation"][0].cpu().numpy(); Image.fromarray(seg[..., :3].astype(np.uint8)).save("/output/scene/probe_seg.png")
print("[probe] OK", flush=True); app.close()

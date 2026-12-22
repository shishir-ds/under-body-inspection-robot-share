"""Autonomous underbody inspection run with full capture (local, MuJoCo).

The robot sequences itself through an inspection with no manual input:
  0. joint self-test  - sweep every actuated joint + spin the wheels, logging
     that each reaches its commanded position (a health check of all DOF);
  1. drive under the car;
  2. for each rust-prone spot: aim the sensors up at it, log the laser /
     ultrasonic / joint readings, capture how the head camera sees the chassis
     (RGB + depth + a segmentation 'parts' view), add the depth to a growing
     3D point-cloud scan, then press the spring probe and log the contact force.

Outputs (outputs/inspection/):
  sensor_log.csv        every reading at every spot
  selftest_log.csv      joint self-test results
  rgb_<spot>.png        what the RGB camera sees
  depth_<spot>.png      depth view
  seg_<spot>.png        parts the camera sees, colour-coded (+ parts_seen.txt)
  underbody_scan.ply    accumulated 3D scan of the underbody
  flythrough.mp4        3rd-person video of the whole run (if ffmpeg present)

Run:  python3 localsim/autonomous_inspect.py
Needs the Renderer, which wants a GL backend - works on a Mac desktop.
"""
import csv
import base64
import colorsys
import datetime
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import mujoco
import build_mjcf

OUT = Path(__file__).resolve().parents[1] / "outputs" / "inspection"
OUT.mkdir(parents=True, exist_ok=True)
H, W = 480, 640

build_mjcf.patch_urdf()
_, SPOTS = build_mjcf.build(inspect=True)
M = mujoco.MjModel.from_xml_path(str(build_mjcf.INSPECT_SCENE))
D = mujoco.MjData(M)

def aid(n):  return mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
def qadr(n): return M.jnt_qposadr[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_JOINT, n)]
def sread(n):
    i = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_SENSOR, n)
    return float(D.sensordata[M.sensor_adr[i]])

base_q = M.jnt_qposadr[M.body_jntadr[
    mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]
plunger_body = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "probe_plunger_link")
plunger_geoms = {g for g in range(M.ngeom) if M.geom_bodyid[g] == plunger_body}
ARM = ["yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "head_tilt_joint"]
WHEELS = ["vel_" + w for w in ("wheel_front_left_joint", "wheel_front_right_joint",
                               "wheel_rear_left_joint", "wheel_rear_right_joint")]
POSTURE = dict(pos_shoulder_joint=np.deg2rad(30), pos_pitch_joint=0.0,
               pos_head_tilt_joint=np.deg2rad(60))

renderer = mujoco.Renderer(M, H, W)
fly_cam = mujoco.MjvCamera()
fly_cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
fly_cam.trackbodyid = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "base_link")
fly_cam.distance, fly_cam.elevation, fly_cam.azimuth = 1.6, -20, 90
frames = []

def hold(**extra):
    for k, v in {**POSTURE, **extra}.items():
        D.ctrl[aid(k)] = v

def settle(n, grab_every=0):
    for i in range(n):
        mujoco.mj_step(M, D)
        if grab_every and i % grab_every == 0:
            renderer.update_scene(D, camera=fly_cam)
            frames.append(renderer.render().copy())

def tip_xyz():
    g = min(plunger_geoms)
    p = D.geom_xpos[g].copy(); p[2] += M.geom_size[g][1]
    return p

def align_under(x, y):
    t = tip_xyz()
    D.qpos[base_q] += x - t[0]
    D.qpos[base_q + 1] += y - t[1]

def probe_force():
    tot = 0.0; c6 = np.zeros(6)
    for i in range(D.ncon):
        c = D.contact[i]
        if (c.geom1 in plunger_geoms or c.geom2 in plunger_geoms):
            mujoco.mj_contactForce(M, D, i, c6); tot += abs(c6[0])
    return tot

# ---------- capture helpers ----------
def _save_png(arr, path):
    from PIL import Image
    Image.fromarray(arr).save(path)

def _color(idx):
    h = (idx * 0.61803398875) % 1.0
    r, g, b = colorsys.hsv_to_rgb(h, 0.65, 0.95)
    return np.array([r, g, b]) * 255

def capture(tag):
    """RGB + depth + segmentation from rgb_cam; returns parts seen + depth cloud."""
    renderer.update_scene(D, camera="rgb_cam")
    rgb = renderer.render().copy()
    _save_png(rgb, OUT / f"rgb_{tag}.png")

    renderer.enable_depth_rendering()
    renderer.update_scene(D, camera="rgb_cam")
    depth = renderer.render().copy()
    renderer.disable_depth_rendering()
    dvis = depth.copy(); dvis[dvis > 1.0] = 1.0
    dvis = (255 * (1 - dvis / max(dvis.max(), 1e-6))).astype(np.uint8)
    _save_png(dvis, OUT / f"depth_{tag}.png")

    renderer.enable_segmentation_rendering()
    renderer.update_scene(D, camera="rgb_cam")
    seg = renderer.render().copy()        # HxWx2: [:,:,0]=geom id
    renderer.disable_segmentation_rendering()
    gids = seg[:, :, 0]
    segimg = np.zeros((H, W, 3), np.uint8)
    seen = {}
    for gid in np.unique(gids):
        if gid < 0:
            continue
        name = mujoco.mj_id2name(M, mujoco.mjtObj.mjOBJ_GEOM, int(gid))
        if not name:
            continue                      # unnamed robot geoms -> leave black
        segimg[gids == gid] = _color(int(gid)).astype(np.uint8)
        seen[name] = int((gids == gid).sum())
    _save_png(segimg, OUT / f"seg_{tag}.png")
    return seen, depth, rgb

CLOUD = []
def add_cloud(depth, stride=4):
    """Back-project the depth image to world points and accumulate the scan."""
    cid = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_CAMERA, "rgb_cam")
    campos = D.cam_xpos[cid].copy()
    cammat = D.cam_xmat[cid].reshape(3, 3)
    fy = (H / 2) / np.tan(np.deg2rad(M.cam_fovy[cid]) / 2); fx = fy
    for i in range(0, H, stride):
        for j in range(0, W, stride):
            z = depth[i, j]
            if z <= 0 or z > 1.5:         # ignore sky / far
                continue
            x = (j - W / 2) / fx * z
            y = -(i - H / 2) / fy * z
            p_cam = np.array([x, y, -z])  # camera looks down -z
            CLOUD.append(campos + cammat @ p_cam)

def save_ply(path):
    pts = np.array(CLOUD)
    with open(path, "w") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(pts)}\n")
        f.write("property float x\nproperty float y\nproperty float z\nend_header\n")
        for p in pts:
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")

# ---------- live dashboard + report ----------
DASH = []          # dashboard video frames (camera + sensor panel)
REPORT = []        # per-spot findings for the HTML report
PW = 380           # dashboard side-panel width

def dash_grab(spot, status, defects):
    """Render the head camera now and compose a dashboard frame (camera + live
    sensor panel) for the inspection video."""
    renderer.update_scene(D, camera="rgb_cam")
    rgb = renderer.render().copy()
    laser = sread("laser_range") * 1000
    ultra = sread("ultrasonic_range") * 1000
    canvas = Image.new("RGB", (W + PW, H), (18, 20, 24))
    canvas.paste(Image.fromarray(rgb), (0, 0))
    d = ImageDraw.Draw(canvas)
    x0 = W + 16
    d.text((x0, 16), "UNDER-BODY INSPECTION - LIVE", fill=(120, 200, 255))
    lines = [
        ("", ""),
        ("target", spot),
        ("status", status),
        ("", ""),
        ("laser", "no echo" if laser < 0 else f"{laser:6.1f} mm"),
        ("ultrasonic", "no echo" if ultra < 0 else f"{ultra:6.1f} mm"),
        ("probe force", f"{probe_force():6.1f} N"),
        ("", ""),
        ("shoulder", f"{np.degrees(D.qpos[qadr('shoulder_joint')]):6.1f} deg"),
        ("head tilt", f"{np.degrees(D.qpos[qadr('head_tilt_joint')]):6.1f} deg"),
        ("telescope", f"{D.qpos[qadr('telescope_1_joint')] * 1000:6.1f} mm"),
        ("", ""),
        ("defects so far", str(defects)),
    ]
    y = 44
    for k, v in lines:
        if k:
            d.text((x0, y), f"{k:<14}", fill=(150, 160, 170))
            d.text((x0 + 130, y), str(v), fill=(235, 240, 245))
        y += 26
    DASH.append(np.asarray(canvas))

def write_report(path, parts, n_spots, dash_name="dashboard.mp4", movie_name="flythrough.mp4"):
    defects = [r for r in REPORT if r["defect"]]
    def _thumb(name):
        p = OUT / name
        if not p.exists():
            return ""
        b = base64.b64encode(p.read_bytes()).decode()
        return f'<img src="data:image/png;base64,{b}" width="240">'
    rows = "".join(
        f"<tr><td>{r['spot']}</td><td>{r['laser']}</td><td>{r['ultra']}</td>"
        f"<td>{r['probe']}</td><td>{r['severity']}</td>"
        f"<td>({r['x']:.0f},{r['y']:.0f},{r['z']:.0f})</td></tr>"
        for r in REPORT)
    cards = "".join(
        f'<div class=card><h3>{r["spot"]} &mdash; {r["severity"]}</h3>'
        f'<p>type: rust &middot; probe {r["probe"]} &middot; laser {r["laser"]} mm '
        f'&middot; at ({r["x"]:.0f}, {r["y"]:.0f}, {r["z"]:.0f}) mm</p>'
        f'{_thumb("rgb_"+r["spot"]+".png")} {_thumb("seg_"+r["spot"]+".png")}</div>'
        for r in defects)
    inv = "".join(f"<li>{k} <span>{v} px</span></li>"
                  for k, v in sorted(parts.items(), key=lambda kv: -kv[1]))
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    html = f"""<!doctype html><meta charset=utf-8>
<title>Underbody inspection report</title>
<style>
 body{{font:15px/1.5 -apple-system,Segoe UI,Roboto,sans-serif;margin:0;background:#0f1216;color:#e6eaf0}}
 header{{background:#151a21;padding:22px 32px;border-bottom:1px solid #263040}}
 h1{{margin:0;font-size:22px}} .sub{{color:#8b97a6}}
 .wrap{{padding:24px 32px;max-width:1100px}}
 .kpis{{display:flex;gap:16px;margin:8px 0 24px}}
 .kpi{{background:#151a21;border:1px solid #263040;border-radius:10px;padding:14px 18px;min-width:120px}}
 .kpi b{{font-size:26px;display:block}} .kpi span{{color:#8b97a6;font-size:13px}}
 table{{border-collapse:collapse;width:100%;margin:10px 0 28px}}
 th,td{{text-align:left;padding:8px 10px;border-bottom:1px solid #263040}}
 th{{color:#8b97a6;font-weight:600}}
 .card{{background:#151a21;border:1px solid #263040;border-radius:10px;padding:16px;margin:12px 0}}
 .card img{{border-radius:6px;margin-right:8px;vertical-align:top}}
 ul{{columns:3;list-style:none;padding:0}} li span{{color:#8b97a6}}
 h2{{border-bottom:1px solid #263040;padding-bottom:6px;margin-top:32px}}
 a{{color:#6cb6ff}}
</style>
<header><h1>Under-body inspection report</h1>
<div class=sub>XUV700-style underbody &middot; generated {now} &middot; MuJoCo local sim</div></header>
<div class=wrap>
 <div class=kpis>
  <div class=kpi><b>{n_spots}</b><span>spots inspected</span></div>
  <div class=kpi><b>{len(defects)}</b><span>defects found</span></div>
  <div class=kpi><b>{len(parts)}</b><span>parts seen</span></div>
  <div class=kpi><b>{len(CLOUD)//1000}k</b><span>scan points</span></div>
 </div>
 <p class=sub>Note: in this local MuJoCo phase "defects" are the known rust-prone
 spots (ground truth); learned visual defect detection (YOLO + PatchCore) is the
 Isaac phase &mdash; see ISAAC_PLAN.md.</p>

 <h2>Findings</h2>
 <table><tr><th>spot</th><th>laser</th><th>ultrasonic</th><th>probe</th>
 <th>severity</th><th>location (mm)</th></tr>{rows}</table>

 <h2>Defect detail</h2>{cards or '<p class=sub>No defects flagged.</p>'}

 <h2>Part inventory (camera-detected)</h2><ul>{inv}</ul>

 <h2>Artifacts</h2>
 <p><a href="underbody_scan.ply">underbody_scan.ply</a> (3D scan) &middot;
 <a href="{dash_name}">{dash_name}</a> (live inspection) &middot;
 <a href="{movie_name}">{movie_name}</a></p>
</div>"""
    path.write_text(html)

# ======================= RUN =======================
print("Phase 0: joint self-test in open space (health check of every DOF)")
# Run the self-test on the car-free model so the boom can exercise its full
# range without hitting the underbody. Each joint is swept from the folded
# pose (all others at 0) so the moves stay clean.
build_mjcf.build(inspect=False)
M0 = mujoco.MjModel.from_xml_path(str(build_mjcf.SCENE))
D0 = mujoco.MjData(M0)
def a0(n):  return mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
def q0(n):  return M0.jnt_qposadr[mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_JOINT, n)]
b0 = M0.jnt_qposadr[M0.body_jntadr[mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_BODY, "base_link")]]
with open(OUT / "selftest_log.csv", "w", newline="") as f:
    wri = csv.writer(f); wri.writerow(["joint", "commanded", "reached", "ok"])
    for j in ARM:
        lo, hi = M0.jnt_range[mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_JOINT, j)]
        for tgt in (lo + (hi - lo) * 0.85, lo + (hi - lo) * 0.15):
            mujoco.mj_resetData(M0, D0)
            D0.qpos[b0:b0 + 3] = [0, 0, 0.06]; D0.qpos[b0 + 3] = 1
            D0.ctrl[a0("pos_" + j)] = tgt          # others stay at 0 (folded)
            for _ in range(2500):
                mujoco.mj_step(M0, D0)
            got = D0.qpos[q0(j)]
            ok = abs(got - tgt) < 0.05
            wri.writerow([j, round(tgt, 4), round(got, 4), ok])
            print(f"  {j:18} cmd {tgt:+.3f} -> {got:+.3f}  {'OK' if ok else 'CHECK'}")
    # wheels: spin and confirm they turn
    for w in WHEELS:
        D0.ctrl[a0(w)] = 8.0
    turned0 = D0.qpos[q0("wheel_front_left_joint")]
    for _ in range(600):
        mujoco.mj_step(M0, D0)
    spun = D0.qpos[q0("wheel_front_left_joint")] - turned0
    print(f"  wheels spun {np.degrees(spun):.0f} deg  {'OK' if spun > 1 else 'CHECK'}")

print("\nPhase 1-2: autonomous inspection of each rust spot")
log = open(OUT / "sensor_log.csv", "w", newline="")
wri = csv.writer(log)
wri.writerow(["spot", "base_x_mm", "base_y_mm", "laser_mm", "ultrasonic_mm",
              "probe_force_N", "shoulder_deg", "head_tilt_deg", "telescope_mm"])
all_parts = {}
for spot, (sx, sy, sz) in SPOTS.items():
    mujoco.mj_resetData(M, D)
    D.qpos[base_q:base_q + 3] = [0, 0, 0.06]; D.qpos[base_q + 3] = 1
    hold(pos_telescope_1_joint=0.0); settle(1200); align_under(sx, sy); settle(800)
    dash_grab(spot, "driving to station", len(REPORT))
    # approach: raise until just below the spot, grabbing a flythrough frame
    tel = 0.0
    while tel <= 0.125:
        hold(pos_telescope_1_joint=tel); settle(700, grab_every=120)
        align_under(sx, sy); settle(300)
        dash_grab(spot, "approaching / sensing", len(REPORT))
        if tip_xyz()[2] > sz - 0.006:
            break
        tel += 0.01
    # reachable in this low-boom/head-tilt posture only within the tip band;
    # a spot far below the minimum reach would jam the arm, so skip the press.
    reachable = tip_xyz()[2] <= sz + 0.004
    laser = sread("laser_range") * 1000
    ultra = sread("ultrasonic_range") * 1000
    laser = None if laser < 0 else round(laser, 1)      # <0 = no echo
    ultra = None if ultra < 0 else round(ultra, 1)
    seen, depth, rgb = capture(spot)
    add_cloud(depth)
    for k, v in seen.items():
        all_parts[k] = all_parts.get(k, 0) + v
    if reachable:                                       # press the spring probe
        hold(pos_telescope_1_joint=tel + 0.006); settle(1200, grab_every=120)
        align_under(sx, sy); settle(400)
        f_probe = round(probe_force(), 1)
    else:
        f_probe = "unreachable"
    dash_grab(spot, "probing" if reachable else "unreachable", len(REPORT) + 1)
    # record a finding (rust spot = a defect in this local ground-truth phase)
    sev = "unreachable" if not reachable else ("inspect" if isinstance(f_probe, float) and f_probe > 1 else "monitor")
    REPORT.append({"spot": spot, "defect": True, "laser": laser, "ultra": ultra,
                   "probe": f"{f_probe} N" if reachable else "unreachable",
                   "severity": sev, "x": sx * 1000, "y": sy * 1000, "z": sz * 1000})
    wri.writerow([spot, round(D.qpos[base_q] * 1000), round(D.qpos[base_q + 1] * 1000),
                  laser, ultra, f_probe,
                  round(np.degrees(D.qpos[qadr("shoulder_joint")]), 1),
                  round(np.degrees(D.qpos[qadr("head_tilt_joint")]), 1),
                  round(D.qpos[qadr("telescope_1_joint")] * 1000, 1)])
    ls = f"{laser}mm" if laser is not None else "no-echo"
    us = f"{ultra}mm" if ultra is not None else "no-echo"
    fp = f"{f_probe}N" if reachable else "unreachable"
    print(f"  {spot:16}: laser {ls:>8}  ultrasonic {us:>8}  "
          f"probe {fp:>11}  parts: {', '.join(seen) or '(close-up)'}")
log.close()

save_ply(OUT / "underbody_scan.ply")
with open(OUT / "parts_seen.txt", "w") as f:
    f.write("Parts the camera detected across the inspection (pixels):\n")
    for k, v in sorted(all_parts.items(), key=lambda kv: -kv[1]):
        f.write(f"  {k:20} {v}\n")

import imageio.v2 as imageio
def _write_video(name, seq, fps):
    try:
        imageio.mimwrite(OUT / f"{name}.mp4", seq, fps=fps, macro_block_size=None)
        return f"{name}.mp4"
    except Exception:
        imageio.mimwrite(OUT / f"{name}.gif", seq, fps=max(2, fps // 2))
        return f"{name}.gif"

movie = _write_video("flythrough", frames, 30)
dash = _write_video("dashboard", DASH, 3)          # live camera + sensor panel
write_report(OUT / "inspection_report.html", all_parts, len(SPOTS), dash, movie)

print(f"\nDone. Outputs in {OUT}:")
print(f"  inspection_report.html  <- open this (summary + findings + thumbnails)")
print(f"  {dash}  <- live camera + sensor dashboard")
print(f"  sensor_log.csv, selftest_log.csv, parts_seen.txt")
print(f"  rgb_*/depth_*/seg_* PNGs, underbody_scan.ply ({len(CLOUD)} points), {movie}")

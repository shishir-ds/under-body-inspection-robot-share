"""Top-down live panel for the inspection video: car outline, true path (red) and estimated path (EKF + visual odometry, green), the map filling in (colour = height), and a strip with the 6 proximity ranges.
Inputs (from the localisation / map run): loc_traj.csv, map_est_pose.ply (with first-seen time), prox.csv. Output: panel frames panel_%04d.png (640x360, 15 fps) in the output folder.
Usage: python topdown_panel.py DATA_DIR OUT_DIR [SECONDS]   (needs numpy, matplotlib)"""
import sys, os, json, csv, math, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
D, O = sys.argv[1], sys.argv[2]; SECS = float(sys.argv[3]) if len(sys.argv) > 3 else 34.0; FPS = 15; os.makedirs(O, exist_ok=True); START = (-2.8, 0.0)
rows = list(csv.DictReader(open(f"{D}/loc_traj.csv"))); t = np.array([float(r["t"]) for r in rows])
gt = np.array([[float(r["gt_x"]), float(r["gt_y"]), float(r["gt_yaw"])] for r in rows]); ev = np.array([[float(r["ekfvo_x"]), float(r["ekfvo_y"]), float(r["ekfvo_yaw"])] for r in rows])
est = ev.copy(); est[:, 0] += START[0]; est[:, 1] += START[1]       # the EKF odometry frame starts at the robot's start pose
P = np.loadtxt(f"{D}/map_est_pose.ply", skiprows=8)
X0, X1, Y0, Y1, R = -3.2, 2.4, -1.0, 1.0, 0.02      # raster: 2 cm cells
nx, ny = int((X1 - X0) / R), int((Y1 - Y0) / R); first = np.full((ny, nx), np.inf); hz = np.zeros((ny, nx))
ix = ((P[:, 0] - X0) / R).astype(int); iy = ((P[:, 1] - Y0) / R).astype(int); ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
for a, b, z, tt in zip(ix[ok], iy[ok], P[ok, 2], P[ok, 3]):
    if tt < first[b, a]: first[b, a] = tt
    hz[b, a] = max(hz[b, a], z)
geoms = json.load(open("../../scene/underbody_geoms.json"))["geoms"] if os.path.exists("../../scene/underbody_geoms.json") else json.load(open("../scene/underbody_geoms.json"))["geoms"]
prox = {}
for r in csv.DictReader(open(f"{D}/prox.csv")): prox.setdefault(r["sensor"], []).append((float(r["t"]), float(r["range"])))
def box_xy(g):
    w, x, y, z = g["quat"]; yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)); sx, sy = g["size"][0], g["size"][1]; c, s = math.cos(yaw), math.sin(yaw)
    return [(g["pos"][0] + c * a - s * b, g["pos"][1] + s * a + c * b) for a, b in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy))]
fig = plt.figure(figsize=(6.4, 3.6), dpi=100); fig.patch.set_facecolor("#111")
a = fig.add_axes([0.01, 0.30, 0.98, 0.68]); b = fig.add_axes([0.075, 0.07, 0.9, 0.17]); a.set_facecolor("#1b1b1b"); b.set_facecolor("#1b1b1b")
for g in geoms:
    if g["type"] == "box" and g["size"][0] * g["size"][1] > 0.01: a.add_patch(Polygon(box_xy(g), fill=False, ec="#666", lw=0.6))
img = a.imshow(np.zeros((ny, nx, 4)), extent=(X0, X1, Y0, Y1), origin="lower", zorder=2, interpolation="nearest")
lt, = a.plot([], [], "-", c="#ff4d4d", lw=1.6, zorder=3); le, = a.plot([], [], "-", c="#4dff88", lw=1.6, zorder=3); body = Polygon([[0, 0]] * 4, closed=True, fill=False, ec="#ffd24d", lw=1.4, zorder=4); a.add_patch(body)
a.set_xlim(X0, X1); a.set_ylim(Y0, Y1); a.set_aspect("equal"); a.axis("off")
title = a.text(X0 + 0.05, Y1 - 0.12, "", color="w", fontsize=8, va="top", zorder=5); a.text(X1 - 0.05, Y1 - 0.12, "red: true path   green: estimated (EKF + visual odometry)\ncolour: map height (dark = low, light = high)", color="w", fontsize=6, ha="right", va="top", zorder=5)
names = ["boom_a_top", "boom_a_left", "boom_a_right", "elbow_top", "elbow_left", "elbow_right"]; cols = plt.cm.tab10(np.arange(6)); lines = {}
for n_, c_ in zip(names, cols): lines[n_], = b.plot([], [], c=c_, lw=1.0, label=n_.replace("_", " "))
b.set_xlim(0, SECS); b.set_ylim(0, 2.0); b.tick_params(colors="w", labelsize=6); b.set_ylabel("range (m)", color="w", fontsize=6); [s.set_color("#888") for s in b.spines.values()]
b.legend(loc="upper right", ncol=3, fontsize=5, facecolor="#222", labelcolor="w", framealpha=0.8); vline = b.axvline(0, c="w", lw=0.8)
cmap = plt.cm.viridis
for f in range(int(SECS * FPS)):
    tf = f / FPS; m = first <= tf; rgba = np.zeros((ny, nx, 4)); rgba[m] = cmap(np.clip((hz[m] - 0.1) / 0.35, 0, 1)); rgba[m, 3] = 0.95; img.set_data(rgba)
    k = np.searchsorted(t, tf); k = min(max(k, 0), len(t) - 1); ke = k
    lt.set_data(gt[:k + 1, 0], gt[:k + 1, 1]); le.set_data(est[:ke + 1, 0], est[:ke + 1, 1])
    c, s = math.cos(gt[k, 2]), math.sin(gt[k, 2]); body.set_xy([(gt[k, 0] + c * u - s * v, gt[k, 1] + s * u + c * v) for u, v in ((-.3, -.19), (.3, -.19), (.3, .19), (-.3, .19))])
    err = math.hypot(gt[k, 0] - est[k, 0] - (gt[0, 0] - est[0, 0]), gt[k, 1] - est[k, 1] - (gt[0, 1] - est[0, 1])) if tf <= t[-1] else float("nan")
    title.set_text(f"Top view   t = {tf:4.1f} s   position error {err * 100:4.1f} cm   mapped {int(m.sum() * R * R * 1e4):d} cm2" if not math.isnan(err) else f"Top view   t = {tf:4.1f} s   robot stopped")
    for n_ in names:
        pts = [(tt, rr) for tt, rr in prox.get(n_, []) if tt <= tf]
        if pts: lines[n_].set_data([p[0] for p in pts], [p[1] for p in pts])
    vline.set_xdata([tf, tf]); fig.savefig(f"{O}/panel_{f:04d}.png", facecolor=fig.get_facecolor())
print("frames", int(SECS * FPS))

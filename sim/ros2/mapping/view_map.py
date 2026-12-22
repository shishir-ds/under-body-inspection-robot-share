"""Pictures of the map: python view_map.py  (needs numpy + matplotlib). Writes results/map_views.png"""
import json, csv, math, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
def ply(p): return np.loadtxt(p, skiprows=9)
T, E = ply("results/map_true_pose.ply"), ply("results/map_est_pose.ply")
geoms = json.load(open("../../scene/underbody_geoms.json"))["geoms"]
rows = list(csv.DictReader(open("../localisation/results/vo_perfeature_depth_led_traj.csv"))); gx = np.array([float(r["gt_x"]) for r in rows]); gy = np.array([float(r["gt_y"]) for r in rows]); gp = np.array([float(r["gt_yaw"]) for r in rows])
def box_xy(g):
    w, x, y, z = g["quat"]; yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)); sx, sy = g["size"][0], g["size"][1]; c, s = math.cos(yaw), math.sin(yaw)
    return [(g["pos"][0] + c * a - s * b, g["pos"][1] + s * a + c * b) for a, b in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy))]
fig, ax = plt.subplots(3, 1, figsize=(13, 15), gridspec_kw={"height_ratios": [1.1, 0.7, 1.1]})
a = ax[0]; a.set_title("Top view: car underbody (grey outlines), 3-D map from the upward camera (colour = height), robot path and footprints")
for g in geoms:
    if g["type"] == "box" and g["size"][0] * g["size"][1] > 0.01: a.add_patch(Polygon(box_xy(g), fill=False, ec="#999", lw=0.6))
sc = a.scatter(T[:, 0], T[:, 1], c=T[:, 2], s=1.2, cmap="viridis", vmin=0.1, vmax=0.45); plt.colorbar(sc, ax=a, label="height of mapped surface (m)", shrink=0.7)
a.plot(gx, gy, "r-", lw=1.5, label="robot path (ground truth)")
for i in range(0, len(gx), 220):
    c, s = math.cos(gp[i]), math.sin(gp[i]); a.add_patch(Polygon([(gx[i] + c * u - s * v, gy[i] + s * u + c * v) for u, v in ((-.3, -.19), (.3, -.19), (.3, .19), (-.3, .19))], fill=False, ec="red", lw=1.2))
a.set_aspect("equal"); a.set_xlim(-3.2, 2.4); a.set_ylim(-1.5, 1.5); a.legend(loc="upper left"); a.set_xlabel("x (m)"); a.set_ylabel("y (m)")
b = ax[1]; b.set_title("Side view (x-z): map points (blue) over the path, robot at start and end, car floor above")
for g in geoms:
    if g["type"] == "box" and abs(g["pos"][1]) < 0.9: b.add_patch(Rectangle((g["pos"][0] - g["size"][0], g["pos"][2] - g["size"][2]), 2 * g["size"][0], 2 * g["size"][2], fill=False, ec="#bbb", lw=0.5))
b.scatter(T[:, 0], T[:, 2], s=0.8, c="tab:blue"); b.add_patch(Rectangle((gx[0] - .3, 0.012), .6, .063, fc="red", alpha=.6)); b.add_patch(Rectangle((gx[-1] - .3, 0.012), .6, .063, fc="red", alpha=.6)); b.axhline(0, c="k", lw=0.8)
b.set_xlim(-3.2, 2.4); b.set_ylim(-0.02, 0.6); b.set_aspect("equal"); b.set_xlabel("x (m)"); b.set_ylabel("z (m)")
c_ = ax[2]; c_.set_title("Zoom: map built with the TRUE pose (blue) and with the ESTIMATED pose (orange)")
m = (T[:, 0] > -1.8) & (T[:, 0] < -0.4); m2 = (E[:, 0] > -1.8) & (E[:, 0] < -0.4)
c_.scatter(T[m, 0], T[m, 1], s=3, c="tab:blue", label="true pose"); c_.scatter(E[m2, 0], E[m2, 1], s=1.2, c="tab:orange", label="estimated pose"); c_.set_aspect("equal"); c_.legend(); c_.set_xlabel("x (m)"); c_.set_ylabel("y (m)")
plt.tight_layout(); plt.savefig("results/map_views.png", dpi=90); print("ok")

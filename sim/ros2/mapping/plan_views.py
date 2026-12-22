"""Pictures of the planning grid and the arm clearance: python plan_views.py DATA_DIR  (needs numpy + matplotlib). Writes DATA_DIR/plan_views.png"""
import sys, csv, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
D = sys.argv[1]; g = np.load(f"{D}/plan_grid.npz"); occ, free, esdf, o, r = g["occ"], g["free"], g["esdf"].astype(np.float32), g["origin"], float(g["res"])
ext_xy = (o[0], o[0] + occ.shape[0] * r, o[1], o[1] + occ.shape[1] * r); ext_xz = (o[0], o[0] + occ.shape[0] * r, o[2], o[2] + occ.shape[2] * r)
def layer(state_o, state_f, d):
    rgb = np.zeros(state_o.shape + (3,)) + 0.25; v = np.clip(d / 0.2, 0, 1); rgb[state_f] = plt.cm.viridis(v[state_f])[:, :3]; rgb[state_o] = (0.9, 0.2, 0.2); return rgb
rows = list(csv.DictReader(open(f"{D}/clearance.csv"), delimiter="|")); t = np.array([float(a["t"]) for a in rows]); cg = np.array([float(a["min_clear_grid_m"]) for a in rows]); ct = np.array([float(a["min_clear_true_m"]) for a in rows]); cp = np.array([float(a["min_clear_planner_m"]) for a in rows]); ks = np.array([float(a["share_links_in_known_free"]) for a in rows])
traj = list(csv.DictReader(open(f"{D}/loc_traj.csv"))); gx = np.array([float(a["gt_x"]) for a in traj]); gy = np.array([float(a["gt_y"]) for a in traj])
fig, ax = plt.subplots(3, 1, figsize=(13, 13), gridspec_kw={"height_ratios": [1.0, 0.45, 0.8]})
k = int((0.15 - o[2]) / r); ax[0].imshow(layer(occ[:, :, k].T, free[:, :, k].T, esdf[:, :, k].T), origin="lower", extent=ext_xy); ax[0].plot(gx, gy, "w-", lw=1); ax[0].set_title("Top slice at z = 15 cm: known free (colour = distance to nearest obstacle, yellow = 20 cm or more), occupied (red), unknown (grey); white = robot path"); ax[0].set_xlabel("x (m)"); ax[0].set_ylabel("y (m)")
j = int((0.0 - o[1]) / r); ax[1].imshow(layer(occ[:, j, :].T, free[:, j, :].T, esdf[:, j, :].T), origin="lower", extent=ext_xz, aspect="equal"); ax[1].set_title("Side slice at y = 0"); ax[1].set_xlabel("x (m)"); ax[1].set_ylabel("z (m)")
ax[2].plot(t, ct * 100, "k-", label="true (distance to the car underbody or floor)"); ax[2].plot(t, cg * 100, "r--", label="grid distance, unknown cells counted as free (misleading)"); ax[2].plot(t, cp * 100, "b-", label="what a planner uses: unknown = blocked"); ax2 = ax[2].twinx(); ax2.plot(t, ks * 100, "g:", label="share of arm links inside known-free cells (%)"); ax2.set_ylim(0, 100); ax2.set_ylabel("% of arm links in known-free cells", color="g"); ax[2].axvspan(17, 27, color="#ddd", alpha=0.5, label="arm moving"); ax[2].set_ylim(0, 25)
ax[2].set_title("Smallest clearance of any arm link origin to an obstacle, during the arm raise"); ax[2].set_xlabel("time (s)"); ax[2].set_ylabel("clearance (cm)"); ax[2].legend(); ax[2].grid(alpha=0.3)
plt.tight_layout(); plt.savefig(f"{D}/plan_views.png", dpi=85); print("ok")

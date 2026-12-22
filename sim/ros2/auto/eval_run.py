"""Scores a mission against the truth (never visible to the robot):  python3 eval_run.py RUN_DIR
RUN_DIR holds mission_path.csv (true + estimated pose over time), mission_result.json, map_layers.npz.
  collisions: footprint points (0.6 x 0.38 m, heights 2-15 cm above the floor = the robot's body) inside any underbody shape or the tyre / wheels = the sim has no collision, this is the missing check
  coverage:   share of the car's floor-pan footprint (x -2.0..2.0, |y| < 0.85) that the robot's own traversable cells (not blocked in truth) were swept by the body, and seen by an upward ToF (+-6 cm strip)
  map:        eval_map.py against the truth"""
import os, sys, json, csv, math, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../arm")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_world as W, sensors as S, eval_map as EM
D = sys.argv[1]; rows = list(csv.reader(open(f"{D}/mission_path.csv")))[1:]; ph = [r[7] for r in rows]; R = np.array([[float(v) for v in r[:7]] for r in rows])
t, gx, gy, gth, ex, ey, eth = R.T; keep = np.r_[True, np.hypot(np.diff(gx), np.diff(gy)) + np.abs(np.diff(gth)) > 0.004]; R = R[keep]; ph = [p for p, k in zip(ph, keep) if k]; t, gx, gy, gth, ex, ey, eth = R.T
out = {"samples": int(len(R)), "path_length_m": float(np.hypot(np.diff(gx), np.diff(gy)).sum()), "sim_s": float(t[-1] - t[0]), "phases_s": {p: float(sum(t[i + 1] - t[i] for i in range(len(t) - 1) if ph[i] == p)) for p in sorted(set(ph))}}
out["est_vs_true_rms_m"] = float(np.sqrt(((gx - (ex - 2.8)) ** 2 + (gy - ey) ** 2).mean())); out["est_vs_true_final_m"] = float(math.hypot(gx[-1] - (ex[-1] - 2.8), gy[-1] - ey[-1]))
# ---- collisions
fu, fv = np.meshgrid(np.linspace(-S.ROBOT_HALF[0], S.ROBOT_HALF[0], 7), np.linspace(-S.ROBOT_HALF[1], S.ROBOT_HALF[1], 5)); fu, fv = fu.ravel(), fv.ravel(); zs = np.array([0.02, 0.05, 0.08, 0.11, 0.13]); hit = np.zeros(len(R), bool); name = {}
cx = gx[:, None] + np.cos(gth)[:, None] * fu[None] - np.sin(gth)[:, None] * fv[None]; cy = gy[:, None] + np.sin(gth)[:, None] * fu[None] + np.cos(gth)[:, None] * fv[None]
for kind, c, Rm, h, nm in W.world_shapes():
    if nm == "floor": continue
    if c[2] - np.linalg.norm(h) > 0.15: continue
    for z in zs:
        P = np.stack([cx.ravel(), cy.ravel(), np.full(cx.size, z)], 1) - c; q = P @ Rm
        inside = ((np.abs(q) <= h).all(1) if kind == "box" else ((np.hypot(q[:, 0], q[:, 1]) <= h[0]) & (np.abs(q[:, 2]) <= h[1]))).reshape(cx.shape).any(1)
        hit |= inside
        for i in np.nonzero(inside)[0]: name[nm] = name.get(nm, 0) + 1
out["collision_by_phase"] = {p_: int(sum(1 for h_, q_ in zip(hit, ph) if h_ and q_ == p_)) for p_ in sorted(set(ph))}; out["first_collision_sim_s"] = float(t[np.argmax(hit)] - t[0]) if hit.any() else None; out["first_collision_pose_world"] = [float(gx[np.argmax(hit)]), float(gy[np.argmax(hit)])] if hit.any() else None
out["samples_in_collision"] = int(hit.sum()); out["collision_share"] = float(hit.mean()); out["collided_with"] = dict(sorted(name.items(), key=lambda kv: -kv[1])[:6])
# ---- coverage on a 5 cm world grid
res = 0.05; xs = np.arange(-2.0, 2.0, res) + res / 2; ys = np.arange(-0.85, 0.85, res) + res / 2; XX, YY = np.meshgrid(xs, ys, indexing="ij")
tb = np.zeros(XX.shape, bool); zmax = S.BASE_Z + S.ROBOT_TOP + S.CLEAR_MARGIN
for kind, c, Rm, h, nm in W.world_shapes():
    if nm == "floor" or c[2] - np.linalg.norm(h) > zmax: continue
    for z in np.arange(0.01, zmax, 0.02):
        P = np.stack([XX.ravel(), YY.ravel(), np.full(XX.size, z)], 1) - c; q = P @ Rm; tb |= ((np.abs(q) <= h).all(1) if kind == "box" else ((np.hypot(q[:, 0], q[:, 1]) <= h[0]) & (np.abs(q[:, 2]) <= h[1]))).reshape(XX.shape)
ok = ~tb; swept = np.zeros(XX.shape, bool); seen = np.zeros(XX.shape, bool)
for x, y, th in zip(gx, gy, gth):
    c, s_ = math.cos(th), math.sin(th); dx, dy = XX - x, YY - y; u = c * dx + s_ * dy; v = -s_ * dx + c * dy; swept |= (np.abs(u) <= S.ROBOT_HALF[0]) & (np.abs(v) <= S.ROBOT_HALF[1])
    for (px, py) in ((0.25, 0.13), (-0.25, -0.13)): seen |= (np.abs(u - px) <= 0.06) & (np.abs(v - py) <= 0.06)
out["underbody_cells_traversable"] = int(ok.sum()); out["underbody_traversable_share"] = float(ok.mean()); out["body_swept_share_of_traversable"] = float((swept & ok).sum() / ok.sum()); out["upward_tof_seen_share_of_traversable"] = float((seen & ok).sum() / ok.sum())
out["swept_cells_blocked_in_truth"] = int((swept & tb).sum())
res_m = json.load(open(f"{D}/mission_result.json")); out["mission"] = {k: v for k, v in res_m.items() if k != "lanes"}
json.dump(out, open(f"{D}/run_eval.json", "w"), indent=1); print(json.dumps(out, indent=1))

"""3-D underbody map from the upward camera depth, built twice from one drive: with the TRUE camera pose (/gt_tf) and with the ESTIMATED pose (/odometry/filtered_vo).
Voxel occupancy (1 cm) from back-projected depth (1 % range noise added, a stand-in for stereo / up-pointing ToF noise). At the end of the drive it scores both maps against the true geometry
(/out/scene_shapes.json written by the scene): accuracy = distance of mapped voxels to the nearest true surface; coverage = share of true downward faces under the camera's path that have a mapped voxel nearby.
Usage: python3 map_node.py END_SIM_SECONDS. Output: /out/map_result.json, /out/map_true_pose.ply, /out/map_est_pose.ply"""
import sys, json, math, collections, numpy as np, rclpy
from scipy.ndimage import distance_transform_edt
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from tf2_msgs.msg import TFMessage
END = float(sys.argv[1]) if len(sys.argv) > 1 else 28.0
VOX, STEP, ZMAX, NOISE = 0.01, 4, 1.0, 0.01
GRID_O = np.array([-3.2, -1.2, 0.0]); GRES = 0.02; GN = (280, 120, 30); PLAN_T = 16.5      # planning grid: 2 cm cells over the garage strip under the car; built once at PLAN_T from the drive
ARM_KEYS = ('boom', 'stage', 'head', 'probe', 'rgb_link', 'tof_link', 'shoulder', 'turntable', 'yaw', 'gimbal', 'bracket', 'telescope')
START = (-2.8, 0.0, 0.0); SCORE_T = 16.0     # score the map of the drive only (the arm moves after 22 s)
CAM = "up_camera_front_link"; BASE = "base_link"
def quat_R(x, y, z, w): return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
def T_of(tr): t = tr.transform; M = np.eye(4); M[:3, :3] = quat_R(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w); M[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]; return M
R_OPT = np.stack([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], 1).astype(float)      # columns: image right = +y, image down = -x, forward = +z (link frame)
def pack(ix): return (ix[:, 0] + 20000) * 40000 * 40000 + (ix[:, 1] + 20000) * 40000 + (ix[:, 2] + 20000)
def unpack(k): z = k % 40000; y = (k // 40000) % 40000; x = k // (40000 * 40000); return np.stack([x - 20000, y - 20000, z - 20000], 1)
class M(Node):
    def __init__(s):
        super().__init__("map_node"); s.f = None; s.t = 0.0; s.tf = {CAM: collections.deque(maxlen=40), BASE: collections.deque(maxlen=40)}; s.od = collections.deque(maxlen=40)
        s.off = None; s.base0 = None; s.maps = {"true": {}, "est": {}}; s.prox = []; NG = GN[0] * GN[1] * GN[2]; s.occ_c = np.zeros(NG, np.int32); s.free_c = np.zeros(NG, np.int32); s.esdf = None; s.links = {}; s.clear = []; s.last_clear = -1.0; s.sc = None; s.plan_stats = None; s.logged = False; s.cam_xy = []; s.frames = 0; s.rng = np.random.default_rng(1); s.done = False
        s.create_subscription(Clock, "/clock", lambda m: setattr(s, "t", m.clock.sec + m.clock.nanosec * 1e-9), 10)
        s.create_subscription(TFMessage, "/gt_tf", s.on_tf, 10); s.create_subscription(Odometry, "/odometry/filtered_vo", lambda m: s.od.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose)), 10)
        s.create_subscription(CameraInfo, "/up_camera_front/camera_info", lambda m: setattr(s, "f", (m.k[0], m.k[2], m.k[5])), 5)
        s.create_subscription(Image, "/up_camera_front/depth", s.on_depth, 5)
        for nm in ("boom_a_top", "boom_a_left", "boom_a_right", "elbow_top", "elbow_left", "elbow_right"): s.create_subscription(Range, f"/prox_{nm}/range", lambda r, nm=nm: s.prox.append((r.header.stamp.sec + r.header.stamp.nanosec * 1e-9, nm, r.range)), 20)
    def on_tf(s, m):
        for tr in m.transforms:
            s.links[tr.child_frame_id] = np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z])
            if tr.child_frame_id in s.tf: s.tf[tr.child_frame_id].append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, T_of(tr)))
        if s.esdf is not None and s.t >= PLAN_T and s.t - s.last_clear >= 0.2 and s.links: s.last_clear = s.t; s.log_clearance()
    def grid_idx(s, P):
        ix = np.floor((P - GRID_O) / GRES).astype(np.int64); ok = (ix >= 0).all(1) & (ix < np.array(GN)).all(1); return ix, ok
    def grid_update(s, c, ph):
        ix, ok = s.grid_idx(ph); s.occ_c += np.bincount(np.ravel_multi_index(ix[ok].T, GN), minlength=s.occ_c.size).astype(np.int32)
        d = ph[::3] - c; pts = (c + d[:, None, :] * np.linspace(0.03, 0.9, 40)[None, :, None]).reshape(-1, 3); ix, ok = s.grid_idx(pts)
        s.free_c += np.bincount(np.ravel_multi_index(ix[ok].T, GN), minlength=s.free_c.size).astype(np.int32)
    def build_plan(s):
        occ = (s.occ_c >= 2).reshape(GN); free = ((s.free_c >= 1).reshape(GN)) & ~occ
        s.occ, s.free = occ, free; s.esdf = (distance_transform_edt(~occ) * GRES).astype(np.float32)        # distance to the nearest known occupied cell (m)
        zc = (np.arange(GN[2]) + 0.5) * GRES; s.esdf_floor = np.minimum(s.esdf, zc[None, None, :])           # with the floor plane (z = 0) added
        s.sc = json.load(open("/out/scene_shapes.json"))
        # accuracy: at known-free cells, the grid distance against the true distance to the car (garage excluded)
        rng = np.random.default_rng(5); fi = np.argwhere(free & (s.esdf < 0.3)); pick = fi[rng.choice(len(fi), min(3000, len(fi)), replace=False)]
        P = GRID_O + (pick + 0.5) * GRES; tr = nearest_surface(P, s.sc, garage=False); gd = s.esdf[tuple(pick.T)]
        err = gd - tr
        s.plan_stats = {"cells": int(np.prod(GN)), "occupied_cells": int(occ.sum()), "known_free_cells": int(free.sum()), "unknown_share_of_strip": float(1 - (occ.sum() + free.sum()) / np.prod(GN)),
                        "samples": int(len(pick)), "dist_abs_err_median_m": float(np.median(np.abs(err))), "dist_abs_err_p90_m": float(np.percentile(np.abs(err), 90)),
                        "grid_overestimates_by_over_2cm": float((err > 0.02).mean()), "grid_underestimates_by_over_2cm": float((err < -0.02).mean())}
        np.savez_compressed("/out/plan_grid.npz", occ=occ, free=free, esdf=s.esdf.astype(np.float16), origin=GRID_O, res=GRES)
    def log_clearance(s):
        names = [k for k in s.links if any(w in k for w in ARM_KEYS) and 'prox' not in k]
        if not s.logged: print("[plan] arm links used for clearance:", names, flush=True); s.logged = True
        if not names: return
        P = np.stack([s.links[k] for k in names]); ix, ok = s.grid_idx(P); g = np.full(len(P), 9.0); known = np.zeros(len(P), bool)
        t_ = tuple(ix[ok].T); g[ok] = s.esdf_floor[t_]; known[ok] = s.free[t_]
        gs = np.where(known, g, 0.0)                                                    # a planner treats unknown (and occupied) cells as blocked
        tr = nearest_surface(P, s.sc, garage=False); tr = np.minimum(tr, P[:, 2])
        b = s.links.get("base_link", np.zeros(3)); i, j = int(np.argmin(g)), int(np.argmin(tr))
        s.clear.append((s.t, float(g[i]), names[i], float(gs.min()), float(known.mean()), float(tr[j]), names[j], float(b[0]), float(b[1]), json.dumps({k: [round(float(v), 3) for v in s.links[k]] for k in names})))
    @staticmethod
    def near(dq, t): return min(dq, key=lambda p: abs(p[0] - t))[1] if dq else None
    def on_depth(s, m):
        if s.f is None or not s.tf[CAM] or not s.tf[BASE] or not s.od: return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        Tc, Tb = s.near(s.tf[CAM], t), s.near(s.tf[BASE], t)
        if s.off is None: s.off = np.linalg.inv(Tb) @ Tc; s.base0 = Tb.copy()             # fixed base -> camera mounting (known from the URDF)
        po = min(s.od, key=lambda p: abs(p[0] - t))[1]; q = po.orientation; yaw = 2 * math.atan2(q.z, q.w)
        Te = np.eye(4); c, sn = math.cos(START[2] + yaw), math.sin(START[2] + yaw); Te[:2, :2] = [[c, -sn], [sn, c]]; Te[2, 2] = 1.0
        Te[0, 3] = START[0] + math.cos(START[2]) * po.position.x - math.sin(START[2]) * po.position.y; Te[1, 3] = START[1] + math.sin(START[2]) * po.position.x + math.cos(START[2]) * po.position.y; Te[2, 3] = s.base0[2, 3]
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)[::STEP, ::STEP]; v, u = np.mgrid[0:m.height:STEP, 0:m.width:STEP]
        ok = (d > 0.03) & (d < ZMAX); Z = d[ok] * (1 + s.rng.normal(0, NOISE, int(ok.sum())))
        fx, cx, cy = s.f; pts_opt = np.stack([(u[ok] - cx) * Z / fx, (v[ok] - cy) * Z / fx, Z], 1)
        p_link = pts_opt @ R_OPT.T
        for name, T in (("true", Tc), ("est", Te @ s.off)):
            pw = p_link @ T[:3, :3].T + T[:3, 3]; dd = s.maps[name]; [dd.setdefault(k_, t) for k_ in np.unique(pack(np.floor(pw / VOX).astype(np.int64))).tolist()]
        if s.esdf is None: T_e = Te @ s.off; s.grid_update(T_e[:3, 3], p_link @ T_e[:3, :3].T + T_e[:3, 3])
        s.cam_xy.append(Tc[:2, 3].copy()); s.frames += 1
# ---------------- scoring against the true scene
def sdf_box(P, c, R, h): q = np.abs((P - c) @ R) - h; return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0)
def sdf_cyl(P, c, R, h):
    q = (P - c) @ R; dr = np.hypot(q[:, 0], q[:, 1]) - h[0]; dz = np.abs(q[:, 2]) - h[1]
    return np.hypot(np.maximum(dr, 0), np.maximum(dz, 0)) + np.minimum(np.maximum(dr, dz), 0)
_SH = {}
def nearest_surface(P, sc, garage=True):
    if garage not in _SH: _SH[garage] = [(k, np.array(c), np.array(R).reshape(3, 3), np.array(h)) for k, c, R, h in (sc["garage"] if garage else []) + sc["car"]] + [("box", np.array(p), np.eye(3), np.array(h)) for p, h in sc["clutter"]]
    shapes = _SH[garage]; best = np.full(len(P), np.inf)
    for i in range(0, len(P), 4000):
        blk = P[i:i + 4000]; b = np.full(len(blk), np.inf)
        for k, c, R, h in shapes:
            near = np.linalg.norm(blk - c, axis=1) < (np.linalg.norm(h) + 0.4)
            if near.any(): b[near] = np.minimum(b[near], np.abs((sdf_box if k == "box" else sdf_cyl)(blk[near], c, R, h)))
        best[i:i + 4000] = b
    return best
def score(keys, sc, cam_xy):
    P = (unpack(np.array(sorted(keys), np.int64)) + 0.5) * VOX; err = nearest_surface(P, sc)
    # coverage: sample the downward faces of car + clutter boxes that lie within 0.08 m of the camera path
    cp = np.array(cam_xy); rng = np.random.default_rng(3); S = []
    for k, c, R, h in [(a, np.array(b), np.array(r).reshape(3, 3), np.array(hh)) for a, b, r, hh in sc["car"] if a == "box"] + [("box", np.array(p), np.eye(3), np.array(h)) for p, h in sc["clutter"]]:
        if R[2, 2] < 0.99 or c[2] - h[2] > 0.45 or c[2] - h[2] < 0.05: continue
        n = max(1, int(4 * h[0] * h[1] / 0.0009)); n = min(n, 400)
        S.append(np.stack([c[0] + rng.uniform(-h[0], h[0], n), c[1] + rng.uniform(-h[1], h[1], n), np.full(n, c[2] - h[2])], 1))
    S = np.concatenate(S); dmin = np.min(np.linalg.norm(S[:, None, :2] - cp[None, ::3, :], axis=2), axis=1) if len(S) * len(cp[::3]) < 4e7 else None
    if dmin is None: sel = S[rng.choice(len(S), 20000, replace=False)]; dmin = np.min(np.linalg.norm(sel[:, None, :2] - cp[None, ::3, :], axis=2), axis=1); S = sel
    S = S[dmin < 0.08]; keyset = keys; hit = 0
    for p in S:
        ix = np.floor(p / VOX).astype(np.int64); found = False
        for dx in (-2, -1, 0, 1, 2):
            for dy in (-2, -1, 0, 1, 2):
                for dz in (-2, -1, 0, 1, 2):
                    if pack(np.array([[ix[0] + dx, ix[1] + dy, ix[2] + dz]]))[0] in keyset: found = True; break
                if found: break
            if found: break
        hit += found
    return {"voxels": int(len(keys)), "accuracy_median_m": float(np.median(err)), "accuracy_p90_m": float(np.percentile(err, 90)), "share_within_2cm": float((err < 0.02).mean()), "coverage_samples": int(len(S)), "coverage_within_2cm": float(hit / max(1, len(S)))}
def ply(path, d):
    ks = np.array(sorted(d), np.int64); P = (unpack(ks) + 0.5) * VOX; T = np.array([d[k] for k in ks.tolist()])
    with open(path, "w") as f: f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\nproperty float x\nproperty float y\nproperty float z\nproperty float t\nend_header\n" + "\n".join(f"{a:.3f} {b:.3f} {c:.3f} {tt:.2f}" for (a, b, c), tt in zip(P, T)))
rclpy.init(); n = M()
while rclpy.ok() and n.t < END:
    if n.esdf is None and n.t >= PLAN_T: n.build_plan()
    rclpy.spin_once(n, timeout_sec=0.1)
sc = json.load(open("/out/scene_shapes.json")); res = {"frames": n.frames, "voxel_m": VOX, "depth_noise": NOISE}
for k in ("true", "est"): res[k + "_pose"] = score({q for q, tq in n.maps[k].items() if tq <= SCORE_T}, sc, n.cam_xy); ply(f"/out/map_{k}_pose.ply", n.maps[k])
res["planning_grid"] = n.plan_stats
open("/out/clearance.csv", "w").write("t|min_clear_grid_m|link_grid|min_clear_planner_m|share_links_in_known_free|min_clear_true_m|link_true|base_x|base_y|link_positions\n" + "\n".join(f"{a:.2f}|{b:.4f}|{c}|{d:.4f}|{e:.2f}|{f:.4f}|{g}|{h:.3f}|{i:.3f}|{j}" for a, b, c, d, e, f, g, h, i, j in n.clear))
open("/out/prox.csv", "w").write("t,sensor,range\n" + "\n".join(f"{a:.3f},{b},{c:.4f}" for a, b, c in n.prox)); json.dump(res, open("/out/map_result.json", "w"), indent=1); print(json.dumps(res, indent=1)); rclpy.shutdown()

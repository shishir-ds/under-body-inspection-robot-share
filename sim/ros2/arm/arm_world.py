"""World, maps, scan emulation and IK for the arm-planning tests (numpy / scipy only; MoveIt side is in run_arm_tests.py).
Frames: world = garage (car centred at x=0, floor z=0); base = base_link of the robot at a stop (x_s, 0, yaw 0, base_link origin 0.06 m above the floor)."""
import json, os, numpy as np
import arm_kin as K
HERE = os.path.dirname(os.path.abspath(__file__)); GEOMS = os.path.join(HERE, "../../scene/underbody_geoms.json"); BASE_Z = 0.06
def quat_R(w, x, y, z):
    n = np.sqrt(w * w + x * x + y * y + z * z); w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
def world_shapes():
    """(kind, centre, R, half, name) for the car underbody (box: half extents; cyl: (radius, half height), axis = local z) and the garage floor"""
    out = []
    for g in json.load(open(GEOMS))["geoms"]:
        w, x, y, z = g["quat"]; h = np.array(g["size"][:3], float) if g["type"] == "box" else np.array([g["size"][0], g["size"][1]], float)
        out.append(("box" if g["type"] == "box" else "cyl", np.array(g["pos"], float), quat_R(w, x, y, z), h, g["name"]))
    out.append(("box", np.array([0, 0, -0.05]), np.eye(3), np.array([7.0, 5.0, 0.05]), "floor"))
    return out
def to_base(shapes, xs):
    off = np.array([xs, 0.0, BASE_Z]); return [(k, c - off, R, h, n) for k, c, R, h, n in shapes]
def near(shapes, centre, r):
    return [s for s in shapes if np.linalg.norm(s[1] - centre) < r + np.linalg.norm(s[3])]
def clearance(rob, q5, shapes4):
    """true distance of the arm links (centre-line samples, minus the link's circumscribed radius) to the shapes; shapes4 = (kind, centre, R, half)"""
    return K.min_clearance(rob, q5, shapes4)
# ---------------------------------------------------------------- IK
def ik_candidates(rob, goal, up=np.array([0, 0, 1.0]), n_try=40, seed=0, min_up=0.85):
    """joint vectors (5) that put head_link at `goal` (base frame) with its x axis within acos(min_up) of `up`; best residual first"""
    from scipy.optimize import least_squares
    rng = np.random.default_rng(seed); sols = []
    def res(q):
        T = rob.fk(rob.qd(q)); h = T["head_link"]; return np.r_[(h[:3, 3] - goal) * 10.0, (1.0 - h[:3, 0] @ up) * 2.0]
    for _ in range(n_try):
        q0 = rng.uniform(rob.lo, rob.hi) if _ else np.array([0, 0.5, 0.3, 0.05, 0.0]); q0[0] = np.arctan2(goal[1], goal[0] + 0.08) + rng.normal(0, 0.3) if _ % 2 else q0[0]
        q0 = np.clip(q0, rob.lo, rob.hi)
        try: r = least_squares(res, q0, bounds=(rob.lo, rob.hi), max_nfev=60)
        except Exception: continue
        T = rob.fk(rob.qd(r.x)); h = T["head_link"]
        if np.linalg.norm(h[:3, 3] - goal) < 0.01 and h[:3, 0] @ up >= min_up and not any(np.allclose(r.x, s, atol=0.05) for s in sols): sols.append(r.x)
    return sols
# ---------------------------------------------------------------- maps: voxel grid -> boxes
def merge_boxes(mask):
    """greedy merge of True cells into axis-aligned index boxes (i0,i1,j0,j1,k0,k1) (half-open)"""
    nx, ny, nz = mask.shape; rects = {}                       # per k: list of (x0,x1,j0,j1)
    boxes = []; open_prev = {}
    for k in range(nz):
        runs = {}
        for j in range(ny):
            row = mask[:, j, k]; i = 0
            while i < nx:
                if row[i]:
                    i0 = i
                    while i < nx and row[i]: i += 1
                    runs.setdefault((i0, i), []).append(j)
                else: i += 1
        cur = {}
        for (i0, i1), js in runs.items():
            js.sort(); a = js[0]; p = a
            for j in js[1:] + [None]:
                if j is not None and j == p + 1: p = j; continue
                cur[(i0, i1, a, p + 1)] = k
                if j is not None: a = p = j
        new_open = {}
        for key, k0 in cur.items():
            if key in open_prev: new_open[key] = open_prev.pop(key)
            else: new_open[key] = k
        for key, k0 in open_prev.items(): boxes.append((key[0], key[1], key[2], key[3], k0, k))
        open_prev = new_open
    for key, k0 in open_prev.items(): boxes.append((key[0], key[1], key[2], key[3], k0, nz))
    return boxes
class Grid:
    """local voxel map in the base frame: state 0 unknown, 1 free, 2 occupied"""
    def __init__(s, lo, hi, res):
        s.lo = np.array(lo, float); s.res = res; s.n = np.ceil((np.array(hi) - s.lo) / res).astype(int); s.st = np.zeros(s.n, np.uint8)
    def idx(s, p): return np.floor((np.asarray(p) - s.lo) / s.res).astype(int)
    def inside(s, i): return (i >= 0).all() and (i < s.n).all()
    def centre(s, i): return s.lo + (np.asarray(i) + 0.5) * s.res
    def boxes_of(s, mask, name):
        out = []
        for i0, i1, j0, j1, k0, k1 in merge_boxes(mask):
            lo = s.lo + np.array([i0, j0, k0]) * s.res; hi = s.lo + np.array([i1, j1, k1]) * s.res; out.append(("box", (lo + hi) / 2, np.eye(3), (hi - lo) / 2, f"{name}_{len(out)}"))
        return out
    def state_at(s, p):
        i = s.idx(p); return int(s.st[tuple(i)]) if s.inside(i) else 0
def ray_dist(o, d, shapes, maxr):
    """first hit distance of a unit ray against shapes (kind, centre, R, half, ...)"""
    best = maxr
    for kind, c, R, h, *_ in shapes:
        ol = R.T @ (o - c); dl = R.T @ d
        if kind == "box":
            with np.errstate(divide="ignore", invalid="ignore"): t1 = (-h - ol) / dl; t2 = (h - ol) / dl
            par = np.abs(dl) < 1e-12
            if np.any(par & (np.abs(ol) > h)): continue
            tn = np.max(np.where(par, -np.inf, np.minimum(t1, t2))); tf = np.min(np.where(par, np.inf, np.maximum(t1, t2)))
            if tn <= tf and tf >= 0 and max(tn, 0) < best: best = max(tn, 0)
        else:
            r, hz = h; a = dl[0] ** 2 + dl[1] ** 2; cands = []
            if a > 1e-12:
                b = 2 * (ol[0] * dl[0] + ol[1] * dl[1]); cc = ol[0] ** 2 + ol[1] ** 2 - r * r; disc = b * b - 4 * a * cc
                if disc >= 0:
                    for t in ((-b - np.sqrt(disc)) / (2 * a), (-b + np.sqrt(disc)) / (2 * a)):
                        if t >= 0 and abs(ol[2] + t * dl[2]) <= hz: cands.append(t)
            if abs(dl[2]) > 1e-12:
                for zc in (-hz, hz):
                    t = (zc - ol[2]) / dl[2]
                    if t >= 0 and (ol[0] + t * dl[0]) ** 2 + (ol[1] + t * dl[1]) ** 2 <= r * r: cands.append(t)
            if cands and min(cands) < best: best = min(cands)
    return best
TOF_FOV = np.radians(45.0); TOF_RANGE = 1.0; TOF_NOISE = 0.03           # 8x8 zones over 45 deg; ~1 m in the dark on a mid-grey target; 3 % noise (datasheet +-5 % at 2.7 sigma)
def tof_rays():
    a = (np.arange(8) - 3.5) / 8.0 * TOF_FOV; out = []
    for ay in a:
        for az in a:
            d = np.array([1.0, np.tan(ay), np.tan(az)]); out.append(d / np.linalg.norm(d))
    return np.array(out)                                              # in the tof frame: +x boresight, y left, z up
def scan_pose(rob, q5, shapes_truth, grid, rng):
    """one 8x8 ToF frame from the head at pose q5, integrated into `grid` (free along the ray, occupied at the return, noise added)"""
    T = rob.fk(rob.qd(q5)); H = T["head_link"]; origin = H[:3, :3] @ np.array([0.006, 0.03, 0.0]) + H[:3, 3]; rays = (H[:3, :3] @ tof_rays().T).T; hits = 0
    for d in rays:
        t = ray_dist(origin, d, shapes_truth, TOF_RANGE + 1e-6); hit = t < TOF_RANGE; tm = t * (1 + rng.normal(0, TOF_NOISE)) if hit else 0.6   # no return: assume free only to 0.6 m
        for r in np.arange(0.02, max(tm - grid.res, 0.0), grid.res * 0.5):
            i = grid.idx(origin + d * r)
            if grid.inside(i) and grid.st[tuple(i)] == 0: grid.st[tuple(i)] = 1
        if hit:
            i = grid.idx(origin + d * tm)
            if grid.inside(i): grid.st[tuple(i)] = 2; hits += 1
    return hits

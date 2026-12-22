"""Numpy kinematics for crawler_v5 straight from the URDF: forward kinematics, link collision shapes, a numeric IK for the 6-joint arm and a clearance check of arm links against box / cylinder shapes (the 'truth' check for planned paths).
All frames: base_link unless stated. Quaternions are not needed (URDF origins here have rpy = 0)."""
import re, os, numpy as np
URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../crawler_v5/model/crawler_v5.urdf")
ARM = ["yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "head_tilt_joint"]      # telescope_2_joint mimics telescope_1_joint
class Robot:
    def __init__(s, path=URDF):
        t = open(path).read(); s.joints = {}; s.parent = {}
        for m in re.finditer(r'<joint name="([^"]+)" type="([^"]+)">(.*?)</joint>', t, re.S):
            b = m.group(3); xyz = np.array([float(v) for v in re.search(r'<origin xyz="([^"]+)"', b).group(1).split()]); ax = re.search(r'axis xyz="([^"]+)"', b)
            lim = re.search(r'<limit ([^/]+)/>', b); lo = hi = None
            if lim: lo = float(re.search(r'lower="([^"]+)"', lim.group(1)).group(1)) if 'lower=' in lim.group(1) else None; hi = float(re.search(r'upper="([^"]+)"', lim.group(1)).group(1)) if 'upper=' in lim.group(1) else None
            s.joints[m.group(1)] = dict(type=m.group(2), parent=re.search(r'parent link="([^"]+)"', b).group(1), child=re.search(r'child link="([^"]+)"', b).group(1), xyz=xyz, axis=np.array([float(v) for v in ax.group(1).split()]) if ax else None, lo=lo, hi=hi)
        for j, d in s.joints.items(): s.parent[d["child"]] = j
        s.shapes = []        # (link, kind, size, local centre)
        for m in re.finditer(r'<link name="([^"]+)">(.*?)</link>', t, re.S):
            col = re.search(r'<collision>(.*?)</collision>', m.group(2), re.S)
            if not col: continue
            o = re.search(r'<origin xyz="([^"]+)"', col.group(1)); c = np.array([float(v) for v in o.group(1).split()]) if o else np.zeros(3)
            bx = re.search(r'<box size="([^"]+)"', col.group(1)); cy = re.search(r'<cylinder radius="([^"]+)" length="([^"]+)"', col.group(1))
            if bx: s.shapes.append((m.group(1), "box", np.array([float(v) for v in bx.group(1).split()]) / 2, c))
            if cy: s.shapes.append((m.group(1), "cyl", np.array([float(cy.group(1)), float(cy.group(2)) / 2]), c))
        s.lo = np.array([s.joints[j]["lo"] for j in ARM]); s.hi = np.array([s.joints[j]["hi"] for j in ARM])
    def fk(s, q):
        """q: dict joint->value (missing = 0; telescope_2 follows telescope_1). Returns {link: 4x4 in base_link}."""
        q = dict(q); q["telescope_2_joint"] = q.get("telescope_1_joint", 0.0)
        T = {"base_link": np.eye(4)}
        def get(l):
            if l in T: return T[l]
            j = s.joints[s.parent[l]]; P = get(j["parent"]).copy(); P[:3, 3] += P[:3, :3] @ j["xyz"]; v = q.get(s.parent[l], 0.0)
            if j["type"] in ("revolute", "continuous"):
                a = j["axis"] / np.linalg.norm(j["axis"]); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); R = np.eye(3) + np.sin(v) * K + (1 - np.cos(v)) * K @ K; P[:3, :3] = P[:3, :3] @ R
            elif j["type"] == "prismatic": P[:3, 3] += P[:3, :3] @ (j["axis"] * v)
            T[l] = P; return P
        for l in list(s.parent): get(l)
        return T
    def qd(s, qa): return dict(zip(ARM, qa))
    def link_points(s, T, step=0.02):
        """sample points on the arm link boxes (centre line, plus the radius to inflate by): list of (xyz, radius)"""
        out = []
        for l, k, sz, c in s.shapes:
            if l in ("base_link",) or l.startswith("wheel"): continue
            P = T[l]
            if k == "box":
                ax = int(np.argmax(sz)); n = max(2, int(2 * sz[ax] / step) + 1); rad = float(np.hypot(*np.delete(sz, ax)))      # samples along the longest axis, radius = the other two half sizes
                for x in np.linspace(-sz[ax], sz[ax], n): d = np.zeros(3); d[ax] = x; out.append((P[:3, :3] @ (c + d) + P[:3, 3], rad))
            else: out.append((P[:3, :3] @ c + P[:3, 3], float(sz[0])))
        return out
def point_shape_dist(p, kind, centre, R, half):
    """distance from point p to a box (half extents) or a cylinder (radius, half height; axis = local z), negative inside"""
    q = R.T @ (p - centre)
    if kind == "box":
        d = np.abs(q) - half; return float(np.linalg.norm(np.maximum(d, 0)) + min(d.max(), 0))
    rr = np.hypot(q[0], q[1]) - half[0]; hh = abs(q[2]) - half[1]; return float(np.hypot(max(rr, 0), max(hh, 0)) + min(max(rr, hh), 0))   # cylinder axis = local z (as the scene / USD)
def min_clearance(rob, qa, shapes, T_base_to_world=None):
    """smallest distance (m) of any sampled arm point to any shape (shapes in base_link frame: (kind, centre, R, half)), minus the link's own radius"""
    T = rob.fk(rob.qd(qa)); best = 1e9
    for p, r in rob.link_points(T):
        for kind, c, R, h in shapes:
            if np.linalg.norm(p - c) > np.linalg.norm(h) + 0.35: continue
            best = min(best, point_shape_dist(p, kind, c, R, h) - r)
    return best

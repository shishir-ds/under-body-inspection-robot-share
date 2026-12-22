"""Clearance mapper: builds the robot's own map from the 8x8 ToF sensors and its own pose estimate (/odometry/filtered_vo). No ground truth, no hand-made map.
Voxel layers (odom frame, 5 cm cells x 8 vertical layers of 2 cm from the floor to 0.16 m): a ray marks every layer it crosses free and the layer of its return occupied. The robot is 0.135 m tall, so a cell is PASSABLE only if every layer of its height band has been seen free (an overhang that a single ray passes under leaves a layer unknown or occupied); BLOCKED if any layer is occupied; otherwise UNKNOWN.
Upward ToF: free from the sensor height to the ceiling return, occupied at the ceiling if it is inside the layers (a ceiling lower than the robot). Forward ToF: free along the ray, occupied at a return inside the layers; floor returns are ignored.
/map (OccupancyGrid, frame map = odom): 100 blocked, 0 passable (or swept by the body), -1 unknown.  /ceiling_cm: lowest ceiling seen per cell.  /out/map_layers.npz every 5 s for scoring (never read by the robot)."""
import os, sys, math, time, collections, numpy as np, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sensors as S
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray
from scipy import ndimage
RES = 0.05; ORG = np.array([-1.5, -3.0]); N = np.array([160, 120]); NL = S.N_LAYERS; LH = S.LAYER_H; ZF = S.Z_FLOOR; OUT = os.environ.get("OUT", "/out")
class Mapper(Node):
    def __init__(s):
        super().__init__("mapper"); s.lo = np.zeros((N[0], N[1], NL), np.float32); s.seen = np.zeros((N[0], N[1], NL), bool); s.ceil = np.full(N, np.inf, np.float32); s.cobs = np.zeros(N, np.int32); s.swept = np.zeros(N, bool)
        s.poses = collections.deque(maxlen=400); s.zd = {n: S.zone_dirs(n) for n in S.TOF}; s.last_save = 0.0; s.snap_t = -1e9; s.n = {k: 0 for k in S.TOF}
        s.create_subscription(Odometry, "/odometry/filtered_vo", s.on_odom, 50)
        for n in S.TOF: s.create_subscription(Image, f"/{n}/range", lambda m, n=n: s.on_tof(n, m), 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE); s.pub = s.create_publisher(OccupancyGrid, "/map", qos); s.pubc = s.create_publisher(OccupancyGrid, "/ceiling_cm", qos); s.create_timer(0.5, s.publish); s.pc = s.create_publisher(Float64MultiArray, "/pose_correction", 10); s.ncorr = 0; s.cool_until = -1e9; s.scan_t = 0.0; s.corr_sum = 0.0
    def cell(s, x, y): return np.floor((np.asarray(x) - ORG[0]) / RES).astype(int), np.floor((np.asarray(y) - ORG[1]) / RES).astype(int)
    def ok(s, i, j): return (i >= 0) & (i < N[0]) & (j >= 0) & (j < N[1])
    def layer(s, z): return np.floor((np.asarray(z) - ZF) / LH).astype(int)
    def on_odom(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; x, y = m.pose.pose.position.x, m.pose.pose.position.y; q = m.pose.pose.orientation; psi = 2 * math.atan2(q.z, q.w); s.poses.append((t, x, y, psi))
        c, sn = math.cos(psi), math.sin(psi); u = np.arange(-S.ROBOT_HALF[0], S.ROBOT_HALF[0] + 1e-9, RES / 2); v = np.arange(-S.ROBOT_HALF[1], S.ROBOT_HALF[1] + 1e-9, RES / 2); U, V = np.meshgrid(u, v)
        i, j = s.cell(x + c * U - sn * V, y + sn * U + c * V); k = s.ok(i, j); s.swept[i[k], j[k]] = True
    def pose_at(s, t): return min(s.poses, key=lambda p: abs(p[0] - t)) if s.poses else None
    def mark_free(s, i, j, k):
        ok = s.ok(i, j) & (k >= 0) & (k < NL); i, j, k = i[ok], j[ok], k[ok]; s.seen[i, j, k] = True; s.lo[i, j, k] = np.maximum(s.lo[i, j, k] - 0.1, -4.0)
    def mark_occ(s, i, j, k):
        if s.ok(i, j) and 0 <= k < NL: s.seen[i, j, k] = True; s.lo[i, j, k] = min(s.lo[i, j, k] + 0.85, 4.0)
    def match(s, name, x, y, psi, d, V, pos):
        """Drift correction from the map itself: the obstacle returns of this scan (nearest return per zone, above the floor) are shifted by small (dx, dy, dyaw) about the robot until they lie on the obstacles already in the map (wheels, spare tyre, ...); the best shift is applied half way and published to the pose estimator. Needs >= 6 returns that already agree with the map to within 20 cm."""
        if len(s.poses) > 12 and abs(math.remainder(s.poses[-1][3] - s.poses[-12][3], 2 * math.pi)) > 0.03: return x, y, psi      # not while turning
        if s.scan_t < s.cool_until: return x, y, psi                       # the previous correction has not reached the pose stream yet: matching again would count it twice
        blocked = (s.lo > 0.6).any(2)
        if blocked.sum() < 12: return x, y, psi
        c, sn = math.cos(psi), math.sin(psi); o = np.array([x + c * pos[0] - sn * pos[1], y + sn * pos[0] + c * pos[1], pos[2]]); W = np.stack([c * V[:, 0] - sn * V[:, 1], sn * V[:, 0] + c * V[:, 1], V[:, 2]], 1)
        ok = (d > 0.10) & (d < 0.9); P = o[None] + d[:, None] * W; ok &= P[:, 2] > ZF + 0.012; P = P[ok][:, :2]
        if len(P) < 6: return x, y, psi
        DF = ndimage.distance_transform_edt(~blocked) * RES
        def sc(Q): i = np.clip(np.floor((Q[:, 0] - ORG[0]) / RES).astype(int), 0, N[0] - 1); j = np.clip(np.floor((Q[:, 1] - ORG[1]) / RES).astype(int), 0, N[1] - 1); return DF[i, j]
        d0 = sc(P); inl = d0 < 0.20
        if inl.sum() < 6 or d0[inl].mean() < 0.03: return x, y, psi
        Q0 = P[inl] - np.array([x, y]); best = (d0[inl].mean(), 0.0, 0.0, 0.0)
        for th in (0.0,):                                        # translation only: heading comes from the IMU; a map-based heading correction ran away in tests
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); Qr = Q0 @ R.T + np.array([x, y])
            for dx in np.arange(-0.15, 0.1501, 0.03):
                for dy in np.arange(-0.15, 0.1501, 0.03):
                    v = sc(Qr + np.array([dx, dy])).mean()
                    if v < best[0] - 1e-9: best = (v, dx, dy, th)
        if d0[inl].mean() - best[0] < 0.015 or math.hypot(best[1], best[2]) > 0.13: return x, y, psi
        g = 0.5; dx, dy, th = best[1] * g, best[2] * g, best[3] * g; s.ncorr += 1; s.cool_until = s.scan_t + 1.5; s.corr_sum += math.hypot(dx, dy)
        mm = Float64MultiArray(); mm.data = [float(x), float(y), float(th), float(dx), float(dy)]; s.pc.publish(mm)
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); nx, ny = R @ np.array([0.0, 0.0]) + np.array([x + dx, y + dy]); return nx, ny, psi + th
    def on_tof(s, name, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; p = s.pose_at(t); s.scan_t = t
        if p is None: return
        _, x, y, psi = p; c, sn = math.cos(psi), math.sin(psi); d = np.frombuffer(m.data, np.float32).reshape(64); pos = np.array(S.TOF[name][0]); V = s.zd[name]; s.n[name] += 1
        if name.startswith("front") and os.environ.get("CORR"): x, y, psi = s.match(name, x, y, psi, d, V, pos); c, sn = math.cos(psi), math.sin(psi)
        o = np.array([x + c * pos[0] - sn * pos[1], y + sn * pos[0] + c * pos[1], pos[2]]); W = np.stack([c * V[:, 0] - sn * V[:, 1], sn * V[:, 0] + c * V[:, 1], V[:, 2]], 1)
        for k in range(64):
            vec = W[k]; dd = d[k]; hit = dd > 0.02; tmax = dd if hit else S.TOF_RANGE
            r = np.arange(0.03, max(tmax - 0.02, 0.03), RES / 2); z = o[2] + r * vec[2]; keep = z > ZF + 0.005; r, z = r[keep], z[keep]              # stop at the floor
            if name.startswith("front"):
                perp = np.array([-vec[1], vec[0]]); perp = perp / max(np.linalg.norm(perp), 1e-9); half = r * math.tan(math.radians(45.0 / 8 / 2))
                for f_ in (-1.0, 0.0, 1.0):                      # a zone returns the nearest object anywhere in its cone, so no return = the whole cone is free: fill it sideways and vertically
                    i, j = s.cell(o[0] + r * vec[0] + f_ * half * perp[0], o[1] + r * vec[1] + f_ * half * perp[1])
                    for v_ in (-1.0, -0.5, 0.0, 0.5, 1.0): s.mark_free(i, j, s.layer(np.maximum(z + v_ * half, ZF + 0.005)))
                if hit:
                    zh = o[2] + dd * vec[2]
                    if zh > ZF + 0.012:                          # a return on the floor is not an obstacle; anything above it inside the layers is
                        i, j = s.cell(o[0] + dd * vec[0], o[1] + dd * vec[1]); s.mark_occ(i, j, int(s.layer(zh)))
            else:                                                # upward ToF: the column above the sensor
                if hit: i, j = s.cell(o[0] + dd * vec[0], o[1] + dd * vec[1]); zc = o[2] + dd * vec[2]
                else: i, j = s.cell(o[0] + 0.10 * vec[0], o[1] + 0.10 * vec[1]); zc = 9.0
                if not s.ok(i, j): continue
                s.ceil[i, j] = min(s.ceil[i, j], zc + S.BASE_Z) if s.cobs[i, j] else zc + S.BASE_Z; s.cobs[i, j] += 1
                top = min(zc, ZF + NL * LH); ks = np.arange(int(s.layer(o[2])), NL)
                for kk in ks:
                    zl = ZF + (kk + 0.5) * LH
                    if zl < top - LH / 2: s.mark_free(np.array([i]), np.array([j]), np.array([kk]))
                if hit and zc < ZF + NL * LH: s.mark_occ(i, j, int(s.layer(zc)))
    def classify(s):
        blocked = (s.lo > 0.6).any(2); passable = s.seen.all(2) & (s.lo < 0).all(2); passable |= s.swept; blocked &= ~s.swept
        return blocked, passable & ~blocked
    def publish(s):
        blocked, passable = s.classify(); g = np.full(N, -1, np.int8); g[passable] = 0; g[blocked] = 100
        m = OccupancyGrid(); m.header.stamp = s.get_clock().now().to_msg(); m.header.frame_id = "map"; m.info.resolution = RES; m.info.width, m.info.height = int(N[0]), int(N[1])
        m.info.origin.position.x, m.info.origin.position.y = float(ORG[0]), float(ORG[1]); m.info.origin.orientation.w = 1.0; m.data = g.T.reshape(-1).tolist(); s.pub.publish(m)
        c = OccupancyGrid(); c.header = m.header; c.info = m.info; cm = np.where(s.cobs > 0, np.minimum(s.ceil * 100.0, 126.0), -1).astype(np.int8); c.data = cm.T.reshape(-1).tolist(); s.pubc.publish(c)
        if s.poses and os.path.isdir(OUT) and s.poses[-1][0] - s.snap_t >= 1.0:         # a map snapshot every sim second, for the video (never read by the robot)
            s.snap_t = s.poses[-1][0]; os.makedirs(f"{OUT}/snap", exist_ok=True); np.savez_compressed(f"{OUT}/snap/s_{int(round(s.snap_t)):05d}.npz", blocked=blocked, passable=passable, cobs=s.cobs, pose=np.array(s.poses[-1]))
        if time.time() - s.last_save > 5.0 and os.path.isdir(OUT): s.last_save = time.time(); np.savez_compressed(f"{OUT}/map_layers.npz", seen=s.seen, lo=s.lo, blocked=blocked, passable=passable, ceil=s.ceil, cobs=s.cobs, swept=s.swept, org=ORG, res=RES)
rclpy.init(); rclpy.spin(Mapper())

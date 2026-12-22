"""Autonomous under-vehicle mission with no prior map: ENTER (drive forward until an underbody is overhead) -> EXPLORE (frontier-based: drive to the edge of what the ToF sensors have mapped, spin to look around, repeat) -> SWEEP (lanes generated from the map the robot built, driven with Nav2).
Decisions use only /map, /ceiling_cm and the robot's own pose estimate. /odom_gt is recorded for scoring and never used.  python3 mission.py OUT_DIR [--ros-args -p use_sim_time:=true]"""
import os, sys, math, time, json, csv, threading, numpy as np, rclpy
from scipy import ndimage as ndi
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
OUT = sys.argv[1]; RES = 0.05
SAFE_R = 0.39                 # a goal (where the robot spins in place) must be this far from any occupied cell: the body 0.60 x 0.38 m sweeps a 0.36 m radius when it turns
LANE_R = 0.38                 # a lane cell must be this far from any occupied cell: half width 0.19 + margin
LANE_SP = 0.20                # lane spacing (m): the upward sensor strip is ~0.12 m wide per pass, the body 0.38 m
MAX_EXPLORE_ITERS = int(os.environ.get("MAX_EXPLORE", "30")); GOAL_TIMEOUT = 90.0; REACH_M = float(os.environ.get("REACH_M", "0.45")); SPIN_EVERY = 3
class Obs(Node):
    def __init__(s):
        super().__init__("mission_obs"); s.g = None; s.c = None; s.est = None; s.gt = None; s.org = None; s.t = 0.0
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        s.create_subscription(OccupancyGrid, "/map", s.on_map, q); s.create_subscription(OccupancyGrid, "/ceiling_cm", s.on_ceil, q)
        s.create_subscription(Odometry, "/odometry/filtered_vo", s.on_est, 20); s.create_subscription(Odometry, "/odom_gt", s.on_gt, 20); s.pub = s.create_publisher(Twist, "/cmd_vel", 10)
    @staticmethod
    def arr(m): return np.array(m.data, np.int16).reshape(m.info.height, m.info.width).T
    def on_map(s, m): s.g = s.arr(m); s.org = (m.info.origin.position.x, m.info.origin.position.y)
    def on_ceil(s, m): s.c = s.arr(m)
    def on_est(s, m): q = m.pose.pose.orientation; s.est = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)); s.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    def on_gt(s, m): q = m.pose.pose.orientation; s.gt = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))     # scoring only
    def cell(s, x, y): return int((x - s.org[0]) / RES), int((y - s.org[1]) / RES)
    def xy(s, i, j): return s.org[0] + (i + 0.5) * RES, s.org[1] + (j + 0.5) * RES
rclpy.init(args=sys.argv); obs = Obs(); ex = SingleThreadedExecutor(); ex.add_node(obs); threading.Thread(target=ex.spin, daemon=True).start()
nav = BasicNavigator(); nav._waitForNodeToActivate("bt_navigator")
log = []; phase = {"name": "wait"}; stats = {"explore_goals": 0, "explore_failed": 0, "lane_goals": 0, "lane_failed": 0}
def record():
    while True:
        if obs.est and obs.gt: log.append((obs.t, *obs.gt, *obs.est, phase["name"]))
        time.sleep(0.2)
threading.Thread(target=record, daemon=True).start()
def pose(x, y, yaw):
    p = PoseStamped(); p.header.frame_id = "map"; p.header.stamp = nav.get_clock().now().to_msg(); p.pose.position.x, p.pose.position.y = float(x), float(y); p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); return p
def go(x, y, yaw, timeout=GOAL_TIMEOUT):
    nav.goToPose(pose(x, y, yaw)); t0 = time.time()
    while not nav.isTaskComplete():
        time.sleep(0.1)
        if time.time() - t0 > timeout: nav.cancelTask(); time.sleep(1.0); return False
    return nav.getResult() == TaskResult.SUCCEEDED
def spin_scan():
    nav.spin(spin_dist=2 * math.pi, time_allowance=25); t0 = time.time()
    while not nav.isTaskComplete():
        time.sleep(0.1)
        if time.time() - t0 > 40: nav.cancelTask(); break
def look_around():
    """first look-around at the start (and when nothing is yet known to be big enough for the body): a slow open-loop 360 degree turn. Nav2's own spin refuses (unknown space around the robot counts as a possible collision), so this relies on the operator having parked the robot on clear floor."""
    w = 0.5; t0 = obs.t
    while obs.t - t0 < 2 * math.pi / w:
        m = Twist(); m.angular.z = w; obs.pub.publish(m); time.sleep(0.05)
    obs.pub.publish(Twist()); time.sleep(0.5)
def wait_maps():
    while obs.g is None or obs.c is None or obs.est is None: time.sleep(0.2)
def analyse():
    g, c = obs.g, obs.c; occ = g == 100; free = g == 0; unk = g == -1; dist = ndi.distance_transform_edt(~occ) * RES
    passable = free; yy, xx = np.mgrid[-8:9, -8:9]; disc = (np.hypot(xx, yy) * RES <= SAFE_R)                       # whole body incl. corners swept by a spin: radius 0.355 + margin
    safe = ndi.binary_erosion(passable, structure=disc, border_value=0); rect_x = np.ones((15, 11), bool)               # 0.70 x 0.50 m: the 0.60 x 0.38 m body + 4-5 cm margin, driving along x
    lane_ok = ndi.binary_erosion(passable, structure=rect_x, border_value=0); rect_y = np.ones((11, 15), bool)
    trav = lane_ok | ndi.binary_erosion(passable, structure=rect_y, border_value=0) | safe                            # cells the body fits at (facing x or y, or any heading where a full disc fits)
    low = (c >= 0) & (c < 60); region = ndi.binary_dilation(low, iterations=int(REACH_M / RES)) if low.any() else np.zeros_like(low)          # underbody zone: within REACH_M of anything seen under a ceiling < 0.6 m
    ri, rj = obs.cell(obs.est[0], obs.est[1]); lab, n = ndi.label(trav, structure=np.ones((3, 3)))
    if lab[ri, rj] == 0:            # robot not on a cell where the body provably fits (e.g. at the very start): use the nearest one
        d_, idx = ndi.distance_transform_edt(lab == 0, return_indices=True); ri2, rj2 = idx[0][ri, rj], idx[1][ri, rj]; rl = lab[ri2, rj2]
    else: rl = lab[ri, rj]
    return dict(g=g, c=c, occ=occ, free=free, unk=unk, dist=dist, safe=safe, lane_ok=lane_ok, trav=trav, low=low, region=region, reach=(lab == rl), ri=ri, rj=rj)
def pick_frontier(A, blacklist):
    """Ceiling-driven frontier: the underbody zone R = everything within REACH_M of a cell where a low ceiling (< 0.6 m) was seen. Goals are safe, reachable cells on the edge of R: driving there makes the up-pointing ToF see new ceiling, which pushes R outward. The car's outline ends it: open floor reads 'no return' (high ceiling) and adds nothing to R."""
    cross = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool); R = A["region"]; edge = A["reach"] & R & ~ndi.binary_erosion(R, structure=cross)
    for (bx, by) in blacklist:
        bi, bj = obs.cell(bx, by); r = int(0.10 / RES); edge[max(bi - r, 0):bi + r + 1, max(bj - r, 0):bj + r + 1] = False
    if not edge.any(): return None
    ii, jj = np.nonzero(edge); d = np.hypot(ii - A["ri"], jj - A["rj"]); m = int(np.argmin(d)); gi, gj = ii[m], jj[m]; gx, gy = obs.xy(gi, gj)
    w = 8; sub = ~R[max(gi - w, 0):gi + w + 1, max(gj - w, 0):gj + w + 1]; ui, uj = np.nonzero(sub)             # face the side where the zone ends
    yaw = math.atan2(uj.mean() - (gj - max(gj - w, 0)), ui.mean() - (gi - max(gi - w, 0))) if len(ui) else 0.0
    return gx, gy, yaw
def enter():
    phase["name"] = "enter"; t0 = time.time(); ri = None
    while time.time() - t0 < 120:
        A = analyse() if obs.g is not None and obs.c is not None else None
        if A is not None and A["low"].sum() >= 6: break
        # stop if something occupied is straight ahead (< 0.45 m)
        if obs.g is not None:
            x, y, psi = obs.est; stop = False
            for r in np.arange(0.35, 0.5, RES):
                i, j = obs.cell(x + r * math.cos(psi), y + r * math.sin(psi))
                if 0 <= i < obs.g.shape[0] and 0 <= j < obs.g.shape[1] and obs.g[i, j] == 100: stop = True
            if stop: break
        m = Twist(); m.linear.x = 0.15; obs.pub.publish(m); time.sleep(0.05)
    obs.pub.publish(Twist()); time.sleep(0.5)
def explore():
    phase["name"] = "explore"; black = []; it = 0; retried = False
    while it < MAX_EXPLORE_ITERS:
        it += 1; A = analyse(); goal = pick_frontier(A, black)
        if goal is None and not retried and it == 1:           # nothing is known to be big enough for the body yet: look around once more where the robot stands
            retried = True; look_around(); A = analyse(); goal = pick_frontier(A, black)
        if goal is None:
            cross = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool); R = A["region"]; e0 = A["reach"] & R & ~ndi.binary_erosion(R, structure=cross)
            print(f"[mission] no frontier left: passable {int(A['free'].sum())} reach {int(A['reach'].sum())} safe {int(A['safe'].sum())} region {int(R.sum())} edge(before blacklist) {int(e0.sum())} blacklist {len(black)}", flush=True); break
        retried = False
        print(f"[mission] explore {it}: goal ({goal[0]:.2f}, {goal[1]:.2f}) known free {int(A['free'].sum())} occupied {int(A['occ'].sum())}", flush=True)
        ok = go(*goal); stats["explore_goals" if ok else "explore_failed"] += 1; black.append((goal[0], goal[1]))
        if ok:
            A2 = analyse(); ci, cj = obs.cell(obs.est[0], obs.est[1])
            if A2["safe"][ci, cj]: spin_scan()          # Nav2 spins (and checks the footprint) only where the whole disc is known free
    return it
def plan_lanes():
    A = analyse(); lab2, _ = ndi.label(A["lane_ok"], structure=np.ones((3, 3))); roi = (lab2 == lab2[A["ri"], A["rj"]]) & ndi.binary_dilation(A["low"], iterations=int(0.3 / RES)); lanes = []; safe = A["safe"]
    if not roi.any(): return [], A
    jj = np.nonzero(roi.any(0))[0]; j0, j1 = jj.min(), jj.max(); step = int(round(LANE_SP / RES)); direction = 1
    for j in range(j0 + 2, j1 + 1, step):
        row = roi[:, j]; segs = []; i = 0
        while i < len(row):
            if row[i]:
                a = i
                while i < len(row) and row[i]: i += 1
                b = i - 1
                while a <= b and not safe[a, j]: a += 1          # lane ends (where the robot turns) must be spin-safe
                while b >= a and not safe[b, j]: b -= 1
                if (b - a + 1) * RES >= 0.5: segs.append((a, b))
            else: i += 1
        if direction < 0: segs = segs[::-1]
        for a, b in segs:
            p, q = (a, b) if direction > 0 else (b, a); lanes.append((*obs.xy(p, j), *obs.xy(q, j), 0.0 if direction > 0 else math.pi))
        if segs: direction = -direction
    return lanes, A
def sweep(lanes):
    phase["name"] = "sweep"
    for (x0, y0, x1, y1, yaw) in lanes:
        ok0 = go(x0, y0, yaw); r0 = str(nav.getResult()); ok1 = go(x1, y1, yaw) if ok0 else False; r1 = str(nav.getResult()) if ok0 else "-"
        stats["lane_goals" if ok0 and ok1 else "lane_failed"] += 1
        print(f"[mission] lane y={y0:.2f} x {x0:.2f}->{x1:.2f}: {'ok' if ok0 and ok1 else 'FAILED'} ({r0}, {r1})", flush=True)
t_start = time.time(); wait_maps(); phase["name"] = "scan0"; look_around(); enter(); n_it = explore();   # assumption: the operator parks the robot on clear floor, so a first look-around spin at the start is safe
lanes, A = plan_lanes(); print(f"[mission] {len(lanes)} lanes planned from the robot's own map", flush=True); sweep(lanes); phase["name"] = "done"
res = {"wall_s": time.time() - t_start, "explore_iterations": n_it, "lanes_planned": len(lanes), "lanes": [list(map(float, l)) for l in lanes], **stats}
json.dump(res, open(f"{OUT}/mission_result.json", "w"), indent=1)
csv.writer(open(f"{OUT}/mission_path.csv", "w")).writerows([["t", "gt_x", "gt_y", "gt_yaw", "est_x", "est_y", "est_yaw", "phase"]] + log); print(json.dumps({k: v for k, v in res.items() if k != "lanes"}, indent=1)); nav.destroy_node(); rclpy.shutdown()

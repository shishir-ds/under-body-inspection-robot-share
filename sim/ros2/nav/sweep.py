"""Fixed sweep (stage 2): lawnmower lanes under the car, sent to Nav2 as NavigateThroughPoses; logs the true path and the estimated path and scores the run.
Run in the ROS container with sim time: python3 sweep.py OUT_DIR [MAP_PGM]    Output: OUT_DIR/sweep_result.json, sweep_path.csv"""
import sys, math, time, json, csv, numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
OUT = sys.argv[1]; PGM = sys.argv[2] if len(sys.argv) > 2 else None
LANES_Y = [-0.45, -0.27, -0.09, 0.09, 0.27, 0.45]; X_A, X_B = -1.9, 0.8   # wheels sit at |y|>=0.70 (x -1.66..-1.12 and 1.10..1.64), spare tyre at x>=1.48: keep the 0.38 m base clear of both      # base positions; the upward camera sits 0.25 m ahead and 0.13 m left of the base origin
def waypoints():
    w = []; fwd = True
    for i, y in enumerate(LANES_Y):
        a, b = (X_A, X_B) if fwd else (X_B, X_A); yaw = 0.0 if fwd else math.pi
        if i == 0: w.append((a, y, yaw))
        w.append((b, y, yaw))
        if i + 1 < len(LANES_Y): w.append((b, LANES_Y[i + 1], math.pi if fwd else 0.0))
        fwd = not fwd
    return w
class Rec(Node):
    def __init__(s):
        super().__init__("sweep_recorder"); s.gt = None; s.est = None; s.rows = []; s.seg = -1
        s.create_subscription(Odometry, "/odom_gt", lambda m: setattr(s, "gt", (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 10)
        s.create_subscription(Odometry, "/odometry/filtered_vo", lambda m: setattr(s, "est", (m.pose.pose.position.x - 2.8, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 10)
        s.create_timer(0.2, s.tick)
    def tick(s):
        if s.gt and s.est: s.rows.append((s.get_clock().now().nanoseconds * 1e-9, *s.gt, *s.est, s.seg))
rclpy.init(args=sys.argv); nav = BasicNavigator(); rec = Rec()
import threading; from rclpy.executors import SingleThreadedExecutor
_ex = SingleThreadedExecutor(); _ex.add_node(rec); threading.Thread(target=_ex.spin, daemon=True).start()   # recorder spins on its own thread
nav._waitForNodeToActivate("bt_navigator")
def pose(x, y, yaw):
    p = PoseStamped(); p.header.frame_id = "map"; p.header.stamp = nav.get_clock().now().to_msg(); p.pose.position.x, p.pose.position.y = x, y; p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); return p
W = waypoints(); t0 = time.time(); print(f"[sweep] {len(W)} waypoints, sent one at a time (NavigateThroughPoses would drop goals within 0.7 m as 'passed')", flush=True)
ok = True; seg_log = []
for k, w in enumerate(W):
    rec.seg = k; nav.goToPose(pose(*w)); last = 0
    while not nav.isTaskComplete():
        time.sleep(0.05); fb = nav.getFeedback()
        if fb and time.time() - last > 10: last = time.time(); print(f"[sweep] waypoint {k + 1}/{len(W)}  distance remaining {fb.distance_remaining:.2f} m", flush=True)
    r = nav.getResult(); seg_log.append(str(r))
    if r != TaskResult.SUCCEEDED: print(f"[sweep] waypoint {k + 1} {r}", flush=True); ok = False; break
res = TaskResult.SUCCEEDED if ok else TaskResult.FAILED
R = np.array(rec.rows) if rec.rows else np.zeros((0, 8)); out = {"result": str(res), "wall_s": time.time() - t0, "waypoints": len(W)}
if len(R):
    out["sim_s"] = float(R[-1, 0] - R[0, 0]); out["path_length_m"] = float(np.hypot(np.diff(R[:, 1]), np.diff(R[:, 2])).sum())
    # tracking: on each straight lane segment (waypoint k-1 -> k, same y) the true base y against that lane's y, ignoring 0.15 m at each end; plus how far the true path reached and how much floor the up camera strip (0.25 m ahead, 0.13 m left, +-12 cm wide) covered
    errs = []
    for k in range(1, len(W)):
        if abs(W[k][1] - W[k - 1][1]) < 1e-6 and abs(W[k][0] - W[k - 1][0]) > 1.0:
            lo, hi = sorted((W[k][0], W[k - 1][0])); m = (R[:, 7] == k) & (R[:, 1] > lo + 0.15) & (R[:, 1] < hi - 0.15); errs += list(R[m, 2] - W[k][1])
    e = np.abs(np.array(errs)) if errs else None
    out["lane_error_rms_m"] = float(np.sqrt((e ** 2).mean())) if e is not None else None; out["lane_error_p90_m"] = float(np.percentile(e, 90)) if e is not None else None; out["lane_error_max_m"] = float(e.max()) if e is not None else None
    out["true_x_range"] = [float(R[:, 1].min()), float(R[:, 1].max())]; out["true_y_range"] = [float(R[:, 2].min()), float(R[:, 2].max())]; out["est_vs_true_max_m"] = float(np.hypot(R[:, 1] - R[:, 4], R[:, 2] - R[:, 5]).max())
    cx = R[:, 1] + 0.25 * np.cos(R[:, 3]) - 0.13 * np.sin(R[:, 3]); cy = R[:, 2] + 0.25 * np.sin(R[:, 3]) + 0.13 * np.cos(R[:, 3]); cells = set()
    for x_, y_ in zip(cx, cy):
        for k_ in range(-6, 7): cells.add((int((x_ - X_A) / 0.02), int((y_ + 0.6 + k_ * 0.02) / 0.02)))
    nx, ny = int((X_B - X_A) / 0.02), int(1.2 / 0.02); out["camera_strip_coverage_pct"] = 100.0 * len([c for c in cells if 0 <= c[0] < nx and 0 <= c[1] < ny]) / (nx * ny)
    out["est_vs_true_final_m"] = float(math.hypot(R[-1, 1] - R[-1, 4], R[-1, 2] - R[-1, 5]))
    out["est_vs_true_rms_m"] = float(np.sqrt(((R[:, 1] - R[:, 4]) ** 2 + (R[:, 2] - R[:, 5]) ** 2).mean()))
    if PGM:        # does the true base centre ever sit in a blocked cell of the floor map?
        from PIL import Image
        im = np.array(Image.open(PGM)); H, Wd = im.shape; xi = ((R[:, 1] + 5.0) / 0.02).astype(int); yi = (H - 1 - ((R[:, 2] + 3.0) / 0.02).astype(int)); okc = (xi >= 0) & (xi < Wd) & (yi >= 0) & (yi < H)
        out["samples_in_blocked_cells"] = int((im[yi[okc], xi[okc]] < 128).sum())
json.dump(out, open(f"{OUT}/sweep_result.json", "w"), indent=1); print(json.dumps(out, indent=1))
csv.writer(open(f"{OUT}/sweep_path.csv", "w")).writerows([["t", "gt_x", "gt_y", "gt_yaw", "est_x", "est_y", "est_yaw", "segment"]] + R.tolist())
nav.destroy_node(); rclpy.shutdown()

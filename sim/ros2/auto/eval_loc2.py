"""10-minute localisation A/B in Isaac: drives forward, an in-place U-turn, back, another turn, forward, and scores two estimators fed by the same visual odometry against the ground truth:
 A = EKF with wheel odometry (the old setup, /odometry/filtered_vo)   B = EKF with commanded-speed input only (no encoders, /odometry/ekf_raw).   python3 eval_loc2.py OUT_DIR"""
import math, json, sys, rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
OUT = sys.argv[1]
PATH = [(0, 20, 0.20, 0.0), (20, 26.5, 0.0, 0.5), (26.5, 46.5, 0.20, 0.0), (46.5, 53, 0.0, -0.5), (53, 68, 0.20, 0.0)]; END = 70.0
class N(Node):
    def __init__(s):
        super().__init__("eval_loc2"); s.t = 0.0; s.rows = []; s.last = {}; s.nvo = 0; s.pub = s.create_publisher(Twist, "/cmd_vel", 10); s.create_subscription(Clock, "/clock", s.on_clock, 10)
        for k, topic in (("gt", "/odom_gt"), ("A", "/odometry/filtered_vo"), ("B", "/odometry/ekf_raw")): s.create_subscription(Odometry, topic, lambda m, k=k: s.last.__setitem__(k, s.pose(m)), 10)
        s.create_subscription(Odometry, "/vo/odom", lambda m: setattr(s, "nvo", s.nvo + 1), 10); s.create_timer(0.05, s.tick); s.done = False
    @staticmethod
    def pose(m): q = m.pose.pose.orientation; return (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))
    def on_clock(s, m): s.t = m.clock.sec + m.clock.nanosec * 1e-9
    def tick(s):
        v = Twist()
        for t0, t1, vx, wz in PATH:
            if t0 <= s.t < t1: v.linear.x, v.angular.z = vx, wz
        s.pub.publish(v)
        if len(s.last) == 3 and s.t > 0.5: s.rows.append((s.t, *s.last["gt"], *s.last["A"], *s.last["B"]))
        if s.t >= END: s.done = True
rclpy.init(); n = N()
while rclpy.ok() and not n.done: rclpy.spin_once(n, timeout_sec=0.1)
R = n.rows; wrap = lambda a: math.atan2(math.sin(a), math.cos(a)); g0, a0, b0 = R[0][1:4], R[0][4:7], R[0][7:10]
res = {"samples": len(R), "vo_messages_received": n.nvo, "path_length_m": sum(math.hypot(R[i][1] - R[i - 1][1], R[i][2] - R[i - 1][2]) for i in range(1, len(R)))}
for name, base, off in (("A_with_wheel_odometry", a0, 4), ("B_no_wheel_odometry", b0, 7)):
    e = [math.hypot((r[1] - g0[0]) - (r[off] - base[0]), (r[2] - g0[1]) - (r[off + 1] - base[1])) for r in R]; y = [abs(wrap(wrap(r[3] - g0[2]) - wrap(r[off + 2] - base[2]))) for r in R]
    res[name] = {"final_err_m": e[-1], "rms_err_m": math.sqrt(sum(v * v for v in e) / len(e)), "max_err_m": max(e), "max_yaw_err_deg": math.degrees(max(y))}
json.dump(res, open(f"{OUT}/loc2_result.json", "w"), indent=1); print(json.dumps(res, indent=1))
open(f"{OUT}/loc2_traj.csv", "w").write("t,gt_x,gt_y,gt_yaw,A_x,A_y,A_yaw,B_x,B_y,B_yaw\n" + "\n".join(",".join(f"{v:.4f}" for v in r) for r in R)); n.pub.publish(Twist()); rclpy.shutdown()

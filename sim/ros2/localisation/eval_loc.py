"""Drives the sim robot along a fixed path (/cmd_vel, timed by /clock) and scores wheel odometry vs the EKF output against /odom_gt.
Run in a ROS 2 Jazzy container next to the sim. Output: /out/loc_result.json and /out/loc_traj.csv (all poses aligned at the start)."""
import math, json, sys, rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
END = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
PATH = [(0, 8, 0.20, 0.0), (8, 12, 0.20, 0.15), (12, 16, 0.20, -0.15)]    # (t0, t1, vx, wz) in sim seconds; keeps the robot under the car (x -2..2 m, from about t = 4 s)
class N(Node):
    def __init__(s):
        super().__init__("eval_loc"); s.t = 0.0; s.rows = []; s.last = {}
        s.pub = s.create_publisher(Twist, "/cmd_vel", 10)
        s.create_subscription(Clock, "/clock", s.on_clock, 10)
        for k, topic in (("gt", "/odom_gt"), ("wheel", "/wheel_odom"), ("ekf", "/odometry/filtered"), ("ekfvo", "/odometry/filtered_vo")):
            s.create_subscription(Odometry, topic, lambda m, k=k: s.last.__setitem__(k, s.pose(m)), 10)
        s.create_timer(0.05, s.tick); s.done = False
    @staticmethod
    def pose(m):
        q = m.pose.pose.orientation; return (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))
    def on_clock(s, m): s.t = m.clock.sec + m.clock.nanosec * 1e-9
    def tick(s):
        v = Twist()
        for t0, t1, vx, wz in PATH:
            if t0 <= s.t < t1: v.linear.x, v.angular.z = vx, wz
        s.pub.publish(v)
        if len(s.last) == 4 and s.t > 0.5: s.rows.append((s.t, *s.last["gt"], *s.last["wheel"], *s.last["ekf"], *s.last["ekfvo"]))
        if s.t >= END: s.done = True
rclpy.init(); n = N()
while rclpy.ok() and not n.done: rclpy.spin_once(n, timeout_sec=0.1)
R = n.rows; wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
g0, w0, e0, v0 = R[0][1:4], R[0][4:7], R[0][7:10], R[0][10:13]
def err(i, base, off):
    out = []
    for r in R:
        gx, gy, gp = r[1] - g0[0], r[2] - g0[1], wrap(r[3] - g0[2])
        px, py, pp = r[off] - base[0], r[off + 1] - base[1], wrap(r[off + 2] - base[2])
        out.append((math.hypot(gx - px, gy - py), abs(wrap(gp - pp))))
    return out
res = {"samples": len(R), "sim_seconds": R[-1][0] - R[0][0], "path_length_m": sum(math.hypot(R[i][1] - R[i - 1][1], R[i][2] - R[i - 1][2]) for i in range(1, len(R)))}
for name, base, off in (("wheel_odom", w0, 4), ("ekf", e0, 7), ("ekf_with_vo", v0, 10)):
    e = err(0, base, off); pos = [a for a, _ in e]; yaw = [b for _, b in e]
    res[name] = {"final_pos_err_m": pos[-1], "rms_pos_err_m": math.sqrt(sum(p * p for p in pos) / len(pos)), "final_yaw_err_deg": math.degrees(yaw[-1]), "max_yaw_err_deg": math.degrees(max(yaw))}
json.dump(res, open("/out/loc_result.json", "w"), indent=1); print(json.dumps(res, indent=1))
open("/out/loc_traj.csv", "w").write("t,gt_x,gt_y,gt_yaw,wheel_x,wheel_y,wheel_yaw,ekf_x,ekf_y,ekf_yaw,ekfvo_x,ekfvo_y,ekfvo_yaw\n" + "\n".join(",".join(f"{v:.4f}" for v in r) for r in R))
n.pub.publish(Twist()); rclpy.shutdown()

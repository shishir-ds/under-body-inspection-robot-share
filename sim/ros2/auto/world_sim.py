"""Stand-in for Isaac Sim during development on a Mac: a kinematic robot in the analytic underbody world (sim/scene/underbody_geoms.json + floor) with the same topics the Isaac scene publishes:
/clock, /odom_gt, /odometry/filtered_vo (the robot's own estimate, odom frame, origin = start pose), /up_tof_front/range, /up_tof_rear/range, /front_tof/range (8x8 Image 32FC1), subscribes /cmd_vel.
Estimate model: speed scale error + heading random walk (EKF+VO measured 0.4 % of path length in Isaac). The truth is never visible to the mapper / explorer. Env: DRIFT=0 for a perfect estimate, SPEEDUP = sim seconds per wall second."""
import os, sys, math, time, numpy as np, rclpy
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../arm")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_world as W, sensors as S
from sensors import cast
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
START = (-2.8, 0.0, 0.0); RATE = 50.0; DRIFT = float(os.environ.get("DRIFT", "1")); SPEEDUP = float(os.environ.get("SPEEDUP", "1.0")); DRIFT_SC = float(os.environ.get("DRIFT_SC", "1.01")); DRIFT_BIAS = float(os.environ.get("DRIFT_BIAS", "0.0004"))
class Sim(Node):
    def __init__(s):
        super().__init__("world_sim"); s.x, s.y, s.psi = START; s.ex = s.ey = s.epsi = 0.0; s.t = 0.0; s.vx = s.wz = 0.0; s.last_cmd = -1e9; s.rng = np.random.default_rng(1)
        s.shapes = W.world_shapes(); s.zd = {n: S.zone_dirs(n) for n in S.TOF}; s.bias = 0.0
        s.pc = s.create_publisher(Clock, "/clock", 10); s.po = s.create_publisher(Odometry, "/odometry/ekf_raw", 10); s.pg = s.create_publisher(Odometry, "/odom_gt", 10)
        s.pt = {n: s.create_publisher(Image, f"/{n}/range", 10) for n in S.TOF}; s.create_subscription(Twist, "/cmd_vel", s.cmd, 10); s.create_timer(1 / RATE / SPEEDUP, s.tick); s.n = 0
    def cmd(s, m): s.vx, s.wz = m.linear.x, m.angular.z; s.last_cmd = s.t
    def tof(s, name, t):
        pos, f, d = S.TOF[name]; pos = np.array(pos); c, sn = math.cos(s.psi), math.sin(s.psi); Rb = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]]); o = Rb @ pos + np.array([s.x, s.y, S.BASE_Z])
        V = s.zd[name]; D = (Rb @ V.T).T; n = np.linalg.norm(D, axis=1); tt = cast(o, D / n[:, None], [sh for sh in s.shapes if np.linalg.norm(sh[1] - o) < S.TOF_RANGE * 1.6 + np.linalg.norm(sh[3])])
        depth = np.where(np.isfinite(tt), tt / n, 0.0)               # distance along the sensor axis (= V has unit component along the axis)
        b = S.postprocess(depth, s.rng).reshape(8, 8); m = Image(); m.header.stamp = t; m.header.frame_id = f"{name}_link"; m.height = m.width = 8; m.encoding = "32FC1"; m.step = 32; m.data = b.tobytes(); s.pt[name].publish(m)
    def tick(s):
        dt = 1 / RATE; vx, wz = (s.vx, s.wz) if s.t - s.last_cmd < 0.5 else (0.0, 0.0)
        s.x += vx * math.cos(s.psi) * dt; s.y += vx * math.sin(s.psi) * dt; s.psi += wz * dt; s.t += dt; s.n += 1
        if DRIFT: s.bias += s.rng.normal(0, DRIFT_BIAS) * math.sqrt(dt) * (abs(vx) > 0)
        sc = DRIFT_SC if DRIFT else 1.0; s.epsi += wz * dt + s.bias * 0; s.ex += sc * vx * math.cos(s.epsi + s.bias) * dt; s.ey += sc * vx * math.sin(s.epsi + s.bias) * dt
        c = Clock(); c.clock.sec = int(s.t); c.clock.nanosec = int((s.t % 1) * 1e9); s.pc.publish(c)
        for pub, frame, px, py, ps in ((s.po, "odom", s.ex, s.ey, s.epsi + s.bias), (s.pg, "world", s.x, s.y, s.psi)):
            o = Odometry(); o.header.stamp = c.clock; o.header.frame_id = frame; o.child_frame_id = "base_link"; o.pose.pose.position.x, o.pose.pose.position.y = px, py
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(ps / 2), math.cos(ps / 2); o.twist.twist.linear.x, o.twist.twist.angular.z = vx, wz; pub.publish(o)
        if s.n % 10 == 0:          # 5 Hz ToF
            for name in S.TOF: s.tof(name, c.clock)
rclpy.init(); rclpy.spin(Sim())

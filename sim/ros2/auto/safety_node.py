"""Reactive stop, independent of the map and of the position estimate: Nav2 publishes to /cmd_vel_nav, this node forwards it to /cmd_vel unless the centre forward ToF reports an obstacle straight ahead inside the body's width and closer than STOP_M (6 cm; the sensor reports every 0.2 s = 4 cm of travel, so the worst-case clearance is about 2 cm) from the front plate: then forward speed is set to 0 (turning is still allowed).
Protects against a wrong pose estimate or a wrong map; the mission sees the lane/goal fail and carries on."""
import math, os, sys, numpy as np, rclpy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sensors as S
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
STOP_M = float(os.environ.get("STOP_M", "0.06")); HALF_W = S.ROBOT_HALF[1] + 0.02
class Safety(Node):
    def __init__(s):
        super().__init__("safety"); s.zv = {n: (S.zone_dirs(n), np.array(S.TOF[n][0])) for n in ("front_tof", "front_left_tof", "front_right_tof")}; s.t_block = -1e9; s.stops = 0
        s.pub = s.create_publisher(Twist, "/cmd_vel", 10); s.create_subscription(Twist, "/cmd_vel_nav", s.on_cmd, 10); [s.create_subscription(Image, f"/{n}/range", lambda m, n=n: s.on_tof(n, m), 10) for n in s.zv]
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def on_tof(s, name, m):
        """all three forward ToF (centre, +-40 deg): a return counts if its point, in the base frame, lies in the strip the body is about to sweep: from the front plate (x = 0.30) to STOP_M ahead of it, across the body width, above the floor"""
        d = np.frombuffer(m.data, np.float32).reshape(64); V, pos = s.zv[name]; v = d > 0.02
        if not v.any(): return
        P = pos[None] + d[:, None] * V; ok = v & (P[:, 0] > S.ROBOT_HALF[0] - 0.02) & (P[:, 0] < S.ROBOT_HALF[0] + STOP_M) & (np.abs(P[:, 1]) < HALF_W) & (P[:, 2] > S.Z_FLOOR + 0.015)
        if ok.any(): s.t_block = s.now()
    def on_cmd(s, m):
        o = Twist(); o.linear.x, o.angular.z = m.linear.x, m.angular.z
        if o.linear.x > 0 and s.now() - s.t_block < 0.6:
            o.linear.x = 0.0; s.stops += 1
            if s.stops % 20 == 1: s.get_logger().info("obstacle ahead: forward motion blocked")
        s.pub.publish(o)
rclpy.init(); rclpy.spin(Safety())

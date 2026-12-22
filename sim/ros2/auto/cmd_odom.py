"""Open-loop speed 'odometry' for a robot WITHOUT wheel encoders: the commanded velocity (/cmd_vel), scaled by a calibration factor that is not exactly right (motors never deliver the commanded speed: CAL = 0.97 here),
published as a twist with a large variance so that the EKF trusts visual odometry about 15 times more and only falls back on this where VO has nothing (turns, featureless floor)."""
import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
CAL = 0.97
class N(Node):
    def __init__(s):
        super().__init__("cmd_odom"); s.cmd = (0.0, 0.0); s.t_cmd = -1e9; s.t = 0.0; s.p = s.create_publisher(Odometry, "/cmd_odom", 10)
        s.create_subscription(Twist, "/cmd_vel", s.on_cmd, 10); s.create_subscription(Clock, "/clock", s.on_clock, 10)
    def on_cmd(s, m): s.cmd = (m.linear.x, m.angular.z); s.t_cmd = s.t
    def on_clock(s, m):
        s.t = m.clock.sec + m.clock.nanosec * 1e-9; vx, wz = s.cmd if s.t - s.t_cmd < 0.5 else (0.0, 0.0)
        o = Odometry(); o.header.stamp = m.clock; o.header.frame_id = "odom"; o.child_frame_id = "base_link"; o.twist.twist.linear.x = CAL * vx; o.twist.twist.angular.z = wz
        o.pose.covariance = [0.0] * 36; o.twist.covariance = [0.0] * 36
        for k, v in ((0, 0.03), (7, 0.03), (14, 1e3), (21, 1e3), (28, 1e3), (35, 0.05)): o.twist.covariance[k] = v
        s.p.publish(o)
rclpy.init(); rclpy.spin(N())

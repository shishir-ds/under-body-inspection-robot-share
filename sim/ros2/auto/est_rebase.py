"""Pose estimator output stage: /odometry/ekf_raw (EKF + visual odometry, starts at the robot's start pose) -> /odometry/filtered_vo with
 1. the start pose as origin (0, 0), as the robot itself sees it (it does not know the world frame), and
 2. the map-based drift corrections from mapper_node (/pose_correction = [x, y, dyaw, dx, dy]: rotate about (x, y) then shift), accumulated as a 2-D transform applied to the raw estimate."""
import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
class R(Node):
    def __init__(s):
        super().__init__("est_rebase"); s.o = None; s.th = 0.0; s.t = (0.0, 0.0); s.p = s.create_publisher(Odometry, "/odometry/filtered_vo", 20)
        s.create_subscription(Odometry, "/odometry/ekf_raw", s.cb, 20); s.create_subscription(Float64MultiArray, "/pose_correction", s.corr, 20)
    def corr(s, m):
        cx, cy, dth, dx, dy = m.data; c, sn = math.cos(dth), math.sin(dth); tx, ty = s.t
        s.t = (c * (tx - cx) - sn * (ty - cy) + cx + dx, sn * (tx - cx) + c * (ty - cy) + cy + dy); s.th += dth
    def cb(s, m):
        if s.o is None: s.o = (m.pose.pose.position.x, m.pose.pose.position.y)
        x, y = m.pose.pose.position.x - s.o[0], m.pose.pose.position.y - s.o[1]; q = m.pose.pose.orientation; yaw = 2 * math.atan2(q.z, q.w)
        c, sn = math.cos(s.th), math.sin(s.th); m.pose.pose.position.x = c * x - sn * y + s.t[0]; m.pose.pose.position.y = sn * x + c * y + s.t[1]
        yy = yaw + s.th; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yy / 2), math.cos(yy / 2); s.p.publish(m)
rclpy.init(); rclpy.spin(R())

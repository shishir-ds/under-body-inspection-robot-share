"""Stand-in for Isaac Sim when tuning Nav2 on a Mac: integrates /cmd_vel (kinematic, like the sim) and publishes /clock, /odometry/filtered_vo (odom frame, starts at 0,0,0) and /odom_gt (world frame)."""
import math, time, rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
START = (-2.8, 0.0, 0.0); RATE = 50.0
class F(Node):
    def __init__(s):
        super().__init__("fake_robot"); s.x = s.y = s.psi = 0.0; s.vx = s.wz = 0.0; s.t = 0.0; s.last_cmd = -1e9
        s.pc = s.create_publisher(Clock, "/clock", 10); s.po = s.create_publisher(Odometry, "/odometry/filtered_vo", 10); s.pg = s.create_publisher(Odometry, "/odom_gt", 10)
        s.create_subscription(Twist, "/cmd_vel", s.cmd, 10); s.create_timer(1 / RATE, s.tick)
    def cmd(s, m): s.vx, s.wz = m.linear.x, m.angular.z; s.last_cmd = time.time()
    def tick(s):
        dt = 1 / RATE; vx, wz = (s.vx, s.wz) if time.time() - s.last_cmd < 0.5 else (0.0, 0.0)
        s.x += vx * math.cos(s.psi) * dt; s.y += vx * math.sin(s.psi) * dt; s.psi += wz * dt; s.t += dt
        c = Clock(); c.clock.sec = int(s.t); c.clock.nanosec = int((s.t % 1) * 1e9); s.pc.publish(c)
        for pub, frame, ox, oy in ((s.po, "odom", 0.0, 0.0), (s.pg, "world", START[0], START[1])):
            o = Odometry(); o.header.stamp = c.clock; o.header.frame_id = frame; o.child_frame_id = "base_link"; o.pose.pose.position.x = s.x + ox; o.pose.pose.position.y = s.y + oy
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(s.psi / 2), math.cos(s.psi / 2); o.twist.twist.linear.x, o.twist.twist.angular.z = vx, wz; pub.publish(o)
rclpy.init(); rclpy.spin(F())

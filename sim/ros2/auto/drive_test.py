"""Open-loop drive for testing the mapper: python3 drive_test.py VX SECONDS [WZ]  (publishes /cmd_vel at 20 Hz of sim time)"""
import sys, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
vx = float(sys.argv[1]); T = float(sys.argv[2]); wz = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
rclpy.init(); n = Node("drive_test"); p = n.create_publisher(Twist, "/cmd_vel", 10); st = {"t": None, "t0": None}
def clk(m): st["t"] = m.clock.sec + m.clock.nanosec * 1e-9; st["t0"] = st["t0"] if st["t0"] is not None else st["t"]
n.create_subscription(Clock, "/clock", clk, 10); last = -1
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.05)
    if st["t"] is None: continue
    if st["t"] - st["t0"] > T: break
    if st["t"] - last > 0.05: last = st["t"]; m = Twist(); m.linear.x = vx; m.angular.z = wz; p.publish(m)
p.publish(Twist()); print("drive done")

"""TF for Nav2: odom -> base_link from the EKF odometry (/odometry/filtered_vo), plus a static map -> odom that places the odom origin at the robot's start pose in the map (-2.8, 0)."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import os
START = (float(os.environ.get("MAP_X", "-2.8")), float(os.environ.get("MAP_Y", "0.0")))      # map -> odom: -2.8, 0 for the hand-made world-frame floor map; 0, 0 when the map is built by the robot itself (map = odom)
class R(Node):
    def __init__(s):
        super().__init__("odom_tf_relay"); s.br = TransformBroadcaster(s); s.sb = StaticTransformBroadcaster(s)
        m = TransformStamped(); m.header.frame_id = "map"; m.child_frame_id = "odom"; m.transform.translation.x, m.transform.translation.y = START; m.transform.rotation.w = 1.0; s.sb.sendTransform(m)
        s.create_subscription(Odometry, "/odometry/filtered_vo", s.cb, 20)
    def cb(s, o):
        t = TransformStamped(); t.header.stamp = o.header.stamp; t.header.frame_id = "odom"; t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = o.pose.pose.position.x, o.pose.pose.position.y, 0.0; t.transform.rotation = o.pose.pose.orientation; s.br.sendTransform(t)
rclpy.init(); rclpy.spin(R())

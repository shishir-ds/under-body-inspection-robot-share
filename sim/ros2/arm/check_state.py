"""Ask move_group whether a joint state is valid and which link pairs touch: python3 check_state.py q1 .. q5"""
import sys, rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetStateValidity
ARM = ["yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "head_tilt_joint"]
rclpy.init(); n = Node("chk"); c = n.create_client(GetStateValidity, "/check_state_validity"); c.wait_for_service(timeout_sec=20)
r = GetStateValidity.Request(); r.group_name = "arm"; r.robot_state.joint_state.name = ARM; r.robot_state.joint_state.position = [float(v) for v in sys.argv[1:6]]
f = c.call_async(r); rclpy.spin_until_future_complete(n, f); o = f.result(); print("valid", o.valid, [(x.contact_body_1, x.contact_body_2) for x in o.contacts])

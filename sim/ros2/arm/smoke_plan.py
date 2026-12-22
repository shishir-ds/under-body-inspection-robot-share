"""Smoke test: ask move_group for a collision-checked joint-space plan from `travel` to a goal and print the result. Usage: python3 smoke_plan.py [q1..q6 goal, default = ready]"""
import sys, time, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint, PlanningOptions
from moveit_msgs.action import MoveGroup
ARM = ["yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "head_tilt_joint"]
rclpy.init(); n = Node("smoke"); ac = ActionClient(n, MoveGroup, "/move_action"); assert ac.wait_for_server(timeout_sec=30), "no move_group"
goal = [float(v) for v in sys.argv[1:6]] if len(sys.argv) >= 6 else [0, 0.5, 0.3, 0.08, 0]
g = MoveGroup.Goal(); r = g.request; r.group_name = "arm"; r.num_planning_attempts = 3; r.allowed_planning_time = 5.0; r.max_velocity_scaling_factor = 0.5; r.max_acceleration_scaling_factor = 0.5
r.start_state.joint_state.name = ARM; r.start_state.joint_state.position = [0.0] * 5; r.start_state.is_diff = False
c = Constraints()
for j, v in zip(ARM, goal): c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v), tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
r.goal_constraints = [c]; g.planning_options.plan_only = True
f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f); h = f.result(); rf = h.get_result_async(); rclpy.spin_until_future_complete(n, rf); res = rf.result().result
print("error_code", res.error_code.val, "(1 = success)", "points", len(res.planned_trajectory.joint_trajectory.points), "planning_time %.3f" % res.planning_time)

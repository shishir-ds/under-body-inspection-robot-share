"""Builds the move_group parameter file from ./config (run inside the MoveIt container): python3 make_params.py OUT.yaml"""
import sys, os, yaml
C = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config"); rd = lambda f: open(f"{C}/{f}").read(); ly = lambda f: yaml.safe_load(open(f"{C}/{f}"))
P = {"robot_description": rd("crawler_v5.urdf"), "robot_description_semantic": rd("crawler_v5.srdf"), "robot_description_kinematics": ly("kinematics.yaml"), "robot_description_planning": ly("joint_limits.yaml"),
     "planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl", "ompl": ly("ompl_planning.yaml"),
     "allow_trajectory_execution": False, "moveit_manage_controllers": False, "publish_planning_scene": True, "publish_robot_description_semantic": True,
     "planning_scene_monitor_options": {"publish_planning_scene": True, "publish_geometry_updates": True, "publish_state_updates": True, "publish_transforms_updates": True},
     "use_sim_time": False}
yaml.safe_dump({"move_group": {"ros__parameters": P}}, open(sys.argv[1], "w"))

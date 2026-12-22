"""Writes nav2_params.yaml: the default nav2_bringup parameters patched for this robot (0.60 x 0.38 m skid-steer base, 0.25 m/s, static floor map + inflation, sim time, EKF odometry topic).
Run inside the ROS container: python3 make_nav_params.py OUT.yaml MAP_YAML_PATH"""
import sys, os, yaml, copy
LIVE = bool(os.environ.get("LIVE"))      # LIVE=1: no map file, the global costmap follows /map published by auto/mapper_node.py (unknown cells stay unknown)
src = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"; P = yaml.safe_load(open(src)); out, mapyaml = sys.argv[1], sys.argv[2]
FOOT_LIVE = "[[0.33, 0.22], [0.33, -0.22], [-0.33, -0.22], [-0.33, 0.22]]"
FOOT = "[[0.3, 0.19], [0.3, -0.19], [-0.3, -0.19], [-0.3, 0.19]]"; ODOM = "/odometry/filtered_vo"
for name, blk in P.items():
    if isinstance(blk, dict) and "ros__parameters" in blk: blk["ros__parameters"]["use_sim_time"] = True
bt = P["bt_navigator"]["ros__parameters"]; bt.update(global_frame="map", robot_base_frame="base_link", odom_topic=ODOM)
cs = P["controller_server"]["ros__parameters"]; cs["odom_topic"] = ODOM; cs["controller_frequency"] = 20.0; cs["min_x_velocity_threshold"] = 0.001; cs["min_theta_velocity_threshold"] = 0.001
cs["FollowPath"] = {"plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController", "desired_linear_vel": 0.20, "lookahead_dist": 0.30, "min_lookahead_dist": 0.15, "max_lookahead_dist": 0.45, "use_velocity_scaled_lookahead_dist": False, "transform_tolerance": 0.3, "use_rotate_to_heading": True, "rotate_to_heading_angular_vel": 0.5, "rotate_to_heading_min_angle": 0.6, "allow_reversing": False, "max_angular_accel": 1.0, "use_collision_detection": False, "use_cost_regulated_linear_velocity_scaling": False, "use_regulated_linear_velocity_scaling": False, "approach_velocity_scaling_dist": 0.3, "min_approach_linear_velocity": 0.05}
if "progress_checker" in cs: cs["progress_checker"].update(required_movement_radius=0.05, movement_time_allowance=30.0)   # lane-end U-turns move the base < 0.5 m for several seconds
for k in ("general_goal_checker",):
    if k in cs: cs[k].update(xy_goal_tolerance=0.10, yaw_goal_tolerance=0.2, stateful=True)
for cm, frame, rolling in (("local_costmap", "odom", True), ("global_costmap", "map", False)):
    c = P[cm][cm]["ros__parameters"]; c.update(global_frame=frame, robot_base_frame="base_link", resolution=0.05)
    c.update(footprint=FOOT_LIVE if LIVE else FOOT); c.pop("robot_radius", None)        # LIVE: the real body 0.60 x 0.38 m + 3 cm padding; height is handled by the mapper (a cell is passable only if the whole height band is free)
    if rolling: c.update(rolling_window=True, width=3, height=3, plugins=["static_layer", "inflation_layer"] if LIVE else ["inflation_layer"], track_unknown_space=LIVE)
    else: c.update(plugins=["static_layer", "inflation_layer"], track_unknown_space=LIVE)
    c["inflation_layer"] = {"plugin": "nav2_costmap_2d::InflationLayer", "cost_scaling_factor": 3.0, "inflation_radius": 0.60 if LIVE else 0.25}
    if LIVE or not rolling: c["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_subscribe_transient_local": True}
if not LIVE: P.setdefault("map_server", {"ros__parameters": {}})["ros__parameters"].update(yaml_filename=mapyaml, use_sim_time=True)
P["behavior_server"]["ros__parameters"].update(local_frame="odom", global_frame="odom", robot_base_frame="base_link")
if LIVE:
    P["planner_server"]["ros__parameters"]["GridBased"].update(allow_unknown=False); fp = P["controller_server"]["ros__parameters"]["FollowPath"]; fp.update(use_collision_detection=False)      # off: with a polygon footprint Nav2 checks the footprint against its inscribed zone (0.22 m around obstacles), i.e. it wants 0.44 m from the centre line; the mission only sends goals and lanes where the whole body (+4 cm) is inside known-passable cells, and the planner keeps 0.22 m clear
yaml.safe_dump(P, open(out, "w")); print("wrote", out)

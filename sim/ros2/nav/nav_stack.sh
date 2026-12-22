#!/bin/bash
# Starts the Nav2 stack (map server, planner, controller, behaviours, BT navigator, lifecycle manager) and the TF relay. Runs inside a ROS 2 Jazzy container with the nav/ folder mounted at /nav.
# Needs /clock and /odometry/filtered_vo from somewhere (the Isaac scene + EKF, or nav/fake_robot.py). Logs in /tmp/nav_*.log.
source /opt/ros/jazzy/setup.bash
python3 /nav/make_nav_params.py /tmp/nav2_params.yaml /nav/map.yaml
P="--ros-args --params-file /tmp/nav2_params.yaml"; REMAP=""; [ -n "$SAFETY" ] && REMAP="-r cmd_vel:=cmd_vel_nav"       # SAFETY=1: Nav2 commands go through auto/safety_node.py (reactive stop)
python3 /nav/odom_tf_relay.py --ros-args -p use_sim_time:=true > /tmp/nav_relay.log 2>&1 &
[ -z "$LIVE" ] && ros2 run nav2_map_server map_server $P > /tmp/nav_map.log 2>&1 &
ros2 run nav2_controller controller_server $P $REMAP > /tmp/nav_controller.log 2>&1 &
ros2 run nav2_planner planner_server $P > /tmp/nav_planner.log 2>&1 &
ros2 run nav2_behaviors behavior_server $P $REMAP > /tmp/nav_behaviors.log 2>&1 &
ros2 run nav2_bt_navigator bt_navigator $P > /tmp/nav_bt.log 2>&1 &
NODES="'map_server','planner_server','controller_server','behavior_server','bt_navigator'"; [ -n "$LIVE" ] && NODES="'planner_server','controller_server','behavior_server','bt_navigator'"
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p use_sim_time:=true -p autostart:=true -p bond_timeout:=0.0 -p node_names:="[$NODES]" > /tmp/nav_lifecycle.log 2>&1 &
wait

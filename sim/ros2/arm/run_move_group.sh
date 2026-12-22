#!/bin/bash
# Inside the MoveIt container (repo mounted at /repo): starts move_group (planning only) with the crawler_v5 config.
source /opt/ros/jazzy/setup.bash
python3 /repo/sim/ros2/arm/make_params.py /tmp/mg.yaml && exec ros2 run moveit_ros_move_group move_group --ros-args --params-file /tmp/mg.yaml

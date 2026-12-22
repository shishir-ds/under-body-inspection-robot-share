#!/bin/bash
# Runs ON the VM (l4-train) from ~/loc_remote.sh: scene + ROS 2 container + EKF + eval. Needs sim/ros2/ copied to ~/robot/sim/ros2. Result: ~/loc/loc_result.json, DONE marker. Do not pkill -f this name from ssh (it matches itself).
cd ~/robot; mkdir -p ~/loc; rm -f ~/loc/DONE ~/loc/loc_* ~/loc/map_*; exec > ~/loc/run.log 2>&1
sudo ldconfig; export OUT_HOST=$HOME/ros_out GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'; D=sim/container/dev_container.sh; chmod +x $D
cp ~/robot/sim/ros2/localisation/* ~/robot/sim/ros2/vo/vo_node.py ~/robot/sim/ros2/mapping/map_node.py ~/loc/; cp ~/ros_out/fastdds_udp.xml ~/loc/
$D start >/dev/null
$D run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5 > ~/loc/usd.log 2>&1; grep -E 'patched|rigid bodies' ~/loc/usd.log
docker rm -f rosx >/dev/null 2>&1
docker run -d --name rosx --network host -v ~/loc:/out -e FASTRTPS_DEFAULT_PROFILES_FILE=/out/fastdds_udp.xml -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros:jazzy-ros-base sleep 1500 >/dev/null
docker exec rosx bash -c 'for i in 1 2 3; do apt-get update -qq && break; sleep 10; done; apt-get install -y -qq ros-jazzy-robot-localization python3-opencv python3-scipy' > ~/loc/apt.log 2>&1; tail -2 ~/loc/apt.log
$D run sim/ros2/scene_ros2.py -e DURATION=32 -e ARM_DEMO=1 -e LED_INTENSITY=${LED_INTENSITY:-20000} -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib > ~/loc/scene.log 2>&1 &
until grep -a -q "^\[bridge\] running" ~/loc/scene.log 2>/dev/null; do sleep 3; done
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link > /out/tf.log 2>&1'
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 run robot_localization ekf_node --ros-args --params-file /out/ekf.yaml > /out/ekf.log 2>&1'
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_vo -r odometry/filtered:=/odometry/filtered_vo --params-file /out/ekf_vo.yaml > /out/ekf_vo.log 2>&1'
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; python3 /out/vo_node.py > /out/vo.log 2>&1'
cp ~/ros_out/scene_shapes.json ~/loc/; docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; python3 /out/map_node.py 29 > /out/map.log 2>&1'
sleep 3; docker exec rosx bash -c 'source /opt/ros/jazzy/setup.bash; python3 /out/eval_loc.py 17' > ~/loc/eval.log 2>&1
for i in $(seq 1 60); do test -f ~/loc/map_result.json && break; sleep 5; done
wait; touch ~/loc/DONE

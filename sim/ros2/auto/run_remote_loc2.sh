#!/bin/bash
# Runs ON the VM: short localisation A/B (see eval_loc2.py). Result ~/loc2/loc2_result.json, DONE marker.
cd ~/robot; mkdir -p ~/loc2; rm -rf ~/loc2/*; exec > ~/loc2/run.log 2>&1
sudo ldconfig; export OUT_HOST=$HOME/ros_out GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'; D=sim/container/dev_container.sh; chmod +x $D
cp ~/ros_out/fastdds_udp.xml ~/loc2/; $D start >/dev/null
$D run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5 > ~/loc2/usd.log 2>&1
docker rm -f rosx >/dev/null 2>&1
docker run -d --name rosx --network host -v ~/loc2:/out -v ~/robot/sim/ros2:/ros2 -e FASTRTPS_DEFAULT_PROFILES_FILE=/out/fastdds_udp.xml -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros:jazzy-ros-base sleep 3000 >/dev/null
docker exec rosx bash -c 'for i in 1 2 3; do apt-get update -qq && apt-get install -y -qq ros-jazzy-robot-localization python3-opencv python3-scipy python3-numpy && break; sleep 10; done' > ~/loc2/apt.log 2>&1
$D run sim/ros2/scene_ros2.py -e LED_INTENSITY=20000 -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib > ~/loc2/scene.log 2>&1 &
until grep -a -q "^\[bridge\] running" ~/loc2/scene.log 2>/dev/null; do sleep 3; done
X='source /opt/ros/jazzy/setup.bash'
docker exec -d rosx bash -c "$X; ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link > /out/tf.log 2>&1"
docker exec -d rosx bash -c "$X; ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_vo -r odometry/filtered:=/odometry/filtered_vo --params-file /ros2/localisation/ekf_vo.yaml > /out/ekfA.log 2>&1"
sed "s/^ekf_vo:/ekf_b:/" ~/robot/sim/ros2/localisation/ekf_vo_nowheel.yaml > ~/loc2/ekfB.yaml
docker exec -d rosx bash -c "$X; ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_b -r odometry/filtered:=/odometry/ekf_raw --params-file /out/ekfB.yaml > /out/ekfB.log 2>&1"
docker exec -d rosx bash -c "$X; python3 /ros2/auto/cmd_odom.py > /out/cmd_odom.log 2>&1"
docker exec -d rosx bash -c "$X; python3 /ros2/vo/vo_node.py > /out/vo.log 2>&1"
sleep 5
docker exec rosx bash -c "$X; python3 /ros2/auto/eval_loc2.py /out" > ~/loc2/eval.log 2>&1
pkill -f scene_ros2.py; docker stop rosx >/dev/null 2>&1; touch ~/loc2/DONE

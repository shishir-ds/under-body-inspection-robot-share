#!/bin/bash
# Runs ON the VM (l4-train): Isaac scene + EKF(+VO) + Nav2 + lawnmower sweep. Needs sim/ros2/ copied to ~/robot/sim/ros2. Result: ~/nav/sweep_result.json, sweep_path.csv, DONE marker, log ~/nav/run.log.
cd ~/robot; mkdir -p ~/nav; rm -f ~/nav/DONE ~/nav/sweep_*; exec > ~/nav/run.log 2>&1
sudo ldconfig; export OUT_HOST=$HOME/ros_out GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'; D=sim/container/dev_container.sh; chmod +x $D
cp ~/robot/sim/ros2/localisation/ekf_vo.yaml ~/robot/sim/ros2/vo/vo_node.py ~/nav/; cp ~/ros_out/fastdds_udp.xml ~/nav/
$D start >/dev/null
$D run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5 > ~/nav/usd.log 2>&1; grep -E 'patched|rigid bodies' ~/nav/usd.log
docker rm -f rosx >/dev/null 2>&1
docker run -d --name rosx --network host -v ~/nav:/out -v ~/robot/sim/ros2/nav:/nav -e FASTRTPS_DEFAULT_PROFILES_FILE=/out/fastdds_udp.xml -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros:jazzy-ros-base sleep 2400 >/dev/null
docker exec rosx bash -c 'for i in 1 2 3 4; do apt-get update -qq && apt-get install -y -qq ros-jazzy-robot-localization ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander python3-opencv python3-scipy python3-pil python3-numpy python3-yaml && break; sleep 15; done' > ~/nav/apt.log 2>&1; tail -2 ~/nav/apt.log
$D run sim/ros2/scene_ros2.py -e DURATION=${DURATION:-230} -e LED_INTENSITY=${LED_INTENSITY:-20000} -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib > ~/nav/scene.log 2>&1 &
until grep -a -q "^\[bridge\] running" ~/nav/scene.log 2>/dev/null; do sleep 3; done
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link > /out/tf.log 2>&1'
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_vo -r odometry/filtered:=/odometry/filtered_vo --params-file /out/ekf_vo.yaml > /out/ekf_vo.log 2>&1'
docker exec -d rosx bash -c 'source /opt/ros/jazzy/setup.bash; python3 /out/vo_node.py > /out/vo.log 2>&1'
docker exec -d rosx bash -c '/nav/nav_stack.sh > /out/stack.log 2>&1'
sleep 30
docker exec rosx bash -c 'source /opt/ros/jazzy/setup.bash; python3 /nav/sweep.py /out /nav/map.pgm --ros-args -p use_sim_time:=true' > ~/nav/sweep.log 2>&1
docker exec rosx bash -c 'for f in /tmp/nav_*.log; do echo "=== $f"; tail -25 $f; done' > ~/nav/nav_logs_tail.txt 2>&1
pkill -f scene_ros2.py; docker stop rosx >/dev/null 2>&1
touch ~/nav/DONE

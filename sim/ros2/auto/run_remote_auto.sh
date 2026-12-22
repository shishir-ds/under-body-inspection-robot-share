#!/bin/bash
# Runs ON the VM (l4-train): Isaac scene (with the 5 ToF) + EKF + VO + re-origin + mapper + Nav2 (live map) + autonomous mission. Needs sim/ros2/ copied to ~/robot/sim/ros2.
# Result in ~/auto: mission_result.json, mission_path.csv, map_layers.npz, snap/, vid_frames/, logs, DONE marker.
cd ~/robot; mkdir -p ~/auto; rm -rf ~/auto/* ~/ros_out/vid_frames; exec > ~/auto/run.log 2>&1
sudo ldconfig; export OUT_HOST=$HOME/ros_out GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'; D=sim/container/dev_container.sh; chmod +x $D
cp ~/ros_out/fastdds_udp.xml ~/auto/
$D start >/dev/null
$D run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5 > ~/auto/usd.log 2>&1; grep -E 'patched|rigid bodies' ~/auto/usd.log
docker rm -f rosx >/dev/null 2>&1
docker run -d --name rosx --network host -v ~/auto:/out -v ~/robot/sim/ros2:/ros2 -v ~/robot/sim/ros2/nav:/nav -e FASTRTPS_DEFAULT_PROFILES_FILE=/out/fastdds_udp.xml -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros:jazzy-ros-base sleep 14000 >/dev/null
docker exec rosx bash -c 'for i in 1 2 3 4; do apt-get update -qq && apt-get install -y -qq ros-jazzy-robot-localization ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander python3-opencv python3-scipy python3-pil python3-numpy python3-yaml && break; sleep 15; done' > ~/auto/apt.log 2>&1; tail -2 ~/auto/apt.log
$D run sim/ros2/scene_ros2.py -e VIDF=${VIDF:-0.6} -e LED_INTENSITY=20000 -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib > ~/auto/scene.log 2>&1 &
until grep -a -q "^\[bridge\] running" ~/auto/scene.log 2>/dev/null; do sleep 3; done
X='source /opt/ros/jazzy/setup.bash'
docker exec -d rosx bash -c "$X; ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link > /out/tf.log 2>&1"
docker exec -d rosx bash -c "$X; ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_vo -r odometry/filtered:=/odometry/ekf_raw --params-file /ros2/localisation/ekf_vo_nowheel.yaml > /out/ekf_vo.log 2>&1"
docker exec -d rosx bash -c "$X; python3 /ros2/auto/cmd_odom.py > /out/cmd_odom.log 2>&1"
docker exec -d rosx bash -c "$X; python3 /ros2/vo/vo_node.py > /out/vo.log 2>&1"
docker exec -d rosx bash -c "$X; python3 /ros2/auto/est_rebase.py > /out/rebase.log 2>&1"
docker exec -d rosx bash -c "$X; cd /ros2/auto; OUT=/out python3 mapper_node.py > /out/mapper.log 2>&1"
docker exec -d rosx bash -c "$X; cd /ros2/auto; python3 safety_node.py --ros-args -p use_sim_time:=true > /out/safety.log 2>&1"
docker exec -d rosx bash -c "SAFETY=1 LIVE=1 MAP_X=0 MAP_Y=0 /nav/nav_stack.sh > /out/stack.log 2>&1"
sleep 40
docker exec rosx bash -c "$X; cd /ros2/auto; REACH_M=0.15 MAX_EXPLORE=${MAX_EXPLORE:-50} timeout 6000 python3 mission.py /out --ros-args -p use_sim_time:=true" > ~/auto/mission.log 2>&1
docker exec rosx bash -c 'for f in /tmp/nav_*.log; do echo "=== $f"; tail -25 $f; done' > ~/auto/nav_logs_tail.txt 2>&1
sleep 8
pkill -f scene_ros2.py; sleep 3; tar czf ~/auto/vid_frames.tgz -C ~/ros_out vid_frames; docker stop rosx >/dev/null 2>&1
touch ~/auto/DONE

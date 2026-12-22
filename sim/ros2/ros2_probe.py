"""Smallest ROS 2 check: can a script inside Isaac Sim publish a ROS 2 topic? Uses the rclpy that ships inside Isaac (extension isaacsim.ros2.core, Jazzy for Python 3.12).
Run (from the repo root, container started with sim/container/dev_container.sh start):
  sim/container/dev_container.sh run sim/ros2/ros2_probe.py -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib
Then in another container:  ros2 topic echo /isaac_probe --once"""
import sys, time
sys.stdout.reconfigure(line_buffering=True); sys.path.append("/project")
from autovolt.lab import _paths  # noqa: F401
from isaaclab.app import AppLauncher
app = AppLauncher(headless=True, device="cuda:0").app
import omni.kit.app
omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.core", True)
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); node = Node("isaac_probe"); pub = node.create_publisher(String, "/isaac_probe", 10)
for i in range(int(__import__("os").environ.get("PROBE_SECONDS", "40")) * 2):
    pub.publish(String(data=f"hello from Isaac {i}")); rclpy.spin_once(node, timeout_sec=0.0); time.sleep(0.5)
print("[ros2 probe] done", flush=True); app.close()

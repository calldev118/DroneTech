"""Section 30.5: start RD-2's companion nodes together (ROS 2 Python launch file).

NOT RUN on the build server (no ROS 2 here). Run:  ros2 launch rd2_companion rd2_launch.py
The agent is started as an ordinary process; the camera driver is the camera_ros package
(an assumption: use whatever driver fits your camera).
"""
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(cmd=["MicroXRCEAgent", "serial", "--dev", "/dev/ttyAMA0",
                            "-b", "921600"]),
        Node(package="camera_ros", executable="camera_node", name="camera",
             parameters=[{"width": 640, "height": 480}]),
        Node(package="rd2_companion", executable="offboard_node", name="offboard",
             parameters=[{"side_m": 10.0, "alt_m": 5.0}]),
        Node(package="rd2_companion", executable="inspect_action", name="inspect"),
    ])

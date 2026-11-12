"""ros2 launch salbotics_robot_bridge bridge.launch.py [url:=ws://192.168.4.1/ws]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("url", default_value="ws://192.168.4.1/ws"),
        DeclareLaunchArgument("cmd_timeout", default_value="0.5"),
        Node(package="salbotics_robot_bridge", executable="bridge", name="salbotics_robot_bridge", output="screen",
             parameters=[{"url": LaunchConfiguration("url"), "cmd_timeout": LaunchConfiguration("cmd_timeout")}]),
    ])

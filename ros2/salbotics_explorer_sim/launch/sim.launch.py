"""Explorer 6 in Gazebo, driven from ROS 2 (CP-V13).

    ros2 launch salbotics_explorer_sim sim.launch.py            # Gazebo window
    ros2 launch salbotics_explorer_sim sim.launch.py gui:=false # no window (tests)
Then, in a second terminal:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("salbotics_explorer_sim")
    urdf = os.path.join(share, "urdf", "explorer6_gz.urdf")
    world = LaunchConfiguration("world")
    with open(urdf, encoding="utf-8") as f:
        robot_description = f.read()
    sim_time = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "flat.sdf")),
        SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12"),        # WSLg: draw on the GPU (ROS2.md section 2c)
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "SHM"),   # WSL mirrored + firewall blocks DDS's UDP (2c)
        AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",      # the differential bar plugin
                                  os.path.join(os.path.dirname(os.path.dirname(share)), "lib")),
        ExecuteProcess(cmd=["gz", "sim", "-r", world], output="screen", condition=IfCondition(LaunchConfiguration("gui"))),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world], output="screen",
                       condition=UnlessCondition(LaunchConfiguration("gui"))),
        TimerAction(period=3.0, actions=[
            Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-file", urdf, "-name", "explorer6", "-z", "0.003"]),
        ]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}, sim_time]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}, sim_time]),
        Node(package="salbotics_explorer_sim", executable="e6_sim_node", output="screen", parameters=[sim_time]),
    ])

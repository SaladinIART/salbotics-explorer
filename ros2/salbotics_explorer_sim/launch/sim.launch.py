"""Explorer 6 in Gazebo, driven from ROS 2 (CP-V13).

    ros2 launch salbotics_explorer_sim sim.launch.py            # Gazebo window
    ros2 launch salbotics_explorer_sim sim.launch.py gui:=false # no window (tests)
    ros2 launch salbotics_explorer_sim sim.launch.py world:=slope y:=2.0   # CP-V14: flat / rough / slope / kerb
    ros2 launch salbotics_explorer_sim sim.launch.py camera:=true  # CP-13 design study: front camera on
                                                                    # /camera/image_raw (slows the sim about 30 %)
Then, in a second terminal:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
Pick the setup:  ros2 topic pub --once /setup std_msgs/String "data: slope"   (messages on /robot/note)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("salbotics_explorer_sim")
    name = LaunchConfiguration("world")
    # world:= a name (flat, rough, slope, kerb: worlds/<name>.sdf, made by sim/e6_worlds.py) or a path to an .sdf
    world = PythonExpression(["'", name, "' if '", name, "'.endswith('.sdf') else '",
                              PathJoinSubstitution([share, "worlds", name]), ".sdf'"])
    sim_time = {"use_sim_time": True}

    def robot(context):
        # camera:=true spawns explorer6_gz_camera.urdf (CP-13 design study); the default model has no camera
        cam = LaunchConfiguration("camera").perform(context).lower() in ("true", "1", "yes")
        urdf = os.path.join(share, "urdf", "explorer6_gz_camera.urdf" if cam else "explorer6_gz.urdf")
        with open(urdf, encoding="utf-8") as f:
            robot_description = f.read()
        return [
            TimerAction(period=3.0, actions=[
                Node(package="ros_gz_sim", executable="create", output="screen",
                     arguments=["-file", urdf, "-name", "explorer6", "-z", "0.003", "-x", LaunchConfiguration("x"),
                                "-y", LaunchConfiguration("y"), "-Y", LaunchConfiguration("yaw")]),
            ]),
            Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                 parameters=[{"robot_description": robot_description}, sim_time]),
        ]
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="flat"),
        DeclareLaunchArgument("x", default_value="0.0"),            # spawn pose (m, m, rad)
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("camera", default_value="false"),     # CP-13: the design-study front camera
        SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12"),        # WSLg: draw on the GPU (ROS2.md section 2c)
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "SHM"),   # WSL mirrored + firewall blocks DDS's UDP (2c)
        AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",      # the bar and wheel current plugins
                                  os.path.join(os.path.dirname(os.path.dirname(share)), "lib")),
        ExecuteProcess(cmd=["gz", "sim", "-r", world], output="screen", condition=IfCondition(LaunchConfiguration("gui"))),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world], output="screen",
                       condition=UnlessCondition(LaunchConfiguration("gui"))),
        OpaqueFunction(function=robot),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}, sim_time]),
        Node(package="salbotics_explorer_sim", executable="e6_sim_node", output="screen", parameters=[sim_time]),
    ])

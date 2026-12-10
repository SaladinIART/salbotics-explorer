"""CP-14 (design study): the advisory detector. Start the sim first with the camera:

    ros2 launch salbotics_explorer_sim sim.launch.py world:=ai_demo camera:=true
    ros2 launch salbotics_explorer_ai ai.launch.py
    ros2 topic echo /ai/advice

onnxruntime lives in a venv (/root/e6_ai_venv, made with --system-site-packages so rclpy still imports); this file
puts its site-packages on PYTHONPATH. The model is fetched by sim/fetch_ai_model.sh (not kept in git).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    venv_site = "/root/e6_ai_venv/lib/python3.12/site-packages"
    path = venv_site + (":" + os.environ["PYTHONPATH"] if os.environ.get("PYTHONPATH") else "")
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="/root/e6_ws/models/yolox_nano.onnx"),
        DeclareLaunchArgument("score_min", default_value="0.4"),
        Node(package="salbotics_explorer_ai", executable="detector", output="screen",
             additional_env={"PYTHONPATH": path},
             parameters=[{"use_sim_time": True, "model": LaunchConfiguration("model"),
                          "score_min": ParameterValue(LaunchConfiguration("score_min"), value_type=float)}]),
    ])

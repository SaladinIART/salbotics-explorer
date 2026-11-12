# Salbotics robot ROS 2 bridge (CP-P9): ROS 2 Jazzy + the bridge + keyboard teleop, in one container.
#   docker build -t salbotics-ros2 ros2
#   docker run -it --rm --network host salbotics-ros2          (Linux; Windows/macOS: see product/rover/ROS2.md)
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-websocket ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-ros \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY salbotics_robot_bridge src/salbotics_robot_bridge
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install
RUN echo "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash" >> /root/.bashrc
CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && ros2 launch salbotics_robot_bridge bridge.launch.py"]

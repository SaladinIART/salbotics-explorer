cmake_minimum_required(VERSION 3.16)
project(salbotics_explorer_sim)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED)

# The repo root, followed through a workspace symlink (src/salbotics_explorer_sim -> the repo's ros2/ folder).
get_filename_component(PKG_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(REPO "${PKG_REAL}/../.." ABSOLUTE)
set(FIRMWARE_CORE "${REPO}/firmware/lib/rover_core/src")
if(NOT EXISTS "${FIRMWARE_CORE}/rover2.h")
  message(FATAL_ERROR "firmware rover2.h not found at ${FIRMWARE_CORE}")
endif()

add_executable(e6_sim_node src/e6_sim_node.cpp)
target_include_directories(e6_sim_node PRIVATE "${FIRMWARE_CORE}")
ament_target_dependencies(e6_sim_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2_ros)
install(TARGETS e6_sim_node DESTINATION lib/${PROJECT_NAME})

# The differential bar (a Gazebo system plugin); the launch file adds lib/ to GZ_SIM_SYSTEM_PLUGIN_PATH.
add_library(e6_differential_bar SHARED src/differential_bar.cpp)
target_link_libraries(e6_differential_bar gz-sim::gz-sim gz-plugin::register)
add_library(e6_wheel_current SHARED src/wheel_current.cpp)   # CP-V14: wheel amps from the joint torque
target_link_libraries(e6_wheel_current gz-sim::gz-sim gz-plugin::register)
install(TARGETS e6_differential_bar e6_wheel_current LIBRARY DESTINATION lib)
install(PROGRAMS scripts/drive_check.py scripts/guard_check.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch worlds config DESTINATION share/${PROJECT_NAME})
install(FILES "${REPO}/sim/explorer6/explorer6_gz.urdf" "${REPO}/sim/explorer6/explorer6_gz_camera.urdf"
        DESTINATION share/${PROJECT_NAME}/urdf)
ament_package()

cmake_minimum_required(VERSION 3.8)
project(ghost_cv_sim_plugins)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(ghost_cv_robot_plugin SHARED src/robot_plugin.cpp)
target_compile_features(ghost_cv_robot_plugin PRIVATE cxx_std_17)
ament_target_dependencies(ghost_cv_robot_plugin gazebo_dev gazebo_ros rclcpp geometry_msgs std_msgs)

install(TARGETS ghost_cv_robot_plugin LIBRARY DESTINATION lib)
ament_package()

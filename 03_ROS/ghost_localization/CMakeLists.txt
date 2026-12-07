cmake_minimum_required(VERSION 3.8)
project(ghost_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(ghost_estimation REQUIRED)
find_package(ghost_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ghost_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

###############################
### 2D Covariance Publisher ###
###############################
add_executable(covariance_2d_publisher src/covariance_2d_publisher.cpp)
ament_target_dependencies(covariance_2d_publisher
  nav_msgs
  rclcpp
  Eigen3)
target_include_directories(covariance_2d_publisher
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS
  covariance_2d_publisher
  DESTINATION lib/${PROJECT_NAME})

###############################
###### Ghost EKF-PF Node ######
###############################
add_library(ekf_pf_node_lib STATIC
  src/ekf_pf_node.cpp
)
ament_target_dependencies(ekf_pf_node_lib
  rclcpp
  tf2_msgs
  tf2_ros
  sensor_msgs
  visualization_msgs
  nav_msgs
  ghost_msgs
  ghost_estimation
  ghost_util
  Eigen3
)
target_link_libraries(ekf_pf_node_lib
  ghost_estimation::amrl_shared_lib
  ghost_estimation::vector_map
  ghost_estimation::particle_filter
  yaml-cpp
)
target_include_directories(ekf_pf_node_lib
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(ekf_pf_node
  src/ekf_pf_node_main.cpp
)
target_link_libraries(ekf_pf_node ekf_pf_node_lib)
install(TARGETS
ekf_pf_node
  DESTINATION lib/${PROJECT_NAME})

##############################
#### Ghost PF-EKF Node ####
##############################
# add_executable(pf_ekf_node
#   src/pf_ekf_node.cpp
# )
# ament_target_dependencies(pf_ekf_node
#   rclcpp
#   tf2_msgs
#   sensor_msgs
#   visualization_msgs
#   nav_msgs
#   ghost_msgs
#   ghost_estimation
#   ghost_util
#   Eigen3
# )
# target_link_libraries(pf_ekf_node
#   ghost_estimation::amrl_shared_lib
#   ghost_estimation::vector_map
#   ghost_estimation::particle_filter
#   yaml-cpp
# )
# target_include_directories(pf_ekf_node
#   PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   $<INSTALL_INTERFACE:include>)
# install(TARGETS
# pf_ekf_node
#   DESTINATION lib/${PROJECT_NAME})

#################
#### Install ####
#################
install(
  DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  rviz
  maps
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)

#################
#### Testing ####
#################
ament_add_gtest(test_localization_util test/test_localization_util.cpp)
ament_target_dependencies(test_localization_util nav_msgs Eigen3)
target_link_libraries(test_localization_util gtest_main)

# Node tests start on their own ROS_DOMAIN_ID (and pick another free one if a concurrent copy holds
# it, see test/ros_test_isolation.hpp) with localhost-only discovery so they never see other graphs.
ament_add_gtest(test_covariance_2d_publisher test/test_covariance_2d_publisher.cpp
  ENV ROS_DOMAIN_ID=141 ROS_LOCALHOST_ONLY=1)
ament_target_dependencies(test_covariance_2d_publisher nav_msgs rclcpp Eigen3)
target_link_libraries(test_covariance_2d_publisher gtest_main)

ament_add_gtest(test_ekf_pf_node test/test_ekf_pf_node.cpp
  ENV ROS_DOMAIN_ID=142 ROS_LOCALHOST_ONLY=1)
ament_target_dependencies(test_ekf_pf_node
  rclcpp
  tf2_ros
  tf2_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  nav_msgs
  ghost_estimation
  ghost_util
  Eigen3
)
target_link_libraries(test_ekf_pf_node gtest_main ekf_pf_node_lib)
target_compile_definitions(test_ekf_pf_node PRIVATE
  GHOST_LOCALIZATION_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")

ament_package()

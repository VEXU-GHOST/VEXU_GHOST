cmake_minimum_required(VERSION 3.8)
project(ghost_tank)

# Add Global CMake Config for Ghost Packages
set(Ghost_DIR "$ENV{VEXU_HOME}/cmake")
find_package(Ghost CONFIG REQUIRED)

# Adds all our package dependencies to one list
set(DEPENDENCIES
  ament_cmake
  ghost_ros_interfaces
  ghost_util
  ghost_estimation
  ghost_planners
  ghost_motion_planner_core
  geometry_msgs
  sensor_msgs
  nav_msgs
  nav2_msgs
  rclcpp_action
  ghost_msgs
  visualization_msgs
  matplotlib_cpp
  PythonLibs
  pluginlib
  tf2
  Eigen3
  behaviortree_cpp
  behaviortree_ros2
  )

# Iterates through the list and finds the packages!
foreach(pkg ${DEPENDENCIES})
  find_package(${pkg} REQUIRED)
endforeach()

# Tell any packages that depend on us what dependencies we need.
ament_export_dependencies(${DEPENDENCIES})

set(INCLUDE
  include
  ${PYTHON_INCLUDE_DIRS}
)

include_directories(${INCLUDE})

###################
##### Targets #####
###################
add_library(tank_model SHARED src/tank_model.cpp)
target_include_directories(tank_model
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tank_model
  ${DEPENDENCIES}
)
ament_export_libraries(
  tank_model
)
ament_export_targets(tank_model HAS_LIBRARY_TARGET)
install(
  TARGETS tank_model
  EXPORT tank_model
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_library(tank_odom SHARED src/tank_odom.cpp)
target_include_directories(tank_odom
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tank_odom
  ${DEPENDENCIES}
)
ament_export_libraries(
  tank_odom
)
ament_export_targets(tank_odom HAS_LIBRARY_TARGET)
install(
  TARGETS tank_odom
  EXPORT tank_odom
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_library(tank_robot_plugin SHARED src/tank_robot_plugin.cpp)
target_include_directories(tank_robot_plugin
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  target_link_libraries(tank_robot_plugin
    tank_model
    tank_odom
    tank_tree
  )
ament_target_dependencies(tank_robot_plugin
  ${DEPENDENCIES}
)
ament_export_libraries(
  tank_robot_plugin
)
ament_export_targets(tank_robot_plugin HAS_LIBRARY_TARGET)
install(
  TARGETS tank_robot_plugin
  EXPORT tank_robot_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_library(clyde_plugin SHARED src/clyde_plugin.cpp)
target_include_directories(clyde_plugin
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  target_link_libraries(clyde_plugin
    tank_model
    tank_odom
    tank_tree
    tank_robot_plugin
  )
ament_target_dependencies(clyde_plugin
  ${DEPENDENCIES}
)
ament_export_libraries(
  clyde_plugin
)
ament_export_targets(clyde_plugin HAS_LIBRARY_TARGET)
install(
TARGETS clyde_plugin
EXPORT clyde_plugin
LIBRARY DESTINATION lib
ARCHIVE DESTINATION lib
RUNTIME DESTINATION bin
INCLUDES DESTINATION include
)

add_library(blinky_plugin SHARED src/blinky_plugin.cpp)
target_include_directories(blinky_plugin
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  target_link_libraries(blinky_plugin
    tank_model
    tank_odom
    tank_tree
    tank_robot_plugin
  )
ament_target_dependencies(blinky_plugin
  ${DEPENDENCIES}
)
ament_export_libraries(
  blinky_plugin
)
ament_export_targets(blinky_plugin HAS_LIBRARY_TARGET)
install(
TARGETS blinky_plugin
EXPORT blinky_plugin
LIBRARY DESTINATION lib
ARCHIVE DESTINATION lib
RUNTIME DESTINATION bin
INCLUDES DESTINATION include
)

# bt node libraries
set(NODES
  loggingNode
  autoDone
  autonTimer
  biteCmd
  clampCmd
  climbCmd
  sorterCmd
  autoSortCmd
  switcherCmd
  leftBlockerCmd
  rightBlockerCmd
  littleWillCmd
  shutoffNode
  intakeCmd
  isHanging
  goalRushCmd
  setMirrored
  conveyorCmd
  waitCmd
  neutralStakeCmd
  setColorTarget
  goalRushDetected
  goalDetected
  distanceThreshold
  boundaryCheck
  moveVoltage
  turnToPoint
  arcturnToPoint
  moveToPoint
  actuallyMoveToPoint
  moveScissor
  generate_bezier_path
  generate_planner_path
  follow_path_controller_server
  goal_pose_listener
  load_path_from_csv
  adjustSwitcher
  score_pos
  scoreBall
  outtakeBalls
  match_loading
  descorer
  arm_pos
  lift_pos
)

foreach(NODE ${NODES})
  add_library(${NODE} SHARED
    src/bt_nodes/${NODE}.cpp
  )
  target_include_directories(${NODE}
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(${NODE}
    ${DEPENDENCIES}
  )
  target_link_libraries(${NODE}
  )
  ament_export_targets(${NODE} HAS_LIBRARY_TARGET)
  install(
    TARGETS ${NODE}
    EXPORT ${NODE}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
  )
endforeach()

###################
### Follow Path ###
###################

add_library(follow_path SHARED
  src/bt_nodes/follow_path.cpp
)
target_include_directories(follow_path
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(follow_path
  ${DEPENDENCIES}
)
target_link_libraries(follow_path
)
ament_export_targets(follow_path HAS_LIBRARY_TARGET)
install(
  TARGETS follow_path
  EXPORT follow_path
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

set(FOLLOW_PATH_NODES
  follow_path_pure_pursuit
)
foreach(NODE ${FOLLOW_PATH_NODES})
  add_library(${NODE} SHARED
    src/bt_nodes/${NODE}.cpp
  )
  target_include_directories(${NODE}
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(${NODE}
    ${DEPENDENCIES}
  )
  target_link_libraries(${NODE}
    follow_path
    ghost_estimation::amrl_shared_lib
  )
  ament_export_targets(${NODE} HAS_LIBRARY_TARGET)
  install(
    TARGETS ${NODE}
    EXPORT ${NODE}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
  )
endforeach()

# run tree library
add_library(tank_tree SHARED
  src/tank_tree.cpp
)
target_include_directories(tank_tree
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tank_tree
  ${DEPENDENCIES}
)
target_link_libraries(tank_tree
  ${NODES}
  ${FOLLOW_PATH_NODES}
)
ament_export_targets(tank_tree HAS_LIBRARY_TARGET)
install(
  TARGETS tank_tree
  EXPORT tank_tree
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

###################
###### Tests ######
###################
set(TEST_FILES
  test_tank_robot_trajectory
  test_tank_odom
)

foreach(TEST ${TEST_FILES})
  ament_add_gtest(${TEST} test/${TEST}.cpp)
  ament_target_dependencies(${TEST} ${DEPENDENCIES})
  target_link_libraries(${TEST}
    tank_odom
    gtest_main
  )
  target_include_directories(${TEST} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>
  $<INSTALL_INTERFACE:include>)
endforeach()

set(TRAJECTORY_TEST_FILES
  test_trajectory
  test_bezier_curves
)

foreach(TEST ${TRAJECTORY_TEST_FILES})
  ament_add_gtest(${TEST} test/control/${TEST}.cpp)
  ament_target_dependencies(${TEST} ${DEPENDENCIES})
  target_link_libraries(${TEST}
    gtest_main
  )
  target_include_directories(${TEST} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>
  $<INSTALL_INTERFACE:include>)
endforeach()

set(TANK_MODEL_TEST_FILES
  test_tank_model
  test_tank_tree
  bt_nodes/test_bt_command_nodes
  bt_nodes/test_bt_control_nodes
  bt_nodes/test_bt_motion_nodes
  bt_nodes/test_bt_path_nodes
  control/test_tank_pid_controller
)

foreach(TEST_PATH ${TANK_MODEL_TEST_FILES})
  get_filename_component(TEST ${TEST_PATH} NAME)
  ament_add_gtest(${TEST} test/${TEST_PATH}.cpp)
  ament_target_dependencies(${TEST} ${DEPENDENCIES})
  target_link_libraries(${TEST}
    tank_model
    tank_tree
    gtest_main
  )
  target_include_directories(${TEST} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>
  $<INSTALL_INTERFACE:include>)
endforeach()

add_executable(test_path_generators test/control/test_path_generators.cpp)
ament_target_dependencies(test_path_generators
  ${DEPENDENCIES}
  )
  target_link_libraries(test_path_generators
  matplotlib_cpp::matplotlib_cpp
  ${PYTHON_LIBRARIES}
  )
target_include_directories(test_path_generators
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS
  test_path_generators
  DESTINATION lib/${PROJECT_NAME})

add_executable(test_trajectory_viz test/visualization/test_trajectory_viz.cpp)
ament_target_dependencies(test_trajectory_viz
  ${DEPENDENCIES}
  )
target_include_directories(test_trajectory_viz
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS
test_trajectory_viz
  DESTINATION lib/${PROJECT_NAME})

###################
##### Install #####
###################
install(
  DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  urdf
  config
  launch
  DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(ghost_ros_interfaces plugins.xml)

ament_export_include_directories(${INCLUDE})
ament_package()
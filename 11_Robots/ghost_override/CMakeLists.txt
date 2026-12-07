cmake_minimum_required(VERSION 3.8)
project(ghost_override)

# Add Global CMake Config for Ghost Packages
set(Ghost_DIR "$ENV{VEXU_HOME}/cmake")
find_package(Ghost CONFIG REQUIRED)

# Adds all our package dependencies to one list
set(DEPENDENCIES
  ament_cmake
  )

# Iterates through the list and finds the packages!
foreach(pkg ${DEPENDENCIES})
  find_package(${pkg} REQUIRED)
endforeach()

# Tell any packages that depend on us what dependencies we need.
ament_export_dependencies(${DEPENDENCIES})

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME})

#################
#### Testing ####
#################
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ghost_v5_interfaces REQUIRED)
  find_package(ghost_util REQUIRED)
  find_package(yaml-cpp REQUIRED)

  ament_add_gtest(test_hardware_configs test/test_hardware_configs.cpp)
  ament_target_dependencies(test_hardware_configs
    ghost_v5_interfaces
    ghost_util
    yaml-cpp
  )
  target_link_libraries(test_hardware_configs
    gtest_main
  )

  ament_add_pytest_test(test_launch_files test/test_launch_files.py
    TIMEOUT 60
  )
endif()

# This generates the ROS2 package and should always be the last line.
ament_package()

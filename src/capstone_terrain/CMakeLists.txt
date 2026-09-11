cmake_minimum_required(VERSION 3.16)
project(capstone_terrain)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Default to an optimised build. Without this colcon configures with an empty
# CMAKE_BUILD_TYPE, which means NO -O flags at all. Eigen is heavily templated
# and is several times slower unoptimised, so an -O0 build turns a comfortable
# 10 Hz mapper into one that cannot keep up. Override deliberately with
# `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug` when debugging.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  message(STATUS "capstone_terrain: CMAKE_BUILD_TYPE was empty, defaulting to Release")
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

# Pure-CPU algorithm core: no ROS types, so it can be unit tested directly.
add_library(capstone_terrain_core
  src/camera_mount.cpp
  src/depth_projection.cpp
  src/elevation_map.cpp
  src/traversability.cpp)
target_include_directories(capstone_terrain_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(capstone_terrain_core PUBLIC Eigen3::Eigen)

set(NODE_DEPS
  rclcpp sensor_msgs nav_msgs geometry_msgs visualization_msgs
  diagnostic_msgs tf2 tf2_ros tf2_eigen)

add_executable(terrain_mapper src/terrain_mapper_node.cpp)
target_link_libraries(terrain_mapper capstone_terrain_core)
ament_target_dependencies(terrain_mapper ${NODE_DEPS})

add_executable(camera_mount_tf src/camera_mount_tf_node.cpp)
target_link_libraries(camera_mount_tf capstone_terrain_core)
ament_target_dependencies(camera_mount_tf ${NODE_DEPS})

install(TARGETS capstone_terrain_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS terrain_mapper camera_mount_tf DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/synthetic_scene_publisher.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Linters are intentionally not auto-run here; formatting churn is not the
  # point of this milestone and `colcon test` must stay signal-rich.
  foreach(t test_camera_mount test_depth_projection test_elevation_map test_traversability)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} capstone_terrain_core)
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(capstone_terrain_core)
ament_package()

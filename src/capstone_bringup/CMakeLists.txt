cmake_minimum_required(VERSION 3.16)
project(capstone_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/synthetic_integration_test.py
  scripts/limo_camera_check.py
  scripts/dual_camera_calib_check.py
  scripts/characterize.py
  scripts/mapper_benchmark.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

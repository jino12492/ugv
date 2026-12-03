cmake_minimum_required(VERSION 3.8)
project(limo_sim_fix)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(gflags REQUIRED)
find_package(glog REQUIRED)
find_package(absl REQUIRED)
find_package(Protobuf REQUIRED)

# conda 빌드의 cartographer_node 는 옵션 중복 정의로 시작하자마자 죽는다.
# 진입부(node_main.cpp)만 고쳐 다시 빌드하고, SLAM 본체는 설치된 라이브러리를 그대로 쓴다.
#
# find_package(cartographer) 를 쓰지 않는 이유: 그 설정이 Ceres 를 찾는데, conda 의 Ceres 는
# GPU 판이라 CUDA 컴파일러(nvcc)가 없으면 설정 단계에서 실패한다. 진입부 한 파일만 빌드하므로
# 헤더 위치와 라이브러리 두 개를 직접 지정하는 것으로 충분하다.
find_library(CARTOGRAPHER_LIB cartographer REQUIRED)
find_library(CARTOGRAPHER_ROS_LIB cartographer_ros REQUIRED)
find_path(CARTOGRAPHER_ROS_INC cartographer_ros/node.h PATH_SUFFIXES cartographer_ros REQUIRED)
find_path(LUA_INC lua.h REQUIRED)

add_executable(cartographer_node src/cartographer_node_main.cpp)
target_include_directories(cartographer_node PRIVATE ${CARTOGRAPHER_ROS_INC} ${LUA_INC})
ament_target_dependencies(cartographer_node rclcpp tf2_ros tf2_eigen cartographer_ros_msgs
  nav_msgs sensor_msgs visualization_msgs pcl_conversions)
target_link_libraries(cartographer_node ${CARTOGRAPHER_ROS_LIB} ${CARTOGRAPHER_LIB}
  Eigen3::Eigen gflags glog::glog absl::memory absl::synchronization absl::strings
  protobuf::libprotobuf)
install(TARGETS cartographer_node RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_package()

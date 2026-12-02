cmake_minimum_required(VERSION 3.8)
project(go2_slam)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(unitree_go REQUIRED)
find_package(yaml-cpp REQUIRED)

set(UNITREE_PREFIX "/path/to/unitree_sdk2/install"
  CACHE PATH "Unitree SDK installation prefix")
set(UNITREE_TOOLS_DIR ""
  CACHE PATH "unitreeTools repository containing go2/motion")
set(WITH_WEBUI OFF CACHE BOOL "Build the optional Go2Motion web interface")
list(APPEND CMAKE_PREFIX_PATH "${UNITREE_PREFIX}")

if(NOT EXISTS "${UNITREE_TOOLS_DIR}/go2/motion/CMakeLists.txt")
  message(FATAL_ERROR
    "Set -DUNITREE_TOOLS_DIR=<unitreeTools checkout> to build slam_motion.")
endif()

add_subdirectory(
  "${UNITREE_TOOLS_DIR}/go2/motion"
  "${CMAKE_CURRENT_BINARY_DIR}/go2_motion"
)

add_executable(base_footprint_publisher src/base_footprint_publisher.cpp)
target_compile_features(base_footprint_publisher PRIVATE cxx_std_17)
ament_target_dependencies(base_footprint_publisher
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  unitree_go
)

add_executable(slam_motion src/slam_motion.cpp)
target_compile_features(slam_motion PRIVATE cxx_std_17)
ament_target_dependencies(slam_motion geometry_msgs rclcpp)
target_link_libraries(slam_motion go2_motion::go2_motion yaml-cpp)
set_target_properties(slam_motion PROPERTIES INSTALL_RPATH "$ORIGIN/..")

install(
  TARGETS base_footprint_publisher slam_motion
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()

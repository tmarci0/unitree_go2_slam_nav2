cmake_minimum_required(VERSION 3.8)
project(go2_rtabmap)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
)

install(
  PROGRAMS
    scripts/rtabmap_slam_start.sh
    scripts/robot_odom_tf.py
    scripts/l1_cloud_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

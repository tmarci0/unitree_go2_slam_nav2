#!/usr/bin/env bash
# Source the required workspaces and start the selected RTAB-Map pipeline.
# Choices: vl_rtabmap_slam (default), v_realsense, l_utlidar, l_hesai.
# Use mapping:=false to localize with an existing database.

source /opt/ros/humble/setup.bash
source /path/to/unitree_ros2/setup.sh
source /path/to/ros2_ws/install/setup.bash

# Forward signals to ros2 launch so it can stop its nodes.
exec ros2 launch go2_rtabmap rtabmap_slam.launch.py "$@"

#!/usr/bin/env bash
# Record the raw inputs of go2_slam and the RTAB-Map pipelines (l_utlidar,
# l_hesai, v_realsense, vl_rtabmap_slam) to an MCAP bag in rtabmap_slam/bags/.
#
# Before recording (each in its own terminal, with the same ROS/DDS env as below):
#   ros2 launch go2_slam onlyFastLio.launch.py foxglove:=false   # Hesai + IMU bridge
#   ros2 topic pub -t 3 /utlidar/switch std_msgs/msg/String "{data: 'ON'}"
#   # RealSense D435i, same settings as vl_rtabmap_slam.launch.py. Its static TF
#   # (camera_link -> optical frames) goes to /camera/tf_static so the bag does
#   # not also replay body -> base_link from onlyFastLio, which would give
#   # base_link a second parent next to the replayed odom -> base_link.
#   ros2 run realsense2_camera realsense2_camera_node --ros-args \
#     -r __ns:=/camera -r __node:=camera -r /tf_static:=/camera/tf_static \
#     -p camera_name:=camera -p enable_color:=true -p enable_depth:=true \
#     -p enable_sync:=true -p align_depth.enable:=true -p pointcloud.enable:=false \
#     -p rgb_camera.color_profile:=640,480,15 -p depth_module.depth_profile:=640,480,15
# Extra arguments are passed to ros2 bag record (e.g. more topics).
#
# Replay (start the pipeline first; it publishes its own TF):
#   ros2 launch go2_rtabmap rtabmap_slam.launch.py pipeline:=l_hesai \
#     use_sim_time:=true start_hesai:=false database_path:=<new>.db
#   ros2 bag play <bag> --clock 200
# Visual pipelines also need the camera's static TF back on /tf_static:
#   ros2 launch go2_rtabmap rtabmap_slam.launch.py pipeline:=vl_rtabmap_slam \
#     use_sim_time:=true start_realsense:=false database_path:=<new>.db
#   ros2 bag play <bag> --clock 200 --remap /camera/tf_static:=/tf_static

source /opt/ros/humble/setup.bash
source ~/unitree_ros2/setup.sh
source ~/proj/ros/install/setup.bash
set -euo pipefail

# Match the ROS/DDS settings in rtabmap_slam.launch.py.
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/proj/ros/src/rtabmap_slam/config/cyclonedds_go2.xml"

BAG_DIR="$HOME/proj/ros/src/rtabmap_slam/bags"
mkdir -p "$BAG_DIR"

TOPICS=(
  /utlidar/cloud            # Unitree L1 raw cloud data
  /utlidar/cloud_deskewed   # Unitree L1 motion compensated cloud (l_utlidar, vl)
  /utlidar/robot_odom       # Go2 odometry (all RTAB-Map pipelines)
  /lidar_points             # Hesai XT16 cloud (l_hesai, FAST-LIO)
  /imu/data                 # Go2 body IMU from imu_ros_bridge (FAST-LIO)
  /camera/camera/color/image_raw                  # RealSense RGB (v_realsense, vl)
  /camera/camera/color/camera_info                # Intrinsics for RGB and aligned depth
  /camera/camera/aligned_depth_to_color/image_raw # Depth registered to RGB (v_realsense, vl)
  /camera/tf_static         # RealSense internal static TF (remapped, see above)
)

# exec sends Ctrl+C directly to ros2 bag so it can close the bag cleanly.
exec ros2 bag record -s mcap -o "$BAG_DIR/go2_lidar_mapping_$(date +%Y%m%d_%H%M%S)" \
  --max-cache-size 104857600 "${TOPICS[@]}" "$@"

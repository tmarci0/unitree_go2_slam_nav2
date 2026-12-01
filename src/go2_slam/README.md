# Go2 FAST-LIO SLAM

ROS 2 Humble package for Unitree Go2 mapping, localization, and navigation with a
Hesai XT16 LiDAR.

```text
LiDAR + IMU -> FAST-LIO -> pointcloud_to_laserscan -> slam_toolbox -> Nav
```

## Requirements and build

Build or install these external dependencies before building this workspace:

| Workspace or repository | Required component |
| --- | --- |
| Unitree ROS 2 workspace | `unitree_go` messages and the Go2 ROS/DDS environment |
| Hesai workspace (`hesai_ws`) | `HesaiLidar_ROS_2.0`, providing `hesai_ros_driver`, plus the XT16 calibration files |
| FAST-LIO2 ROS 2 workspace (`fastlio2_ros2_ws`) | The ROS 2 branch of `FAST_LIO_Hesai`, providing `fast_lio` / `fastlio_mapping` |
| IMU bridge workspace (`imu_bridge_ws`) | `imu_ros_bridge`, publishing `sensor_msgs/msg/Imu` on `/imu/data` |
| `unitreeTools` and Unitree SDK2 | The Go2Motion library under `go2/motion` and its SDK dependencies |

Also install `pointcloud_to_laserscan`, `slam_toolbox`, CycloneDDS, Nav2 with
MPPI and Smac, and `yaml-cpp`.

The IMU bridge and Go2Motion library belong to a separate project and are not
included in this folder; the `slam_motion` ROS wrapper is included. To recreate
the pipeline, obtain those components or implement compatible IMU and motion
interfaces, adapting the build and launch setup as needed.

From the `fastlio2` workspace root:

```bash
source /opt/ros/humble/setup.bash
source /path/to/unitree_ros2/setup.sh
source /path/to/hesai_ws/install/setup.bash
source /path/to/fastlio2_ros2_ws/install/setup.bash
source /path/to/imu_bridge_ws/install/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --base-paths src --symlink-install --cmake-args \
  -DUNITREE_TOOLS_DIR=/path/to/unitreeTools \
  -DUNITREE_PREFIX=/home/unitree/proj/install
source install/setup.bash
```

Replace the example paths with your built workspaces. Source the same environment
in each terminal used to launch the pipeline. The Go2 interface must also provide
`/sportmodestate` for the footprint height estimate.

`UNITREE_TOOLS_DIR` must contain `go2/motion/CMakeLists.txt`. If the SDK is installed
elsewhere, also set the runtime `unitree_sdk_lib` argument to its library directory.

## Usage

Mapping without navigation:

```bash
ros2 launch go2_slam go2_slam.launch.py slam_mode:=mapping nav2:=false
```

Localization without navigation:

```bash
ros2 launch go2_slam go2_slam.launch.py \
  map_file:=/path/to/maps/site nav2:=false
```

Navigation with localization:

```bash
ros2 launch go2_slam go2_slam.launch.py map_file:=/path/to/maps/site
```

Localization requires matching `site.posegraph` and `site.data` files; pass their
shared path. Nav2 and motion are enabled by default.
Set `enable_go2_motion:=false` to run Nav2 without the motion interface.

## Robot setup

Set the wired interface in `config/cyclonedds_go2.xml`. Keep the robot
still during startup alignment. Check footprint height calibration, scan/costmap
height limits, localization initial pose, and `/Odometry` velocity feedback for
the deployed robot and map.

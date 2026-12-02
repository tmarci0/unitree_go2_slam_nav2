# Go2 RTAB-Map

ROS 2 mapping and localization with Go2 odometry and four sensor modes:
`l_utlidar`, `l_hesai`, `v_realsense`, and `vl_rtabmap_slam` (default).
RTAB-Map consumes point clouds and/or synchronized RGB-D, publishes
`/rtabmap/map`, and saves a `.db` database. The TF chain is
`map -> odom -> base_link`, without a `base_footprint` node.
See [PIPELINES.md](PIPELINES.md) for the nodes, topics, and settings.

## Setup

Requires ROS 2 Humble, the configured Unitree ROS 2 environment,
`rmw_cyclonedds_cpp`, RTAB-Map ROS (`rtabmap_slam`, `rtabmap_sync`,
`rtabmap_util`), TF2, and NumPy. Camera modes require `realsense2_camera`;
Hesai mode requires `hesai_ros_driver`.

After sourcing ROS and the Unitree environment:

```bash
cd /path/to/unitree_go2_slam_nav2
colcon build --symlink-install
source install/setup.bash
mkdir -p database
```

Go2 must publish `/utlidar/robot_odom`; Unitree LiDAR modes also need
`/utlidar/cloud_deskewed`. The launches use DDS domain 0. Replace
`YOUR_NETWORK_INTERFACE` in `config/cyclonedds_go2.xml` with your wired
interface and check the sensor mount poses for the robot.

## Run

Mapping with the default RGB-D/LiDAR mode:

```bash
ros2 launch go2_rtabmap rtabmap_slam.launch.py \
  database_path:="$PWD/database/site.db" delete_db:=false
```

Choose another mode with `pipeline:=l_utlidar`, `pipeline:=l_hesai`, or
`pipeline:=v_realsense`. Run one mode at a time; use a separate database
for each mode. Localize with the matching mode and database:

```bash
ros2 launch go2_rtabmap rtabmap_slam.launch.py mapping:=false \
  database_path:="$PWD/database/site.db" delete_db:=false
```

Pass `database_path` explicitly. Its default directory is
`/path/to/maps/`. Mapping defaults to
`delete_db:=true`, which clears the selected database at startup.

The installed `rtabmap_slam_start.sh` wrapper remains available through
`ros2 run go2_rtabmap rtabmap_slam_start.sh`. It sources ROS Humble,
`/path/to/unitree_ros2/setup.sh`, and `/path/to/ros2_ws/install/setup.bash`.
Replace the `/path/to/...` values in the startup and recording scripts with
your local paths before use.

RealSense and Hesai drivers start by default in their modes. Use
`start_realsense:=false` or `start_hesai:=false` for an already running
driver. Bag replay requires `use_sim_time:=true` and a published `/clock`.

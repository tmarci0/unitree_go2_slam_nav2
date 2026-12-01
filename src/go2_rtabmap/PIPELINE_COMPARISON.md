# RTAB-Map pipeline comparison

This package offers four mutually exclusive pipelines selected by
`launch/rtabmap_slam.launch.py`. The table records the current launch and YAML
defaults, not measured accuracy or validated sensor calibration. The existing
`README.md` still describes an older `pointcloud_to_laserscan` pipeline; none
of these four launch files starts that converter.

## Run one pipeline

```bash
ros2 launch go2_rtabmap rtabmap_slam.launch.py pipeline:=l_utlidar delete_db:=false
```

Valid choices are `l_utlidar`, `l_hesai`, `v_realsense`, and
`vl_rtabmap_slam` (the default). `ros2 run go2_rtabmap rtabmap_slam_start.sh`
sources the workspaces and accepts the same launch arguments. The four
launch files can also be launched directly from `go2_rtabmap`.

All four default to `mapping:=true` and `delete_db:=true`. A mapping run with
those defaults passes `--delete_db_on_start`; use a distinct `database_path`
per experiment, back up any existing database, and set `delete_db:=false` when
preserving it. The defaults write under `~/proj/ros/src/rtabmap_slam/database/`:
`rtabmap_go2_lidar.db` (Unitree), `rtabmap_go2_hesai.db` (Hesai),
`rtabmap_go2_realsense.db` (visual), and `rtabmap_go2_vslam.db` (combined).
`mapping:=false` is intended for localization against an existing database.

Do not run two pipelines at once in the same ROS domain: each starts
`/rtabmap/rtabmap` and `robot_odom_tf`, and their `map -> odom` and
`odom -> base_link` TF publishers would compete. Check running nodes and TF
publishers before each run. `start_realsense:=false` (visual/combined) and
`start_hesai:=false` (Hesai) reuse already-running sensor drivers;
`publish_camera_tf:=false` avoids duplicating an existing camera mount TF.
There is no launch switch to suppress the odometry bridge in the LiDAR-only
pipelines.

## Inputs and mapping

| Choice | Launch and RTAB-Map YAML | Sensor input to RTAB-Map | Odometry input | Registration; grid |
| --- | --- | --- | --- | --- |
| `l_utlidar` | `launch/l_utlidar.launch.py`, `config/l_utlidar_rtabmap.yaml` | `/utlidar/cloud_deskewed` -> bridge -> `/rtabmap/cloud_deskewed_corrected` -> `scan_cloud` | Corrected `odom -> base_link` TF; `subscribe_odom: false` | ICP (`Reg/Strategy=1`); cloud-only `Grid/Sensor=0` |
| `l_hesai` | `launch/l_hesai.launch.py`, `config/l_hesai_rtabmap.yaml` | Hesai driver `/lidar_points` -> `scan_cloud` directly | Corrected `odom -> base_link` TF; `subscribe_odom: false` | ICP (`Reg/Strategy=1`); cloud-only `Grid/Sensor=0` |
| `v_realsense` | `launch/v_realsense.launch.py`, `config/v_realsense_rtabmap.yaml` | Color, aligned depth, CameraInfo -> `/vslam/rgbd_sync` -> `/vslam/rgbd_image` | Bridge `/vslam/robot_odom_corrected` topic; `odom_frame_id: ""` | Visual (`Reg/Strategy=0`); depth-only `Grid/Sensor=1` |
| `vl_rtabmap_slam` | `launch/vl_rtabmap_slam.launch.py`, `config/vl_rtabmap.yaml` | Same RGB-D plus Unitree cloud -> bridge -> `/vslam/cloud_corrected` -> `scan_cloud` | Bridge `/vslam/robot_odom_corrected` topic; `odom_frame_id: ""` | Visual (`Reg/Strategy=0`); depth and cloud `Grid/Sensor=2` |

Raw Go2 odometry defaults to `/utlidar/robot_odom` in all four launches.
RealSense defaults are `/camera/camera/color/image_raw`,
`/camera/camera/aligned_depth_to_color/image_raw`, and
`/camera/camera/color/camera_info`. The RealSense driver defaults to 640x480
at 15 FPS. The LiDAR-only launches publish a corrected odometry topic too,
but their RTAB-Map instances use TF odometry rather than that topic. No
pipeline projects the cloud to a 2D LaserScan before RTAB-Map.

## TF and timestamps

Expected standalone TF ownership (arrows indicate parent -> child):

```text
map                 RTAB-Map, if publish_map_tf=true
`-- odom            robot_odom_tf.py corrects Go2 odometry stamps
    `-- base_link   robot_odom_tf.py publishes this dynamic TF
        |-- camera_link      visual/combined: optional static camera mount
        |   `-- camera optical frames   RealSense driver, if started
        `-- hesai_lidar     Hesai: static mount, FAST-LIO extrinsics (default on)
```

The reported Unitree cloud header is `frame_id: odom`; the reported Hesai
header is `frame_id: hesai_lidar`. The bridge requires raw odometry
`header.frame_id: odom` **and** `child_frame_id: base_link`, or it drops
messages. It computes one offset from its first accepted odometry message,
publishes corrected odometry and TF, and applies that same offset to the
Unitree cloud header stamp without transforming cloud coordinates or frame.
The default `lidar_frame:=odom` must match the Unitree cloud header; a mismatch
causes the bridge to drop clouds. Hesai clouds bypass the bridge, so their
timestamps must be checked against corrected Go2 TF at cloud acquisition
times. Headers previously provided were not captured simultaneously and do
not establish an offset between the sensors.

With an `odom`-framed Unitree cloud, leave `publish_lidar_tf:=false` in
`l_utlidar` and `vl_rtabmap_slam`: their optional static LiDAR mounts do not
change the cloud's frame or origin. Never publish `base_link -> odom` as a
sensor mount; it conflicts with the dynamic `odom -> base_link`. If the cloud
frame changes to a physical LiDAR frame, first verify its coordinates and
configure a measured mount with the exact child frame name. In particular,
check the scan viewpoint/ray origin used to create occupancy cells from an
`odom`-framed cloud, not just the placement of its points.

Hesai's observed cloud frame is `hesai_lidar`. By default
(`publish_hesai_tf:=true`) the launch publishes `base_link -> hesai_lidar`
from the FAST-LIO extrinsics in `go2_slam/config/fastlio_xt16.yaml`:
x 0.1710 m, y 0, z 0.0908 m, roll/pitch 0, yaw +90°. Those are relative to
the Go2 body IMU (`/imu/data` from `/lowstate`). Like go2_slam, which
publishes `body -> base_link` as identity, this treats the IMU frame as
`base_link`. Relative to the URDF base origin, the IMU sits roughly
(-0.026, 0, 0.042) m away, so the mount is a few centimetres approximate.
Set `publish_hesai_tf:=false` if another node already publishes this edge. The Hesai driver's supplied config
selects receive timestamps (`use_timestamp_type: 1`); verify the active
driver config and actual cloud-to-TF timing. If another SLAM stack owns
`map -> odom` or `odom -> base_link`, run it separately or resolve TF
ownership before starting RTAB-Map.

## Parameters to compare

| Parameter or group | `l_utlidar` / `l_hesai` | `v_realsense` | `vl_rtabmap_slam` | Why it matters |
| --- | --- | --- | --- | --- |
| LiDAR-only YAML values | Identical across both files | N/A | N/A | Holds RTAB-Map tuning fixed for the two LiDAR inputs, not their calibration or preprocessing |
| `Reg/Strategy`, `Reg/Force3DoF` | `1` (ICP); 3DoF not explicitly set | `0` (visual), `false` | `0` (visual), `true` | Different pose-registration method and dimensional constraint; the combined YAML's comment about full 6DoF contradicts `true` |
| `Rtabmap/DetectionRate`, `RGBD/LinearUpdate`, `RGBD/AngularUpdate` | `2.0` Hz, `0.15` m, `0.15` rad | Same | Same | Affects accepted nodes and runtime; inspect actual update rate |
| `Grid/Sensor`, `Grid/3D`, `Grid/CellSize` | `0`, `false`, `0.05` m | `1`, `false`, `0.05` m | `2`, `false`, `0.05` m | Sensor contribution differs even with the same grid resolution |
| `Grid/RangeMax`, `Grid/DepthDecimation`, `Grid/ScanDecimation` | `10.0` m, N/A, `2` | `4.0` m, `2`, N/A | `6.0` m, `2`, `2` | Different observed range and input density affect map comparisons |
| ICP settings | Voxel `0.10` m, max correspondence `0.50` m, 30 iterations, point-to-plane | N/A | `Icp/VoxelSize=0.05`, `Icp/RangeMax=8.0`; `Reg/Strategy=0` | Do not assume the combined pipeline performs ICP registration just because ICP keys exist |
| Synchronization | `approx_sync: false`; TF odometry | RGB-D `approx_sync: true`, max interval `0.1` s; `odom_sensor_sync: false` | RGB-D/cloud `approx_sync: true`, max interval `0.1` s; `odom_sensor_sync: true` | Check real stamp deltas and callback/drop rates before tuning |
| TF/QoS defaults | `odom_output_rate=50` Hz; `qos_scan=2`, TF wait `0.5` s | `30` Hz; `qos_image=2`, `qos_odom=2`, TF wait `0.5` s | `30` Hz; image/odom/scan QoS `2`, TF wait `0.5` s | Verify subscriber compatibility and TF at each sensor stamp |

Both LiDAR YAMLs additionally share `Grid/RangeMin=0.2`, height-band
obstacle segmentation (`Grid/NormalsSegmentation=false`,
`Grid/MaxGroundHeight=-0.15`, `Grid/MaxObstacleHeight=0.3` in `base_link`),
the same noise filters, and `Icp/CorrespondenceRatio=0.20`. Range (0.2-10 m)
and obstacle band match go2_slam's `pointcloud_to_laserscan` and slam_toolbox
mapping configs, so the 2D grids can be compared. Visual pipelines share
`Kp/MaxFeatures=600`, `Vis/MinInliers=15`, and `Vis/MaxDepth=4.0`. These
are starting values, not measured optimal settings.

## TODO before a fair comparison

1. Hesai's `base_link -> hesai_lidar` now uses the go2_slam FAST-LIO
   extrinsics (IMU frame taken as `base_link`); verify the actual camera
   mount too. Confirm every edge has one TF publisher and
   that a cloud-to-base transform exists at the cloud stamp.
2. Capture simultaneous sensor messages and receipt times to validate Go2
   offset handling, Hesai clock source, RGB/depth/cloud synchronization, and
   usable corrected TF history. Check odometry `child_frame_id` explicitly.
3. Confirm actual sensor rates, frame names, QoS, Hesai driver config, and
   whether its cloud needs motion compensation before comparing it to
   Unitree's deskewed cloud. `scripts/record.sh` records both LiDARs, Go2
   odometry/IMU, and TF (no camera), so one bag feeds `l_utlidar`, `l_hesai`,
   and go2_slam; replay it without its recorded `/tf`.
4. Run the same route and conditions with only one RTAB-Map pipeline active
   at a time. Use separate databases and record sensor availability, map
   coverage, drift/loop closures, occupancy quality, CPU/memory, and dropped
   or rejected sensor messages. Reuse the same recorded inputs where the
   pipelines can consume them; separate sensor differences from tuning.
5. Validate map/grid behavior for an `odom`-framed Unitree cloud, including
   the sensor viewpoint; then tune registration, grid range/decimation,
   thresholds, and synchronization based on measurements. Keep the two
   LiDAR-only YAMLs matched when comparing sensors.
6. Update the legacy `README.md` scan-conversion description and retire the
   old `config/rtabmap.yaml` / `launch/rtabmap_slam.launch copy.py` after
   confirming they are no longer needed. They are not the four selected
   pipeline configurations.

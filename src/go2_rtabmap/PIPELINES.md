# RTAB-Map pipelines – summary

Package `go2_rtabmap` offers four RTAB-Map SLAM
pipelines for the Unitree Go2. Only one runs at a time. They differ in the
sensor that feeds RTAB-Map, how poses are registered (ICP or visual
features), and which sensors build the occupancy grid. All four take their
motion prior from the Go2 odometry (`/utlidar/robot_odom`), passed through
the clock bridge `robot_odom_tf.py`.

Values below are the launch and YAML defaults. Launch arguments can override
the corresponding settings. The outputs are `/rtabmap/map`, a `.db` database,
and the `map -> odom` transform. These pipelines contain no `base_footprint`
node, FAST-LIO estimator, 2D scan converter, or Nav2 stack.

## 1. Overview

| | `l_utlidar` | `l_hesai` | `v_realsense` | `vl_rtabmap_slam` (default) |
| --- | --- | --- | --- | --- |
| Type | LiDAR only | LiDAR only | RGB-D only | RGB-D + LiDAR |
| Main sensor | Unitree L1 (built in), deskewed cloud | Hesai XT16 (external) | RealSense D435i | D435i + Unitree L1 |
| Launch | [l_utlidar.launch.py](launch/l_utlidar.launch.py) | [l_hesai.launch.py](launch/l_hesai.launch.py) | [v_realsense.launch.py](launch/v_realsense.launch.py) | [vl_rtabmap_slam.launch.py](launch/vl_rtabmap_slam.launch.py) |
| RTAB-Map config | [l_utlidar_rtabmap.yaml](config/l_utlidar_rtabmap.yaml) (+ [l1_cloud_filter.yaml](config/l1_cloud_filter.yaml)) | [l_hesai_rtabmap.yaml](config/l_hesai_rtabmap.yaml) | [v_realsense_rtabmap.yaml](config/v_realsense_rtabmap.yaml) | [vl_rtabmap.yaml](config/vl_rtabmap.yaml) |
| Database filename | `rtabmap_go2_lidar.db` | `rtabmap_go2_hesai.db` | `rtabmap_go2_realsense.db` | `rtabmap_go2_vslam.db` |
| Odometry input | TF `odom -> base_link` (`subscribe_odom: false`) | TF `odom -> base_link` | Topic `/vslam/robot_odom_corrected` | Topic `/vslam/robot_odom_corrected` |
| RTAB-Map inputs | `scan_cloud` | `scan_cloud` | `rgbd_image` | `rgbd_image` + `scan_cloud` |
| Registration (`Reg/Strategy`) | **1 = ICP** | **1 = ICP** | **0 = Visual** | **0 = Visual** |
| `Reg/Force3DoF` | not set | not set | false | **true** |
| Loop closure | Proximity (ICP) only, see §4 | Proximity (ICP) only | Visual BoW + proximity | Visual BoW + proximity |
| Grid sensor (`Grid/Sensor`) | 0 = LiDAR | 0 = LiDAR | 1 = depth | 2 = depth + LiDAR |
| Grid range | 0.2–10 m | 0.2–10 m | 0.25–4 m | 0.25–6 m |
| Cloud preprocessing | clock fix → L1 filter → assembler (0.5 s) | none (raw driver cloud) | – | clock fix only |
| Sync | `approx_sync: false` | `approx_sync: false` | approx, 0.1 s, `odom_sensor_sync: false` | approx, 0.1 s, `odom_sensor_sync: true` |
| Bridge output rate | 50 Hz | 50 Hz | 30 Hz | 30 Hz |

## 2. Starting a pipeline

```bash
# From the RTAB-Map workspace, after sourcing ROS, Unitree and install/setup.bash:
mkdir -p database
ros2 launch go2_rtabmap rtabmap_slam.launch.py pipeline:=l_utlidar \
  database_path:="$PWD/database/rtabmap_go2_lidar.db" delete_db:=false
```

The installed wrapper is also retained:

```bash
ros2 run go2_rtabmap rtabmap_slam_start.sh pipeline:=l_utlidar \
  database_path:=/absolute/path/rtabmap_go2_lidar.db delete_db:=false
```

The wrapper sources `/opt/ros/humble/setup.bash`, `~/unitree_ros2/setup.sh`,
and `~/proj/ros/install/setup.bash`. Use it when those paths match the target
environment. Direct launch uses the environment already sourced in the terminal.

[rtabmap_slam.launch.py](launch/rtabmap_slam.launch.py) is only a selector.
Its `pipeline` argument accepts `vl_rtabmap_slam` (default), `v_realsense`,
`l_utlidar` and `l_hesai`, and it includes `launch/<pipeline>.launch.py`.

Launch arguments common to all four:

| Argument | Default | Effect |
| --- | --- | --- |
| `mapping` | `true` | `true` sets `Mem/IncrementalMemory=true`. `false` gives localization: `IncrementalMemory=false` and `Mem/InitWMWithAllNodes=true` |
| `delete_db` | `true` | Combined with `mapping:=true`, passes `--delete_db_on_start`. **Overwrites the DB.** |
| `database_path` | `~/proj/ros/src/rtabmap_slam/database/<filename above>` | Pass the path for this workspace; use one DB per pipeline |
| `use_sim_time` | `false` | Set `true` for bag replay |
| `publish_map_tf` | `true` | RTAB-Map publishes `map -> odom` |
| `qos` | `2` (best effort) | Sensor QoS |
| `wait_for_transform` | `0.5` s | TF wait |
| `odom_topic` | `/utlidar/robot_odom` | Raw Go2 odometry |

Every launch sets `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
and `CYCLONEDDS_URI` to [cyclonedds_go2.xml](config/cyclonedds_go2.xml)
(interface `enP8p1s0`). A different DDS file can be selected with
`cyclonedds_config:=/absolute/path/config.xml`.

For localization, use `mapping:=false` with an existing database from the
same sensor mode. The launch sets `Mem/IncrementalMemory=false` and
`Mem/InitWMWithAllNodes=true`. Database deletion is requested only when
both `mapping` and `delete_db` are true.

### Shared odometry and TF

`robot_odom_tf.py` reads `/utlidar/robot_odom`, checks for `odom -> base_link`,
and establishes a constant timestamp offset from the first accepted message.
It republishes odometry and broadcasts `odom -> base_link` at up to 50 Hz
in LiDAR-only modes or 30 Hz in camera modes. Pose, twist, and covariance
values are preserved. Unitree cloud timestamps receive the same offset;
cloud coordinates and header frame names are unchanged. Camera and Hesai
cloud timestamps are not corrected by this node.

Default TF ownership:

```text
map                         RTAB-Map
  odom                      robot_odom_tf.py
    base_link
      camera_link           camera modes: local static mount publisher
        camera optical TF   RealSense driver
      utlidar_lidar         l_utlidar: local static mount publisher
      hesai_lidar           l_hesai: local static mount publisher
```

Only the selected mode's sensor mounts are launched. Avoid duplicate mount
publishers: use `publish_camera_tf:=false`, `publish_hesai_tf:=false`, or,
for `l_utlidar` only, `publish_lidar_tf:=false` when an external publisher
already supplies the corresponding transform.

Other scripts:

- [record.sh](scripts/record.sh) records the raw inputs of all pipelines
  (both LiDARs, odometry, IMU, RGB-D) to an MCAP bag.
- [record_tegra.sh](scripts/record_tegra.sh) runs tegrastats for 180 s.
- Build from the workspace with `colcon build --symlink-install`; there is
  no `cbuild.sh` in this package.

## 3. Pipelines in detail

### 3.1 `l_utlidar` – Unitree L1 LiDAR + Go2 odometry

```text
/utlidar/robot_odom ───────┐
/utlidar/cloud_deskewed ───┴─> robot_odom_tf.py
  ├─> TF odom -> base_link, /rtabmap/robot_odom_corrected (50 Hz)
  └─> /rtabmap/cloud_deskewed_corrected (frame odom)
       └─> l1_cloud_filter.py ─> /rtabmap/cloud_l1_filtered
            └─> rtabmap_util/point_cloud_assembler ─> /rtabmap/cloud_l1_assembled
                 └─> /rtabmap/rtabmap (scan_cloud, odometry from TF)
```

- **Sensor:** the Go2's built-in L1 LiDAR, as the motion-compensated cloud
  `/utlidar/cloud_deskewed`. Its header frame is `odom`.
- **Clock bridge:** fixes one offset from the first odometry message and
  applies it to both the odometry and the cloud stamps.
- **L1 filter** ([l1_cloud_filter.yaml](config/l1_cloud_filter.yaml)):
  - removes zero/padding points (`zero_epsilon` 1e-6);
  - removes self-returns with a "skirt" filter: points within a sphere of
    radius 0.33 m around `utlidar_lidar`;
  - a body box filter exists but is disabled (bounds not yet measured).
- **Assembler:** accumulates 0.5 s of clouds in `odom`, voxel 0.03 m, noise
  filter off. This compensates for the sparse single L1 scan.
- **Static TF** `base_link -> utlidar_lidar`: x 0.289, z −0.047, pitch
  2.878 rad. Enabled by default (`publish_lidar_tf:=true`) because the skirt
  filter needs it.
- If a timestamped mount transform is unavailable, the filter skips the
  affected geometric stage and still removes zero/padding points.
- **Registration:** ICP (point-to-plane, voxel 0.10 m, max correspondence
  0.5 m, 30 iterations, correspondence ratio 0.2).
- **Grid:** LiDAR only, 2D, 5 cm cells, 0.2–10 m. Height segmentation uses
  `Grid/MaxGroundHeight=-0.15` m and `Grid/MaxObstacleHeight=0.30` m in
  `base_link`. Normals segmentation is disabled; ray tracing is enabled.

### 3.2 `l_hesai` – Hesai XT16 LiDAR + Go2 odometry

```text
hesai_ros_driver ─> /lidar_points (frame hesai_lidar) ───────────────> /rtabmap/rtabmap (scan_cloud)
/utlidar/robot_odom ─> robot_odom_tf.py ─> TF odom -> base_link (50 Hz) ─┘
static TF base_link -> hesai_lidar (x 0.1710, z 0.0908, yaw 1.5707963 rad)
```

- **Sensor:** Hesai XT16, driver started by the launch (`start_hesai:=true`,
  `hesai_config` empty means the driver default).
- The cloud goes **directly** from the driver to RTAB-Map. This package
  applies no cloud timestamp correction, deskew, filter, or assembly in
  this mode. Only the Go2 odometry is clock-corrected.
- **Mapping parameters are identical to `l_utlidar`.** Only the input cloud
  differs.
- The approximate mount TF assumes `base_link` coincides with the Go2 IMU.
  Verify it against the installation. Use `publish_hesai_tf:=false` when
  another node supplies that mount transform.

### 3.3 `v_realsense` – RealSense D435i RGB-D + Go2 odometry

```text
realsense2_camera (640x480@15, color + aligned depth) ─> /vslam/rgbd_sync ─> /vslam/rgbd_image ─┐
/utlidar/robot_odom ─> robot_odom_tf.py ─> /vslam/robot_odom_corrected (30 Hz) ─────────────────┴> /rtabmap/rtabmap
static TF base_link -> camera_link (x 0.32, z 0.12)
```

- **Sensor:** D435i color and aligned depth at 640×480, 15 FPS. IR streams
  are disabled. `enable_rgbd=false`: `rtabmap_sync/rgbd_sync` builds the
  `RGBDImage` consumed by RTAB-Map.
- **rgbd_sync:** `approx_sync` with a maximum interval of 0.1 s, queue size 20.
- **Registration:** visual. `Kp/MaxFeatures` 600, `Vis/MinInliers` 15,
  `Vis/MaxDepth` 4 m. Full 6DoF (`Reg/Force3DoF=false`).
- **Grid:** depth only, 0.25–4 m, `Grid/DepthDecimation` 2,
  `Grid/NormalsSegmentation=true` (ground found by normals, max angle 45°),
  maximum obstacle height 0.3 m.
- `odom_sensor_sync: false`. Camera mount values are placeholders and should
  be measured.

### 3.4 `vl_rtabmap_slam` – RGB-D + Unitree LiDAR (default)

```text
D435i ─> /vslam/rgbd_sync ─> /vslam/rgbd_image ──────────────────────────────┐
/utlidar/cloud_deskewed ─> robot_odom_tf.py ─> /vslam/cloud_corrected (odom) ─┼> /rtabmap/rtabmap
/utlidar/robot_odom ────────────┘   └─> /vslam/robot_odom_corrected (30 Hz) ─┘
```

- **Sensors:** D435i (as in `v_realsense`) plus the L1 cloud, clock-corrected
  only. The L1 filter and assembler are **not** used here.
- **Registration:** visual (`Reg/Strategy=0`), constrained to x, y and yaw
  (`Reg/Force3DoF=true`). The configured `Icp/VoxelSize` 0.05 and
  `Icp/RangeMax` 8 do not select visual-plus-ICP neighbor registration.
  ICP settings can apply to scan-based proximity links.
- **Sync:** RGB-D and cloud approx-synced at 0.1 s, `odom_sensor_sync: true`.
- **Grid:** depth + LiDAR (`Grid/Sensor=2`), 0.25–6 m, depth and scan
  decimation 2, normals segmentation.
- This mode has no LiDAR mount TF publisher or mount-pose arguments. The
  corrected cloud remains in `odom`; `lidar_frame` names its expected
  header frame. The camera mount and `odom -> base_link` publishers remain.

## 4. Key RTAB-Map parameters

### 4.1 Shared by all four pipelines (core / memory / loop closure)

| Parameter | Value | Meaning |
| --- | --- | --- |
| `Rtabmap/DetectionRate` | 2.0 Hz | Rate at which new nodes are processed |
| `RGBD/LinearUpdate` / `RGBD/AngularUpdate` | 0.15 m / 0.15 rad | Minimum motion before a new node is added |
| `Rtabmap/TimeThr` | 1000 ms | Processing time threshold |
| `Mem/STMSize` | 30 | Short-term memory size; these nodes are excluded from loop-closure search |
| `Mem/IncrementalMemory` | true (mapping) / false (localization) | Set through the `mapping` argument |
| `Optimizer/Strategy` | 1 = g2o | Graph optimizer |
| `RGBD/OptimizeMaxError` | 4 | Optimization error threshold for loop closures |
| `RGBD/OptimizeFromGraphEnd` | false | Map stays anchored to the first node |
| `RGBD/NeighborLinkRefining` | true | Refines odometry links between consecutive nodes with the selected registration |
| `RGBD/ProximityBySpace` | true | Searches for loop closures among nodes that are spatially close |
| `RGBD/ProximityByTime` | false | No proximity checks against recent nodes |
| `RGBD/ProximityPathMaxNeighbors` | 5 | One-to-many proximity on merged scans (needs a scan) |
| `RGBD/CreateOccupancyGrid` | true | Builds the 2D occupancy grid |
| `Grid/CellSize` | 0.05 m | Grid resolution |
| `Grid/3D` | false | 2D grid only |
| `Grid/RayTracing` | true | Marks cells between sensor and hit as free |
| `Grid/MaxObstacleHeight` | 0.3 m | Obstacles above this height are ignored |
| `map_always_update` | true | Map is published even when the robot is not moving |

**Loop closure settings:**

Camera modes supply images for visual place recognition, set
`Kp/MaxFeatures=600` and `Vis/MinInliers=15`, and enable spatial proximity
detection. LiDAR-only modes supply no images and use ICP for spatial
proximity links. All four enable `RGBD/ProximityBySpace`, disable
`RGBD/ProximityByTime`, and set `RGBD/ProximityPathMaxNeighbors=5`.

### 4.2 Parameters that differ between pipelines

| Parameter | `l_utlidar` | `l_hesai` | `v_realsense` | `vl_rtabmap_slam` |
| --- | --- | --- | --- | --- |
| `Reg/Strategy` | 1 (ICP) | 1 (ICP) | 0 (Vis) | 0 (Vis) |
| `Reg/Force3DoF` | – | – | false | true |
| `subscribe_rgbd` / `subscribe_scan_cloud` | no / yes | no / yes | yes / no | yes / yes |
| `subscribe_odom` | false (TF) | false (TF) | true | true |
| `approx_sync` | false | false | true (0.1 s) | true (0.1 s) |
| `odom_sensor_sync` | – | – | false | true |
| `odom_tf_linear/angular_variance` | 0.001 / 0.001 | 0.001 / 0.001 | – (from topic) | – (from topic) |
| `Icp/VoxelSize` | 0.10 | 0.10 | – | 0.05 |
| `Icp/MaxCorrespondenceDistance` | 0.50 | 0.50 | – | default |
| `Icp/Iterations` | 30 | 30 | – | default |
| `Icp/PointToPlane` | true | true | – | default |
| `Icp/CorrespondenceRatio` | 0.20 | 0.20 | – | default |
| `Icp/RangeMax` | default | default | – | 8.0 |
| `Kp/MaxFeatures` | – | – | 600 | 600 |
| `Vis/MinInliers` | – | – | 15 | 15 |
| `Vis/MaxDepth` | – | – | 4.0 m | 4.0 m |
| `Grid/Sensor` | 0 | 0 | 1 | 2 |
| `Grid/RangeMin` / `Grid/RangeMax` | 0.2 / 10.0 | 0.2 / 10.0 | 0.25 / 4.0 | 0.25 / 6.0 |
| `Grid/NormalsSegmentation` | false (height band) | false | true | true |
| `Grid/MaxGroundHeight` | −0.15 | −0.15 | – | – |
| `Grid/ScanDecimation` | 2 | 2 | – | 2 |
| `Grid/DepthDecimation` | – | – | 2 | 2 |
| `Grid/NoiseFilteringRadius` / `Grid/NoiseFilteringMinNeighbors` | 0.08 / 5 | 0.08 / 5 | 0.08 / 5 | 0.08 / 5 |
| `Grid/ClusterRadius` / `Grid/MinClusterSize` | 0.10 / 15 | 0.10 / 15 | 0.10 / 15 | 0.10 / 15 |

("–" means not applicable or not set; "default" means the RTAB-Map default.)

## 5. Measured resource usage (Jetson, tegrastats, 25 Nov 2026)

These retained measurements came from 180 s tegrastats runs. Their raw logs
are not included in this workspace. They do not establish the performance
of the current launch/configuration combination:
- the system baseline differed between runs (other nodes, such as the FAST-LIO
  stack in the Hesai runs, were running), so the RAM values are not directly
  comparable;
- route and duration were not controlled.

| Log | Pipeline | CPU avg (8 cores) | CPU peak | VDD_IN avg |
| --- | --- | --- | --- | --- |
| `tegra_idle.log` | – (idle) | 2.0 % | 5 % | 5.35 W |
| `tegra_l1_rtabmap.log` | `l_utlidar` | 14.6 % | 67 % | 5.95 W |
| `tegra_hesai.log` | Hesai driver/stack only | 26.9 % | 52 % | 6.32 W |
| `tegra_hesai_rtabmap.log` | `l_hesai` | 26.8 % | 57 % | 6.83 W |
| `tegra_realsense_rtabmap.log` | `v_realsense` | 20.7 % | 64 % | 6.92 W |
| `tegra_realsensel1_rtabmap.log` | `vl_rtabmap_slam` | 21.6 % | 56 % | 6.95 W |

## 6. Setup notes and retained files

- `l_hesai` passes driver clouds directly, while `l_utlidar` uses Go2
  deskewed clouds, filtering, and assembly. Account for that difference
  when comparing the modes.
- Camera mount (`camera_x/z`) and Hesai mount are approximate and need to be
  measured.
- [config/rtabmap.yaml](config/rtabmap.yaml) is a legacy config that no
  launch uses.
- [PIPELINE_COMPARISON.md](PIPELINE_COMPARISON.md) contains earlier
  comparison notes. Use the launch/configuration descriptions in this file
  for the active pipelines.
- The Unitree LiDAR-only skirt filter needs `base_link -> utlidar_lidar`,
  even though its input cloud is in `odom`.
- Set `database_path` for the target system and use `delete_db:=false` to
  retain an existing database when mapping.
- Check the DDS interface and the wrapper's fixed workspace paths before
  using them on another computer. Driver reuse is selected with
  `start_realsense:=false` or `start_hesai:=false`.

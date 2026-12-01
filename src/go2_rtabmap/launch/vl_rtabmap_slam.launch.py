"""Launch RGB-D and LiDAR mapping with Go2 odometry for a Go2 and D435i."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("go2_rtabmap")
    default_rtabmap_config = PathJoinSubstitution(
        [package_share, "config", "vl_rtabmap.yaml"]
    )
    default_cyclonedds_config = PathJoinSubstitution(
        [package_share, "config", "cyclonedds_go2.xml"]
    )

    rgb_topic = LaunchConfiguration("rgb_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    camera_info_topic = LaunchConfiguration("camera_info_topic")
    rgbd_topic = LaunchConfiguration("rgbd_topic")
    odom_topic = LaunchConfiguration("odom_topic")
    corrected_odom_topic = LaunchConfiguration("corrected_odom_topic")
    cloud_topic = LaunchConfiguration("cloud_topic")
    corrected_cloud_topic = LaunchConfiguration("corrected_cloud_topic")
    publish_odom_tf = LaunchConfiguration("publish_odom_tf")
    odom_output_rate = LaunchConfiguration("odom_output_rate")
    start_realsense = LaunchConfiguration("start_realsense")
    camera_color_profile = LaunchConfiguration("camera_color_profile")
    camera_depth_profile = LaunchConfiguration("camera_depth_profile")
    camera_frame = LaunchConfiguration("camera_frame")
    publish_camera_tf = LaunchConfiguration("publish_camera_tf")
    lidar_frame = LaunchConfiguration("lidar_frame")
    base_frame = LaunchConfiguration("base_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    map_frame = LaunchConfiguration("map_frame")
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_map_tf = LaunchConfiguration("publish_map_tf")
    database_path = LaunchConfiguration("database_path")
    delete_db = LaunchConfiguration("delete_db")
    mapping = LaunchConfiguration("mapping")
    rtabmap_config = LaunchConfiguration("rtabmap_config")
    qos = LaunchConfiguration("qos")
    wait_for_transform = LaunchConfiguration("wait_for_transform")
    cyclonedds_config = LaunchConfiguration("cyclonedds_config")

    launch_arguments = [
        DeclareLaunchArgument(
            "rgb_topic",
            default_value="/camera/camera/color/image_raw",
            description="RealSense color topic; verify with ros2 topic list.",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="/camera/camera/aligned_depth_to_color/image_raw",
            description="Aligned depth topic; verify with ros2 topic list.",
        ),
        DeclareLaunchArgument(
            "camera_info_topic",
            default_value="/camera/camera/color/camera_info",
            description="CameraInfo matching the color and aligned-depth images.",
        ),
        DeclareLaunchArgument(
            "rgbd_topic",
            default_value="/vslam/rgbd_image",
            description="Synchronized RGBDImage used by RTAB-Map.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/utlidar/robot_odom",
            description="Raw Go2 nav_msgs/Odometry input to the clock bridge.",
        ),
        DeclareLaunchArgument(
            "corrected_odom_topic",
            default_value="/vslam/robot_odom_corrected",
            description="Clock-corrected Odometry input to RTAB-Map.",
        ),
        DeclareLaunchArgument(
            "cloud_topic",
            default_value="/utlidar/cloud_deskewed",
            description="Go2 PointCloud2 in the LiDAR odom frame.",
        ),
        DeclareLaunchArgument(
            "corrected_cloud_topic",
            default_value="/vslam/cloud_corrected",
            description="Clock-corrected LiDAR cloud in odom frame.",
        ),
        DeclareLaunchArgument(
            "odom_output_rate",
            default_value="30.0",
            description="Maximum corrected odometry and TF output rate in Hz.",
        ),
        DeclareLaunchArgument(
            "publish_odom_tf",
            default_value="true",
            description="Publish corrected odom -> base_link TF; disable only if another corrected TF publisher exists.",
        ),
        DeclareLaunchArgument(
            "start_realsense",
            default_value="true",
            description="Start the installed realsense2_camera driver.",
        ),
        DeclareLaunchArgument(
            "camera_color_profile",
            default_value="640,480,15",
            description="RealSense color width,height,fps; verify on the connected camera.",
        ),
        DeclareLaunchArgument(
            "camera_depth_profile",
            default_value="640,480,15",
            description="RealSense depth width,height,fps; verify on the connected camera.",
        ),
        DeclareLaunchArgument(
            "camera_frame",
            default_value="camera_link",
            description="Root frame published by the RealSense driver.",
        ),
        DeclareLaunchArgument(
            "publish_camera_tf",
            default_value="true",
            description=("Publish base_link -> camera_link after all six mount extrinsics have been measured. Leave false if robot_state_publisher owns it."),
        ),
        DeclareLaunchArgument("camera_x", default_value="0.32"),
        DeclareLaunchArgument("camera_y", default_value="0.0"),
        DeclareLaunchArgument("camera_z", default_value="0.12"),
        DeclareLaunchArgument("camera_roll", default_value="0.0"),
        DeclareLaunchArgument("camera_pitch", default_value="0.0"),
        DeclareLaunchArgument("camera_yaw", default_value="0.0"),
        DeclareLaunchArgument(
            "lidar_frame",
            default_value="odom",
            description="Frame in the deskewed cloud header; normally odom.",
        ),
        DeclareLaunchArgument("base_frame", default_value="base_link",
            description="Robot base frame; must match Go2 odometry child_frame_id.",
        ),
        DeclareLaunchArgument(
            "odom_frame",
            default_value="odom",
            description="Go2 odometry parent frame; must match its header.frame_id.",
        ),
        DeclareLaunchArgument(
            "map_frame",
            default_value="map",
            description="Global frame published by RTAB-Map.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "publish_map_tf",
            default_value="true",
            description="Let RTAB-Map publish map -> odom.",
        ),
        DeclareLaunchArgument(
            "database_path",
            default_value="~/proj/ros/src/rtabmap_slam/database/rtabmap_go2_vslam.db",
            description="RGB-D/LiDAR SLAM database path.",
        ),
        DeclareLaunchArgument(
            "delete_db",
            default_value="true",
            description="Delete the database when starting a new mapping session.",
        ),
        DeclareLaunchArgument(
            "mapping",
            default_value="true",
            description="True for mapping; false for localization against the database.",
        ),
        DeclareLaunchArgument(
            "rtabmap_config",
            default_value=default_rtabmap_config,
            description="Parameters for RGB-D synchronization and RGB-D/LiDAR SLAM.",
        ),
        DeclareLaunchArgument(
            "qos",
            default_value="2",
            description="Sensor QoS: 0 system default, 1 reliable, 2 best effort.",
        ),
        DeclareLaunchArgument(
            "wait_for_transform",
            default_value="0.5",
            description="Seconds to wait for camera and odometry transforms.",
        ),
        DeclareLaunchArgument(
            "cyclonedds_config", default_value=default_cyclonedds_config
        ),
    ]

    environment = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("CYCLONEDDS_URI", ["file://", cyclonedds_config]),
    ]

    camera_static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="go2_camera_mount_tf",
        output="screen",
        arguments=[
            "--x", LaunchConfiguration("camera_x"),
            "--y", LaunchConfiguration("camera_y"),
            "--z", LaunchConfiguration("camera_z"),
            "--roll", LaunchConfiguration("camera_roll"),
            "--pitch", LaunchConfiguration("camera_pitch"),
            "--yaw", LaunchConfiguration("camera_yaw"),
            "--frame-id", base_frame,
            "--child-frame-id", camera_frame,
        ],
        condition=IfCondition(publish_camera_tf),
    )

    realsense_node = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="camera",
        name="camera",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "camera_name": "camera",
            "camera_namespace": "camera",
            "base_frame_id": "link",
            "enable_color": True,
            "enable_depth": True,
            # Keep IR disabled and its profile aligned with depth.
            "enable_infra1": False,
            "enable_infra2": False,
            "depth_module.infra_profile": camera_depth_profile,
            "enable_sync": True,
            "align_depth.enable": True,
            "publish_tf": True,
            "pointcloud.enable": False,
            "enable_rgbd": False,
            "rgb_camera.color_profile": camera_color_profile,
            "depth_module.depth_profile": camera_depth_profile,}
        ],
        condition=IfCondition(start_realsense),
    )

    rgbd_sync_node = Node(
        package="rtabmap_sync",
        executable="rgbd_sync",
        name="rgbd_sync",
        namespace="vslam",
        output="screen",
        parameters=[rtabmap_config, {"use_sim_time": use_sim_time}],
        remappings=[
            ("rgb/image", rgb_topic),
            ("depth/image", depth_topic),
            ("rgb/camera_info", camera_info_topic),
            ("rgbd_image", rgbd_topic),
        ],
    )

    odom_tf_node = Node(
        package="go2_rtabmap",
        executable="robot_odom_tf.py",
        name="robot_odom_tf",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "odom_frame": odom_frame,
            "base_frame": base_frame,
            "lidar_frame": lidar_frame,
            "publish_tf": ParameterValue(publish_odom_tf, value_type=bool),
            "output_rate": ParameterValue(odom_output_rate, value_type=float),
        }],
        remappings=[
            ("odom", odom_topic),
            ("odom_corrected", corrected_odom_topic),
            ("cloud", cloud_topic),
            ("cloud_corrected", corrected_cloud_topic),
        ],
    )

    rtabmap_node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=[
            rtabmap_config,
            {
                "use_sim_time": use_sim_time,
                "frame_id": base_frame,
                "map_frame_id": map_frame,
                # Empty selects the Odometry topic instead of TF as the input.
                "odom_frame_id": "",
                "publish_tf": publish_map_tf,
                "database_path": database_path,
                "qos_image": ParameterValue(qos, value_type=int),
                "qos_odom": ParameterValue(qos, value_type=int),
                "qos_scan": ParameterValue(qos, value_type=int),
                "wait_for_transform": ParameterValue(
                    wait_for_transform, value_type=float
                ),
                "Mem/IncrementalMemory": ParameterValue(
                    PythonExpression(
                        ["'true' if '", mapping, "'.lower() == 'true' else 'false'"]
                    ),
                    value_type=str,
                ),
                "Mem/InitWMWithAllNodes": ParameterValue(
                    PythonExpression(
                        ["'false' if '", mapping, "'.lower() == 'true' else 'true'"]
                    ),
                    value_type=str,
                ),
            },
        ],
        arguments=[
            PythonExpression(
                [
                    "'--delete_db_on_start' if '",
                    mapping,
                    "'.lower() == 'true' and '",
                    delete_db,
                    "'.lower() == 'true' else ''",
                ]
            )
        ],
        remappings=[
            ("rgbd_image", rgbd_topic),
            ("odom", corrected_odom_topic),
            ("scan_cloud", corrected_cloud_topic),
        ],
    )


    return LaunchDescription(
        launch_arguments
        + environment
        + [
            camera_static_tf_node,
            realsense_node,
            rgbd_sync_node,
            odom_tf_node,
            rtabmap_node,
        ]
    )

"""Hesai LiDAR RTAB-Map with the same Go2 odometry and mapping as l_utlidar."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("go2_rtabmap")
    config = LaunchConfiguration("rtabmap_config")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    sim_time = LaunchConfiguration("use_sim_time")
    mapping = LaunchConfiguration("mapping")
    delete_db = LaunchConfiguration("delete_db")
    cyclonedds_config = LaunchConfiguration("cyclonedds_config")

    args = [
        DeclareLaunchArgument("start_hesai", default_value="true"),
        DeclareLaunchArgument(
            "hesai_config", default_value="",
            description="Driver config_path; empty uses the Hesai package default.",
        ),
        DeclareLaunchArgument("cloud_topic", default_value="/lidar_points"),
        DeclareLaunchArgument("odom_topic", default_value="/utlidar/robot_odom"),
        DeclareLaunchArgument("corrected_odom_topic", default_value="/rtabmap/robot_odom_corrected"),
        DeclareLaunchArgument("odom_output_rate", default_value="50.0"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument(
            "publish_hesai_tf", default_value="true",
            description="Publish base_link -> hesai_frame from hesai_x..hesai_yaw. Set false if another node owns it.",
        ),
        DeclareLaunchArgument(
            "hesai_frame", default_value="hesai_lidar",
            description="Set to the Hesai PointCloud2 header.frame_id when publishing its mount TF.",
        ),
        # Approximate mount pose, assuming base_link coincides with the Go2 IMU.
        # Verify the values against the physical installation.
        DeclareLaunchArgument("hesai_x", default_value="0.1710"),
        DeclareLaunchArgument("hesai_y", default_value="0.0"),
        DeclareLaunchArgument("hesai_z", default_value="0.0908"),
        DeclareLaunchArgument("hesai_roll", default_value="0.0"),
        DeclareLaunchArgument("hesai_pitch", default_value="0.0"),
        DeclareLaunchArgument("hesai_yaw", default_value="1.5707963"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_map_tf", default_value="true"),
        DeclareLaunchArgument(
            "database_path",
            default_value="~/proj/ros/src/rtabmap_slam/database/rtabmap_go2_hesai.db",
        ),
        DeclareLaunchArgument("mapping", default_value="true"),
        DeclareLaunchArgument("delete_db", default_value="true"),
        DeclareLaunchArgument(
            "rtabmap_config",
            default_value=PathJoinSubstitution([share, "config", "l_hesai_rtabmap.yaml"]),
        ),
        DeclareLaunchArgument("qos", default_value="2"),
        DeclareLaunchArgument("wait_for_transform", default_value="0.5"),
        DeclareLaunchArgument(
            "cyclonedds_config",
            default_value=PathJoinSubstitution([share, "config", "cyclonedds_go2.xml"]),
        ),
    ]

    return LaunchDescription(args + [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("CYCLONEDDS_URI", ["file://", cyclonedds_config]),
        Node(
            package="hesai_ros_driver", executable="hesai_ros_driver_node",
            parameters=[{"config_path": LaunchConfiguration("hesai_config")}],
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_hesai")),
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="go2_hesai_mount_tf", output="screen",
            arguments=[
                "--x", LaunchConfiguration("hesai_x"),
                "--y", LaunchConfiguration("hesai_y"),
                "--z", LaunchConfiguration("hesai_z"),
                "--roll", LaunchConfiguration("hesai_roll"),
                "--pitch", LaunchConfiguration("hesai_pitch"),
                "--yaw", LaunchConfiguration("hesai_yaw"),
                "--frame-id", base_frame,
                "--child-frame-id", LaunchConfiguration("hesai_frame"),
            ],
            condition=IfCondition(LaunchConfiguration("publish_hesai_tf")),
        ),
        # Only Go2 odometry needs its clock corrected; do not apply its offset
        # to a Hesai cloud unless both devices are known to share that clock.
        Node(
            package="go2_rtabmap", executable="robot_odom_tf.py",
            name="robot_odom_tf", output="screen",
            parameters=[{
                "use_sim_time": sim_time,
                "odom_frame": odom_frame,
                "base_frame": base_frame,
                "publish_tf": True,
                "output_rate": ParameterValue(
                    LaunchConfiguration("odom_output_rate"), value_type=float
                ),
            }],
            remappings=[
                ("odom", LaunchConfiguration("odom_topic")),
                ("odom_corrected", LaunchConfiguration("corrected_odom_topic")),
            ],
        ),
        Node(
            package="rtabmap_slam", executable="rtabmap", name="rtabmap",
            namespace="rtabmap", output="screen",
            parameters=[config, {
                "use_sim_time": sim_time,
                "frame_id": base_frame,
                "odom_frame_id": odom_frame,
                "map_frame_id": LaunchConfiguration("map_frame"),
                "publish_tf": LaunchConfiguration("publish_map_tf"),
                "database_path": LaunchConfiguration("database_path"),
                "qos_scan": ParameterValue(LaunchConfiguration("qos"), value_type=int),
                "wait_for_transform": ParameterValue(
                    LaunchConfiguration("wait_for_transform"), value_type=float
                ),
                "Mem/IncrementalMemory": ParameterValue(
                    PythonExpression(["'true' if '", mapping, "'.lower() == 'true' else 'false'"]),
                    value_type=str,
                ),
                "Mem/InitWMWithAllNodes": ParameterValue(
                    PythonExpression(["'false' if '", mapping, "'.lower() == 'true' else 'true'"]),
                    value_type=str,
                ),
            }],
            arguments=[PythonExpression([
                "'--delete_db_on_start' if '", mapping,
                "'.lower() == 'true' and '", delete_db,
                "'.lower() == 'true' else ''",
            ])],
            remappings=[("scan_cloud", LaunchConfiguration("cloud_topic"))],
        ),
    ])

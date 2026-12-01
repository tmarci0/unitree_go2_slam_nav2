"""LiDAR-only RTAB-Map using Unitree deskewed clouds and Go2 odometry."""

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
    cloud_topic = LaunchConfiguration("cloud_topic")
    corrected_cloud_topic = LaunchConfiguration("corrected_cloud_topic")
    filtered_cloud_topic = LaunchConfiguration("filtered_cloud_topic")
    assembled_cloud_topic = LaunchConfiguration("assembled_cloud_topic")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    sim_time = LaunchConfiguration("use_sim_time")
    mapping = LaunchConfiguration("mapping")
    delete_db = LaunchConfiguration("delete_db")
    cyclonedds_config = LaunchConfiguration("cyclonedds_config")

    args = [
        DeclareLaunchArgument("cloud_topic", default_value="/utlidar/cloud_deskewed"),
        DeclareLaunchArgument("corrected_cloud_topic", default_value="/rtabmap/cloud_deskewed_corrected"),
        DeclareLaunchArgument("filtered_cloud_topic", default_value="/rtabmap/cloud_l1_filtered"),
        DeclareLaunchArgument("assembled_cloud_topic", default_value="/rtabmap/cloud_l1_assembled"),
        DeclareLaunchArgument("odom_topic", default_value="/utlidar/robot_odom"),
        DeclareLaunchArgument("corrected_odom_topic", default_value="/rtabmap/robot_odom_corrected"),
        DeclareLaunchArgument("odom_output_rate", default_value="50.0"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument(
            "lidar_frame", default_value="odom",
            description="Frame in the deskewed cloud header; normally odom.",
        ),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
        DeclareLaunchArgument("lidar_mount_frame", default_value="utlidar_lidar"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_map_tf", default_value="true"),
        DeclareLaunchArgument(
            "database_path",
            default_value="~/proj/ros/src/rtabmap_slam/database/rtabmap_go2_lidar.db",
        ),
        DeclareLaunchArgument("mapping", default_value="true"),
        DeclareLaunchArgument("delete_db", default_value="true"),
        DeclareLaunchArgument(
            "rtabmap_config",
            default_value=PathJoinSubstitution([share, "config", "l_utlidar_rtabmap.yaml"]),
        ),
        DeclareLaunchArgument(
            "l1_filter_config",
            default_value=PathJoinSubstitution([share, "config", "l1_cloud_filter.yaml"]),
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
            package="tf2_ros", executable="static_transform_publisher",
            name="go2_lidar_static_tf", output="screen",
            arguments=[
                "--x", "0.28945", "--y", "0.0", "--z", "-0.046825",
                "--roll", "0.0", "--pitch", "2.8782", "--yaw", "0.0",
                "--frame-id", base_frame,
                "--child-frame-id", LaunchConfiguration("lidar_mount_frame"),
            ],
            condition=IfCondition(LaunchConfiguration("publish_lidar_tf")),
        ),
        Node(
            package="go2_rtabmap", executable="robot_odom_tf.py",
            name="robot_odom_tf", output="screen",
            parameters=[{
                "use_sim_time": sim_time,
                "odom_frame": odom_frame,
                "base_frame": base_frame,
                "lidar_frame": lidar_frame,
                "publish_tf": True,
                "output_rate": ParameterValue(
                    LaunchConfiguration("odom_output_rate"), value_type=float
                ),
            }],
            remappings=[
                ("odom", LaunchConfiguration("odom_topic")),
                ("odom_corrected", LaunchConfiguration("corrected_odom_topic")),
                ("cloud", cloud_topic),
                ("cloud_corrected", corrected_cloud_topic),
            ],
        ),
        Node(
            package="go2_rtabmap", executable="l1_cloud_filter.py",
            name="l1_cloud_filter", output="screen",
            parameters=[LaunchConfiguration("l1_filter_config"), {
                "use_sim_time": sim_time,
                "input_topic": corrected_cloud_topic,
                "output_topic": filtered_cloud_topic,
                "lidar_frame": LaunchConfiguration("lidar_mount_frame"),
                "base_frame": base_frame,
            }],
        ),
        Node(
            package="rtabmap_util", executable="point_cloud_assembler",
            name="l1_cloud_assembler", namespace="rtabmap", output="screen",
            parameters=[LaunchConfiguration("l1_filter_config"), {
                "use_sim_time": sim_time,
                "fixed_frame_id": odom_frame,
                "qos": ParameterValue(LaunchConfiguration("qos"), value_type=int),
            }],
            remappings=[
                ("cloud", filtered_cloud_topic),
                ("assembled_cloud", assembled_cloud_topic),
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
            remappings=[("scan_cloud", assembled_cloud_topic)],
        ),
    ])

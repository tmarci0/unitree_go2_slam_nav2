"""RGB-D mapping with RealSense and Go2 odometry, based on 81020c7."""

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
    rgb_topic = LaunchConfiguration("rgb_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    info_topic = LaunchConfiguration("camera_info_topic")
    rgbd_topic = LaunchConfiguration("rgbd_topic")
    odom_topic = LaunchConfiguration("odom_topic")
    corrected_odom_topic = LaunchConfiguration("corrected_odom_topic")
    base_frame = LaunchConfiguration("base_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    map_frame = LaunchConfiguration("map_frame")
    camera_frame = LaunchConfiguration("camera_frame")
    sim_time = LaunchConfiguration("use_sim_time")
    mapping = LaunchConfiguration("mapping")
    delete_db = LaunchConfiguration("delete_db")
    qos = LaunchConfiguration("qos")
    cyclonedds_config = LaunchConfiguration("cyclonedds_config")

    args = [
        DeclareLaunchArgument("rgb_topic", default_value="/camera/camera/color/image_raw"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/camera/aligned_depth_to_color/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera/color/camera_info"),
        DeclareLaunchArgument("rgbd_topic", default_value="/vslam/rgbd_image"),
        DeclareLaunchArgument("odom_topic", default_value="/utlidar/robot_odom"),
        DeclareLaunchArgument("corrected_odom_topic", default_value="/vslam/robot_odom_corrected"),
        DeclareLaunchArgument("odom_output_rate", default_value="30.0"),
        DeclareLaunchArgument("publish_odom_tf", default_value="true"),
        DeclareLaunchArgument("start_realsense", default_value="true"),
        DeclareLaunchArgument("camera_color_profile", default_value="640,480,15"),
        DeclareLaunchArgument("camera_depth_profile", default_value="640,480,15"),
        DeclareLaunchArgument("camera_frame", default_value="camera_link"),
        DeclareLaunchArgument("publish_camera_tf", default_value="true"),
        DeclareLaunchArgument("camera_x", default_value="0.32"),
        DeclareLaunchArgument("camera_y", default_value="0.0"),
        DeclareLaunchArgument("camera_z", default_value="0.12"),
        DeclareLaunchArgument("camera_roll", default_value="0.0"),
        DeclareLaunchArgument("camera_pitch", default_value="0.0"),
        DeclareLaunchArgument("camera_yaw", default_value="0.0"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_map_tf", default_value="true"),
        DeclareLaunchArgument(
            "database_path",
            default_value="~/proj/ros/src/rtabmap_slam/database/rtabmap_go2_realsense.db",
        ),
        DeclareLaunchArgument("delete_db", default_value="true"),
        DeclareLaunchArgument("mapping", default_value="true"),
        DeclareLaunchArgument(
            "rtabmap_config",
            default_value=PathJoinSubstitution([share, "config", "v_realsense_rtabmap.yaml"]),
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
            name="go2_camera_mount_tf", output="screen",
            arguments=[
                "--x", LaunchConfiguration("camera_x"),
                "--y", LaunchConfiguration("camera_y"),
                "--z", LaunchConfiguration("camera_z"),
                "--roll", LaunchConfiguration("camera_roll"),
                "--pitch", LaunchConfiguration("camera_pitch"),
                "--yaw", LaunchConfiguration("camera_yaw"),
                "--frame-id", base_frame, "--child-frame-id", camera_frame,
            ],
            condition=IfCondition(LaunchConfiguration("publish_camera_tf")),
        ),
        Node(
            package="realsense2_camera", executable="realsense2_camera_node",
            namespace="camera", name="camera", output="screen",
            parameters=[{
                "use_sim_time": sim_time,
                "camera_name": "camera", "camera_namespace": "camera",
                "base_frame_id": "link", "enable_color": True, "enable_depth": True,
                "enable_sync": True, "align_depth.enable": True, "publish_tf": True,
                "pointcloud.enable": False, "enable_rgbd": False,
                "rgb_camera.color_profile": LaunchConfiguration("camera_color_profile"),
                "depth_module.depth_profile": LaunchConfiguration("camera_depth_profile"),
                # Keep IR disabled and its profile aligned with depth.
                "enable_infra1": False, "enable_infra2": False,
                "depth_module.infra_profile": LaunchConfiguration("camera_depth_profile"),
            }],
            condition=IfCondition(LaunchConfiguration("start_realsense")),
        ),
        Node(
            package="rtabmap_sync", executable="rgbd_sync", name="rgbd_sync",
            namespace="vslam", output="screen",
            parameters=[config, {"use_sim_time": sim_time}],
            remappings=[
                ("rgb/image", rgb_topic), ("depth/image", depth_topic),
                ("rgb/camera_info", info_topic), ("rgbd_image", rgbd_topic),
            ],
        ),
        Node(
            package="go2_rtabmap", executable="robot_odom_tf.py",
            name="robot_odom_tf", output="screen",
            parameters=[{
                "use_sim_time": sim_time, "odom_frame": odom_frame,
                "base_frame": base_frame,
                "publish_tf": ParameterValue(
                    LaunchConfiguration("publish_odom_tf"), value_type=bool
                ),
                "output_rate": ParameterValue(
                    LaunchConfiguration("odom_output_rate"), value_type=float
                ),
            }],
            remappings=[("odom", odom_topic), ("odom_corrected", corrected_odom_topic)],
        ),
        Node(
            package="rtabmap_slam", executable="rtabmap", name="rtabmap",
            namespace="rtabmap", output="screen",
            parameters=[config, {
                "use_sim_time": sim_time, "frame_id": base_frame,
                "map_frame_id": map_frame, "odom_frame_id": "",
                "publish_tf": LaunchConfiguration("publish_map_tf"),
                "database_path": LaunchConfiguration("database_path"),
                "qos_image": ParameterValue(qos, value_type=int),
                "qos_odom": ParameterValue(qos, value_type=int),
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
            remappings=[("rgbd_image", rgbd_topic), ("odom", corrected_odom_topic)],
        ),
    ])

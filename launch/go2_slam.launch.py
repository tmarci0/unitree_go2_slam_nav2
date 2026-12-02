"""Launch Go2 FAST-LIO, ground-frame SLAM, and optional navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def declare_arguments(config_directory):
    return [
        DeclareLaunchArgument(
            "slam_mode", default_value="localization",
            choices=["mapping", "localization", "none"],
            description="SLAM mode; none runs the sensor and odometry pipeline only."),
        DeclareLaunchArgument(
            "map_file", default_value="",
            description="Localization map path without .posegraph or .data extension."),
        DeclareLaunchArgument(
            "nav2", default_value="true",
            description="Start autonomous navigation."),
        DeclareLaunchArgument(
            "enable_go2_motion", default_value="true",
            description="Start the Go2 motion interface when navigation is enabled."),
        DeclareLaunchArgument(
            "cyclonedds_config",
            default_value=os.path.join(config_directory, "cyclonedds_go2.xml"),
            description="CycloneDDS network configuration."),
        DeclareLaunchArgument(
            "hesai_config", default_value="",
            description="Hesai configuration; empty uses the driver default."),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(config_directory, "fastlio_xt16.yaml"),
            description="FAST-LIO parameters."),
        DeclareLaunchArgument(
            "footprint_config",
            default_value=os.path.join(config_directory, "base_footprint.yaml"),
            description="Ground-frame filtering and height calibration."),
        DeclareLaunchArgument(
            "scan_config",
            default_value=os.path.join(config_directory, "pointcloud_to_laserscan.yaml"),
            description="Point-cloud-to-scan parameters."),
        DeclareLaunchArgument(
            "slam_mapping_config",
            default_value=os.path.join(config_directory, "slam_toolbox_go2_mapping.yaml"),
            description="slam_toolbox mapping parameters."),
        DeclareLaunchArgument(
            "slam_localization_config",
            default_value=os.path.join(config_directory, "slam_toolbox_go2_localization.yaml"),
            description="slam_toolbox localization parameters."),
        DeclareLaunchArgument(
            "slam_start_delay", default_value="5.0",
            description="Delay before starting slam_toolbox, in seconds."),
        DeclareLaunchArgument(
            "nav2_params",
            default_value=os.path.join(config_directory, "nav2_params_go2_dynamic.yaml"),
            description="Nav2 parameters."),
        DeclareLaunchArgument(
            "nav2_bt_xml",
            default_value=os.path.join(
                config_directory, "behavior_trees", "navigate_to_pose_dynamic.xml"),
            description="NavigateToPose behavior tree."),
        DeclareLaunchArgument(
            "nav2_start_delay", default_value="8.0",
            description="Delay before starting Nav2, in seconds."),
        DeclareLaunchArgument(
            "go2_gait", default_value="Agile", description="Go2 gait."),
        DeclareLaunchArgument(
            "go2_max_vx", default_value="0.5",
            description="Forward/backward speed limit, in m/s."),
        DeclareLaunchArgument(
            "go2_max_vy", default_value="0.50",
            description="Lateral speed limit, in m/s."),
        DeclareLaunchArgument(
            "go2_max_vyaw", default_value="0.50",
            description="Yaw rate limit, in rad/s."),
        DeclareLaunchArgument(
            "cmd_vel_timeout", default_value="0.35",
            description="Motion command timeout, in seconds."),
        DeclareLaunchArgument(
            "unitree_sdk_lib", default_value="/path/to/unitree_sdk2/install/lib",
            description="SDK library directory used by slam_motion."),
    ]

def validate_arguments(context):
    slam_mode = LaunchConfiguration("slam_mode").perform(context)
    navigation_enabled = IfCondition(LaunchConfiguration("nav2")).evaluate(context)
    if navigation_enabled and slam_mode == "none":
        raise RuntimeError("Navigation requires slam_mode:=mapping or localization.")
    if slam_mode != "localization":
        return []

    map_file = LaunchConfiguration("map_file").perform(context).strip()
    if not map_file:
        raise RuntimeError("Localization requires map_file:=/path/to/map, without extension.")
    map_file = os.path.abspath(os.path.expanduser(os.path.expandvars(map_file)))
    for extension in (".posegraph", ".data"):
        if not os.path.isfile(map_file + extension):
            raise RuntimeError(f"Localization map file is missing: {map_file}{extension}")
    return [SetLaunchConfiguration("map_file", map_file)]

def sensor_nodes():
    # Loss of either odometry input stops the complete pipeline.
    stop_pipeline = [Shutdown(reason="Critical SLAM node exited.")]
    return [
        Node(
            package="hesai_ros_driver", executable="hesai_ros_driver_node",
            parameters=[{"config_path": LaunchConfiguration("hesai_config")}],
            output="screen", respawn=True, respawn_delay=2.0),
        Node(
            package="imu_ros_bridge", executable="imu_ros_bridge",
            output="screen", on_exit=stop_pipeline),
        Node(
            package="fast_lio", executable="fastlio_mapping",
            parameters=[LaunchConfiguration("fastlio_config")],
            output="screen", on_exit=stop_pipeline),
        Node(
            package="go2_slam", executable="base_footprint_publisher",
            name="base_footprint_publisher",
            parameters=[LaunchConfiguration("footprint_config")],
            output="screen", respawn=True, respawn_delay=2.0),
        Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            parameters=[LaunchConfiguration("scan_config")],
            remappings=[("cloud_in", "/cloud_registered_body"), ("scan", "/scan")],
            output="screen", respawn=True, respawn_delay=2.0),
    ]

def slam_nodes():
    return TimerAction(
        period=LaunchConfiguration("slam_start_delay"),
        actions=[
            Node(
                package="slam_toolbox", executable="localization_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[
                    LaunchConfiguration("slam_localization_config"),
                    {"map_file_name": LaunchConfiguration("map_file")},
                ],
                output="screen", respawn=True, respawn_delay=2.0,
                condition=LaunchConfigurationEquals("slam_mode", "localization")),
            # Restarting mapping would discard the map accumulated in memory.
            Node(
                package="slam_toolbox", executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[LaunchConfiguration("slam_mapping_config")],
                output="screen",
                condition=LaunchConfigurationEquals("slam_mode", "mapping")),
        ],
    )

def navigation_nodes():
    parameters = [LaunchConfiguration("nav2_params")]
    managed_nodes = [
        "controller_server", "planner_server", "behavior_server",
        "bt_navigator", "velocity_smoother",
    ]
    return TimerAction(
        period=LaunchConfiguration("nav2_start_delay"),
        actions=[
            Node(
                package="nav2_controller", executable="controller_server",
                name="controller_server", parameters=parameters,
                remappings=[("cmd_vel", "cmd_vel_nav")], output="screen"),
            Node(
                package="nav2_planner", executable="planner_server",
                name="planner_server", parameters=parameters, output="screen"),
            # Recovery commands retain the direct /cmd_vel route used on main.
            Node(
                package="nav2_behaviors", executable="behavior_server",
                name="behavior_server", parameters=parameters, output="screen"),
            Node(
                package="nav2_bt_navigator", executable="bt_navigator",
                name="bt_navigator",
                parameters=parameters + [
                    {"default_nav_to_pose_bt_xml": LaunchConfiguration("nav2_bt_xml")}],
                output="screen"),
            Node(
                package="nav2_velocity_smoother", executable="velocity_smoother",
                name="velocity_smoother", parameters=parameters,
                remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
                output="screen"),
            Node(
                package="nav2_lifecycle_manager", executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                parameters=[{
                    "use_sim_time": False, "autostart": True, "node_names": managed_nodes,
                }],
                output="screen"),
        ],
    )

def motion_node():
    return Node(
        package="go2_slam", executable="slam_motion", name="slam_motion",
        condition=IfCondition(LaunchConfiguration("enable_go2_motion")),
        output={"stdout": "log", "stderr": ["screen", "log"]},
        # Go2Motion shares the SDK's CycloneDDS library with ROS in this process.
        additional_env={
            "LD_LIBRARY_PATH": [
                LaunchConfiguration("unitree_sdk_lib"), ":",
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ],
        },
        parameters=[{
            "enable_motion": ParameterValue(
                LaunchConfiguration("enable_go2_motion"), value_type=bool),
            "cmd_vel_topic": "/cmd_vel",
            "gait": LaunchConfiguration("go2_gait"),
            "max_vx": ParameterValue(LaunchConfiguration("go2_max_vx"), value_type=float),
            "max_vy": ParameterValue(LaunchConfiguration("go2_max_vy"), value_type=float),
            "max_vyaw": ParameterValue(LaunchConfiguration("go2_max_vyaw"), value_type=float),
            "cmd_vel_timeout": ParameterValue(
                LaunchConfiguration("cmd_vel_timeout"), value_type=float),
        }],
    )

def generate_launch_description():
    config_directory = os.path.join(get_package_share_directory("go2_slam"), "config")
    environment = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI", ["file://", LaunchConfiguration("cyclonedds_config")]),
    ]
    navigation = GroupAction(
        condition=IfCondition(LaunchConfiguration("nav2")),
        actions=[navigation_nodes(), motion_node()],
    )
    return LaunchDescription(
        declare_arguments(config_directory)
        + [OpaqueFunction(function=validate_arguments)]
        + environment
        + sensor_nodes()
        + [slam_nodes(), navigation]
    )

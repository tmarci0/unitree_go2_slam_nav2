"""Select one of the four RTAB-Map pipelines."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pipeline = LaunchConfiguration("pipeline")

    return LaunchDescription([
        DeclareLaunchArgument(
            "pipeline",
            default_value="vl_rtabmap_slam",
            choices=["vl_rtabmap_slam", "v_realsense", "l_utlidar", "l_hesai"],
            description="RTAB-Map pipeline to launch.",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("go2_rtabmap"),
                    "launch",
                    [pipeline, ".launch.py"],
                ])
            )
        ),
    ])

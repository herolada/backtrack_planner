import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("backtrack_planner"), "config", "backtrack_planner.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("map_frame", default_value="FP_ENU0"),
        DeclareLaunchArgument("robot_frame", default_value="base_link"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="backtrack_planner",
            executable="backtrack_planner_node",
            name="backtrack_planner",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                {
                    "map_frame": LaunchConfiguration("map_frame"),
                    "robot_frame": LaunchConfiguration("robot_frame"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                },
            ],
        ),
    ])

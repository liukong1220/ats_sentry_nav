from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                description="MINCO/JPS/足迹安全参数 YAML 的路径（如 ats_sentry_bringup/params/node_params.yaml）。",
            ),
            Node(
                package="minco_planner",
                executable="minco_planner_node",
                name="minco_planner",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )

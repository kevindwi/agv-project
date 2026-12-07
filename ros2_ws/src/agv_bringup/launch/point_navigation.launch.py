"""Launch file opsional untuk navigasi titik-ke-titik (P2P) berbasis /goal_pose RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("agv_bringup")
    control_config = os.path.join(bringup_share, "config", "control.yaml")

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Jalankan RViz2 untuk mengirim 2D Goal Pose",
    )

    goal_follower_node = Node(
        package="agv_control",
        executable="goal_follower_node",
        name="goal_follower_node",
        output="screen",
        parameters=[control_config],
    )

    rviz_config = os.path.expanduser("~/dev/agv-project/ros2_ws/line_tracker.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config] if os.path.exists(rviz_config) else [],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([use_rviz_arg, goal_follower_node, rviz_node])

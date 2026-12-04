"""Master launch file AGV: menyalakan hardware, navigasi, misi, joystick, dan cmd_vel multiplexer."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("agv_bringup")
    nav_share = get_package_share_directory("agv_navigation")
    mission_share = get_package_share_directory("agv_mission")

    core_launch = os.path.join(bringup_share, "launch", "agv_core.launch.py")
    joy_config = os.path.join(bringup_share, "config", "joy_params.yaml")
    nav_config = os.path.join(nav_share, "config", "pid_params.yaml")
    mission_config = os.path.join(mission_share, "config", "route_scenario.yaml")

    use_imu_arg = DeclareLaunchArgument(
        "use_imu",
        default_value="true",
        description="Aktifkan node pembaca IMU BNO055 pada ESP32-S3",
    )
    use_joy_arg = DeclareLaunchArgument(
        "use_joy",
        default_value="true",
        description="Aktifkan node joystick Rexus Asta GX150 V2",
    )

    # scoped=True penting agar argumen use_joy="false" di agv_core tidak menimpa use_joy di file ini!
    core_nodes = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(core_launch),
                launch_arguments={
                    "use_imu": LaunchConfiguration("use_imu"),
                    "use_joy": "false",
                }.items(),
            )
        ],
    )

    odometry_node = Node(
        package="agv_navigation",
        executable="odometry_node",
        name="odometry_node",
        output="screen",
        parameters=[nav_config],
    )

    line_follower_node = Node(
        package="agv_navigation",
        executable="line_follower_node",
        name="line_follower_node",
        output="screen",
        parameters=[nav_config, {"cmd_vel_topic": "/cmd_vel_auto"}],
    )

    aruco_detector_node = Node(
        package="agv_mission",
        executable="aruco_detector_node",
        name="aruco_detector_node",
        output="screen",
        parameters=[mission_config],
    )

    mission_controller_node = Node(
        package="agv_mission",
        executable="mission_controller_node",
        name="mission_controller_node",
        output="screen",
        parameters=[mission_config],
    )

    cmd_vel_mux_node = Node(
        package="agv_bringup",
        executable="cmd_vel_mux_node",
        name="cmd_vel_mux_node",
        output="screen",
        parameters=[{"initial_mode": "IDLE"}],
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[joy_config],
        condition=IfCondition(LaunchConfiguration("use_joy")),
    )

    # Fallback teleop jika backend Dashboard tidak aktif; otomatis mengalah saat agv_dashboard_bridge aktif
    joy_teleop_node = Node(
        package="agv_bringup",
        executable="joy_teleop_node",
        name="joy_teleop_node",
        output="screen",
        parameters=[joy_config, {"cmd_vel_topic": "/cmd_vel_joy"}],
        condition=IfCondition(LaunchConfiguration("use_joy")),
    )

    return LaunchDescription([
        use_imu_arg,
        use_joy_arg,
        core_nodes,
        odometry_node,
        line_follower_node,
        aruco_detector_node,
        mission_controller_node,
        cmd_vel_mux_node,
        joy_node,
        joy_teleop_node,
    ])

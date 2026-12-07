"""Master launch file AGV v2: hardware + unified perception + supervisor/mux/motion + mission."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("agv_bringup")
    core_launch = os.path.join(bringup_share, "launch", "agv_core.launch.py")
    control_config = os.path.join(bringup_share, "config", "control.yaml")
    mission_config = os.path.join(bringup_share, "config", "mission.yaml")
    graph_config = os.path.join(bringup_share, "config", "track_graph.yaml")

    use_imu_arg = DeclareLaunchArgument(
        "use_imu",
        default_value="true",
        description="Aktifkan IMU BNO055 ESP32-S3",
    )
    use_joy_arg = DeclareLaunchArgument(
        "use_joy",
        default_value="true",
        description="Aktifkan joy_node gamepad Rexus Asta GX150 V2",
    )

    core_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(core_launch),
        launch_arguments={
            "use_imu": LaunchConfiguration("use_imu"),
            "use_joy": LaunchConfiguration("use_joy"),
        }.items(),
    )

    vision_node = Node(
        package="agv_perception",
        executable="vision_node",
        name="vision_node",
        output="screen",
        parameters=[control_config],
    )

    supervisor_node = Node(
        package="agv_control",
        executable="agv_supervisor_node",
        name="agv_supervisor_node",
        output="screen",
        parameters=[control_config],
    )

    mux_node = Node(
        package="agv_control",
        executable="cmd_vel_mux_node",
        name="cmd_vel_mux_node",
        output="screen",
        parameters=[control_config],
    )

    motion_node = Node(
        package="agv_control",
        executable="motion_controller_node",
        name="motion_controller_node",
        output="screen",
        parameters=[control_config],
    )

    mission_node = Node(
        package="agv_mission",
        executable="mission_node",
        name="mission_node",
        output="screen",
        parameters=[mission_config, {"graph_config_path": graph_config}],
    )

    return LaunchDescription(
        [
            use_imu_arg,
            use_joy_arg,
            core_include,
            vision_node,
            supervisor_node,
            mux_node,
            motion_node,
            mission_node,
        ]
    )

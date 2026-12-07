"""Launch file hardware inti: kamera, base driver Mega, IMU ESP32-S3, odometri, & joy_node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("agv_bringup")
    hw_config = os.path.join(bringup_share, "config", "hardware.yaml")

    use_imu_arg = DeclareLaunchArgument(
        "use_imu",
        default_value="true",
        description="Aktifkan imu_bridge_node untuk ESP32-S3 BNO055",
    )
    use_joy_arg = DeclareLaunchArgument(
        "use_joy",
        default_value="true",
        description="Aktifkan joy_node untuk gamepad Rexus Asta GX150 V2",
    )

    camera_node = Node(
        package="agv_hardware",
        executable="camera_node",
        name="camera_node",
        output="screen",
        parameters=[hw_config],
    )

    base_driver_node = Node(
        package="agv_hardware",
        executable="base_driver_node",
        name="base_driver_node",
        output="screen",
        parameters=[hw_config],
    )

    imu_bridge_node = Node(
        package="agv_hardware",
        executable="imu_bridge_node",
        name="imu_bridge_node",
        output="screen",
        parameters=[hw_config],
        condition=IfCondition(LaunchConfiguration("use_imu")),
    )

    odometry_node = Node(
        package="agv_hardware",
        executable="odometry_node",
        name="odometry_node",
        output="screen",
        parameters=[hw_config],
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[hw_config],
        condition=IfCondition(LaunchConfiguration("use_joy")),
    )

    return LaunchDescription(
        [
            use_imu_arg,
            use_joy_arg,
            camera_node,
            base_driver_node,
            imu_bridge_node,
            odometry_node,
            joy_node,
        ]
    )

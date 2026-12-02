import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("agv_bringup")
    camera_config = os.path.join(pkg_share, "config", "camera_params.yaml")
    robot_config = os.path.join(pkg_share, "config", "robot_params.yaml")
    imu_config = os.path.join(pkg_share, "config", "imu_params.yaml")
    joy_config = os.path.join(pkg_share, "config", "joy_params.yaml")

    use_imu_arg = DeclareLaunchArgument(
        "use_imu",
        default_value="true",
        description="Aktifkan node pembaca IMU BNO055 pada ESP32",
    )

    use_joy_arg = DeclareLaunchArgument(
        "use_joy",
        default_value="true",
        description="Aktifkan joy_node & teleop untuk dongle gamepad Rexus Asta GX150 V2",
    )

    camera_node = Node(
        package="agv_bringup",
        executable="camera_node",
        name="camera_node",
        output="screen",
        parameters=[camera_config],
    )

    serial_bridge_node = Node(
        package="agv_bringup",
        executable="serial_bridge_node",
        name="serial_bridge_node",
        output="screen",
        parameters=[robot_config],
    )

    imu_bridge_node = Node(
        package="agv_bringup",
        executable="imu_bridge_node",
        name="imu_bridge_node",
        output="screen",
        parameters=[imu_config],
        condition=IfCondition(LaunchConfiguration("use_imu")),
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[joy_config],
        condition=IfCondition(LaunchConfiguration("use_joy")),
    )

    joy_teleop_node = Node(
        package="agv_bringup",
        executable="joy_teleop_node",
        name="joy_teleop_node",
        output="screen",
        parameters=[joy_config],
        condition=IfCondition(LaunchConfiguration("use_joy")),
    )

    return LaunchDescription([
        use_imu_arg,
        use_joy_arg,
        camera_node,
        serial_bridge_node,
        imu_bridge_node,
        joy_node,
        joy_teleop_node,
    ])

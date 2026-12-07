"""Helper visualisasi bentuk fisik 3D robot di RViz."""

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def create_robot_markers(
    stamp, base_frame_id: str, wheel_separation: float, wheel_diameter: float
) -> MarkerArray:
    """Buat marker sasis, panah arah hadap, dan dua roda penggerak untuk RViz."""
    marker_array = MarkerArray()

    chassis = Marker()
    chassis.header.stamp = stamp
    chassis.header.frame_id = base_frame_id
    chassis.ns = "robot_model"
    chassis.id = 0
    chassis.type = Marker.CUBE
    chassis.action = Marker.ADD
    chassis.pose.position.z = 0.08
    chassis.pose.orientation.w = 1.0
    chassis.scale.x = 0.50
    chassis.scale.y = 0.45
    chassis.scale.z = 0.12
    chassis.color.r = 0.1
    chassis.color.g = 0.5
    chassis.color.b = 0.9
    chassis.color.a = 0.75
    marker_array.markers.append(chassis)

    heading_arrow = Marker()
    heading_arrow.header.stamp = stamp
    heading_arrow.header.frame_id = base_frame_id
    heading_arrow.ns = "robot_heading"
    heading_arrow.id = 1
    heading_arrow.type = Marker.ARROW
    heading_arrow.action = Marker.ADD
    p_start = Point(x=0.0, y=0.0, z=0.16)
    p_end = Point(x=0.35, y=0.0, z=0.16)
    heading_arrow.points = [p_start, p_end]
    heading_arrow.scale.x = 0.04
    heading_arrow.scale.y = 0.08
    heading_arrow.scale.z = 0.08
    heading_arrow.color.r = 1.0
    heading_arrow.color.g = 0.85
    heading_arrow.color.b = 0.0
    heading_arrow.color.a = 1.0
    marker_array.markers.append(heading_arrow)

    for marker_id, y_pos in ((2, wheel_separation / 2.0), (3, -wheel_separation / 2.0)):
        wheel = Marker()
        wheel.header.stamp = stamp
        wheel.header.frame_id = base_frame_id
        wheel.ns = "robot_wheels"
        wheel.id = marker_id
        wheel.type = Marker.CYLINDER
        wheel.action = Marker.ADD
        wheel.pose.position.y = y_pos
        wheel.pose.position.z = wheel_diameter / 2.0
        wheel.pose.orientation.x = 0.7071
        wheel.pose.orientation.w = 0.7071
        wheel.scale.x = wheel_diameter
        wheel.scale.y = wheel_diameter
        wheel.scale.z = 0.05
        wheel.color.r = 0.15
        wheel.color.g = 0.15
        wheel.color.b = 0.15
        wheel.color.a = 1.0
        marker_array.markers.append(wheel)

    return marker_array

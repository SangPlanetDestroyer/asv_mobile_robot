#!/usr/bin/env python3
"""Everything RViz needs that the simulation and the controller do not publish as RViz types.

Frame `field` is the field (world) frame: the world file's coordinates, the same ones the gate
table and the controller use. Published here:

  TF  field -> base_link        from /asv/pose_estimate, the pose the controller believes
  /asv/path/estimated           trail of that pose
  /asv/path/wheel_odom          trail of the raw wheel odometry mapped into the field frame; the gap to
                                the trail above is the drift the IMU heading removes
  /asv/course_markers           gates G01-G13, photo stops, boxes, dock (latched)
  /asv/status_marker            text above the robot: mission step, follow mode

The controller itself publishes /asv/pose_estimate and /asv/plan_path (the path it is following).
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from asv_course_markers import course_marker_specs
from asv_mission_plan import yaw_to_quaternion

FRAME = "field"
MARKER_TYPES = {
    "sphere": Marker.SPHERE,
    "cube": Marker.CUBE,
    "cylinder": Marker.CYLINDER,
    "arrow": Marker.ARROW,
    "text": Marker.TEXT_VIEW_FACING,
}


def spec_to_marker(spec, stamp):
    marker = Marker()
    marker.header.frame_id = FRAME
    marker.header.stamp = stamp
    marker.ns = spec["ns"]
    marker.id = spec["id"]
    marker.type = MARKER_TYPES[spec["type"]]
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    if "position" in spec:
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = spec["position"]
    if "points" in spec:
        from geometry_msgs.msg import Point

        marker.points = [Point(x=p[0], y=p[1], z=p[2]) for p in spec["points"]]
    marker.scale.x, marker.scale.y, marker.scale.z = spec["scale"]
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = spec["color"]
    if "text" in spec:
        marker.text = spec["text"]
    return marker


def odom_to_field(spawn_pose, origin, x, y, yaw):
    """Wheel odometry (frame of the robot's start) -> field frame, like the controller does."""
    spawn_x, spawn_y, spawn_yaw = spawn_pose
    local_x, local_y = x - origin[0], y - origin[1]
    return (
        spawn_x + math.cos(spawn_yaw) * local_x - math.sin(spawn_yaw) * local_y,
        spawn_y + math.sin(spawn_yaw) * local_x + math.cos(spawn_yaw) * local_y,
        spawn_yaw + yaw - origin[2],
    )


class AsvRvizPublisher(Node):
    def __init__(self):
        super().__init__("asv_rviz_publisher")
        self.declare_parameter("spawn_pose", [-4.47, -11.0, 1.5708])
        self.declare_parameter("field", "left")
        self.declare_parameter("path_min_step", 0.05)
        self.declare_parameter("path_max_points", 6000)
        self.spawn_pose = tuple(float(v) for v in self.get_parameter("spawn_pose").value)
        self.field = str(self.get_parameter("field").value)
        self.min_step = float(self.get_parameter("path_min_step").value)
        self.max_points = int(self.get_parameter("path_max_points").value)

        self.tf_broadcaster = TransformBroadcaster(self)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/asv/course_markers", latched)
        self.estimated_pub = self.create_publisher(Path, "/asv/path/estimated", 1)
        self.wheel_pub = self.create_publisher(Path, "/asv/path/wheel_odom", 1)
        self.status_pub = self.create_publisher(Marker, "/asv/status_marker", 1)

        self.estimated = Path()
        self.estimated.header.frame_id = FRAME
        self.wheel = Path()
        self.wheel.header.frame_id = FRAME
        self.odom_origin = None
        self.last_pose = None
        self.status = {}

        self.create_subscription(PoseStamped, "/asv/pose_estimate", self.on_pose, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/asv/monitoring", self.on_monitoring, 10)
        self.create_timer(0.5, self.publish_paths)
        self.create_timer(5.0, self.publish_course)
        self.publish_course()

    def publish_course(self):
        stamp = self.get_clock().now().to_msg()
        array = MarkerArray()
        array.markers = [spec_to_marker(spec, stamp) for spec in course_marker_specs(self.field)]
        self.marker_pub.publish(array)

    def on_pose(self, message):
        transform = TransformStamped()
        transform.header = message.header
        transform.header.frame_id = FRAME
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = message.pose.position.x
        transform.transform.translation.y = message.pose.position.y
        transform.transform.rotation = message.pose.orientation
        self.tf_broadcaster.sendTransform(transform)
        self.last_pose = message
        self.append(self.estimated, message.header.stamp, message.pose.position.x,
                    message.pose.position.y, message.pose.orientation)

    def on_odom(self, message):
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.odom_origin is None:
            self.odom_origin = (position.x, position.y, yaw)
        x, y, field_yaw = odom_to_field(self.spawn_pose, self.odom_origin, position.x, position.y, yaw)
        orientation = type(q)()
        orientation.x, orientation.y, orientation.z, orientation.w = yaw_to_quaternion(field_yaw)
        self.append(self.wheel, message.header.stamp, x, y, orientation)

    def append(self, path, stamp, x, y, orientation):
        if path.poses:
            last = path.poses[-1].pose.position
            if math.hypot(x - last.x, y - last.y) < self.min_step:
                return
        pose = PoseStamped()
        pose.header.frame_id = FRAME
        pose.header.stamp = stamp
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation = orientation
        path.poses.append(pose)
        if len(path.poses) > self.max_points:
            del path.poses[: len(path.poses) - self.max_points]

    def publish_paths(self):
        stamp = self.get_clock().now().to_msg()
        for path, publisher in ((self.estimated, self.estimated_pub), (self.wheel, self.wheel_pub)):
            path.header.stamp = stamp
            publisher.publish(path)
        if self.last_pose is None:
            return
        marker = Marker()
        marker.header.frame_id = FRAME
        marker.header.stamp = stamp
        marker.ns = "status"
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = self.last_pose.pose.position.x
        marker.pose.position.y = self.last_pose.pose.position.y
        marker.pose.position.z = 1.0
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.5
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.12, 0.12, 0.14, 1.0
        marker.text = f"{self.status.get('mission_step', '-')} | {self.status.get('follow_mode', '-')}"
        self.status_pub.publish(marker)

    def on_monitoring(self, message):
        self.status = dict(item.split("=", 1) for item in message.data.split(";") if "=" in item)


def main(args=None):
    rclpy.init(args=args)
    node = AsvRvizPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

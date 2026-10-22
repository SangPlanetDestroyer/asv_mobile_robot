#!/usr/bin/env python3

import math
import json
from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String

from asv_field_layout import field_dock_stop, get_field
from asv_gate_checkpoint import GateCheckpointTracker, GateState
from asv_mission_plan import (
    DOCK_APPROACH_DISTANCE,
    bearing_to,
    box_centering_command,
    StallDetector,
    dock_line_command,
    docking_aim,
    dock_progress,
    docking_command,
    face_command,
    heading_hold_command,
    pick_box,
    yaw_to_quaternion,
)
from asv_pair_follower import PairFollower, gate_guidance, gate_path, polyline_carrot
from asv_dead_reckoning import ImuDeadReckoner


class MissionState(Enum):
    WAIT_FOR_SENSORS = "WAIT_FOR_SENSORS"
    FOLLOW_ROUTE = "FOLLOW_ROUTE"
    SURFACE_IMAGING = "SURFACE_IMAGING"
    UNDERWATER_IMAGING = "UNDERWATER_IMAGING"
    DOCKING = "DOCKING"
    FINISHED = "FINISHED"
    FAIL_SAFE = "FAIL_SAFE"


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_angle_prefer_left(angle):
    normalized = normalize_angle(angle)
    if abs(abs(normalized) - math.pi) <= 0.1:
        return math.pi
    return normalized


def project_onto_segment(position, start, end):
    segment_x = end[0] - start[0]
    segment_y = end[1] - start[1]
    length_squared = segment_x * segment_x + segment_y * segment_y
    if length_squared == 0.0:
        projection = start
        fraction = 0.0
    else:
        fraction = clamp(
            ((position[0] - start[0]) * segment_x + (position[1] - start[1]) * segment_y)
            / length_squared,
            0.0,
            1.0,
        )
        projection = (
            start[0] + fraction * segment_x,
            start[1] + fraction * segment_y,
        )
    distance = math.hypot(position[0] - projection[0], position[1] - projection[1])
    return projection, distance


def find_lookahead_target(position, waypoints, route_index, lookahead):
    if route_index == 0:
        path = [position, *waypoints]
    else:
        path = waypoints[route_index - 1 :]

    if len(path) < 2:
        return waypoints[-1], 0.0

    candidate_segments = range(min(len(path) - 1, 3))
    best_segment = 0
    best_projection = path[0]
    best_distance = float("inf")
    best_cross_track = 0.0

    for segment_index in candidate_segments:
        start = path[segment_index]
        end = path[segment_index + 1]
        projection, distance = project_onto_segment(position, start, end)
        if distance < best_distance:
            segment_x = end[0] - start[0]
            segment_y = end[1] - start[1]
            segment_length = math.hypot(segment_x, segment_y)
            cross = segment_x * (position[1] - projection[1]) - segment_y * (
                position[0] - projection[0]
            )
            best_segment = segment_index
            best_projection = projection
            best_distance = distance
            best_cross_track = cross / segment_length if segment_length else 0.0

    target = best_projection
    remaining = lookahead
    for segment_index in range(best_segment, len(path) - 1):
        start = target if segment_index == best_segment else path[segment_index]
        end = path[segment_index + 1]
        segment_length = math.hypot(end[0] - start[0], end[1] - start[1])
        if segment_length >= remaining and segment_length > 0.0:
            ratio = remaining / segment_length
            target = (
                start[0] + ratio * (end[0] - start[0]),
                start[1] + ratio * (end[1] - start[1]),
            )
            return target, best_cross_track
        remaining -= segment_length
        target = end

    return path[-1], best_cross_track


def compute_drive_command(
    cruise_speed,
    speed_scale,
    distance,
    lookahead,
    heading_error,
    angular_velocity,
    max_angular_speed,
    turn_in_place_threshold,
):
    if abs(heading_error) > turn_in_place_threshold:
        angular_command = clamp(
            2.0 * heading_error - 0.15 * angular_velocity,
            -max_angular_speed,
            max_angular_speed,
        )
        return 0.0, angular_command

    if distance < lookahead:
        speed_scale *= clamp(distance / lookahead, 0.25, 1.0)
    linear_speed = cruise_speed * speed_scale
    angular_command = clamp(
        2.0 * linear_speed * math.sin(heading_error) / max(distance, 0.1)
        - 0.15 * angular_velocity,
        -max_angular_speed,
        max_angular_speed,
    )
    return linear_speed, angular_command


def gate_navigation_target(
    gate,
    gate_state,
    pass_tracking=False,
    approach_distance=3.5,
    exit_distance=1.2,
):
    center_x = (gate["red"][0] + gate["green"][0]) / 2.0
    center_y = (gate["red"][1] + gate["green"][1]) / 2.0
    direction_x, direction_y = gate["direction"]

    if gate_state == GateState.SEARCH:
        offset = -approach_distance
    elif gate_state == GateState.DRIVE and pass_tracking:
        offset = exit_distance
    elif gate_state == GateState.DRIVE:
        offset = 0.0
    else:
        return None

    return (
        center_x + direction_x * offset,
        center_y + direction_y * offset,
    )


def pair_order_correction_turn(scan_direction, scan_speed=0.25):
    return -scan_speed if scan_direction > 0 else scan_speed


def unmatched_color_search_turn(color, scan_speed=0.25, left_color="red"):
    """Turn toward the missing partner: right when the left-color ball is alone, else left."""
    if color is None:
        return None
    return -scan_speed if color == left_color else scan_speed


def gate_search_turn(
    gate,
    heading,
    angular_velocity,
    scan_direction,
    scanning,
    scan_offset=0.0,
    heading_delta=0.0,
    sweep_limit=math.pi,
    scan_speed=0.25,
    max_angular_speed=1.2,
):
    direction_x, direction_y = gate["direction"]
    gate_heading = math.atan2(direction_y, direction_x)
    scan_start_offset = -scan_direction * sweep_limit
    scan_start_heading = gate_heading + scan_start_offset
    heading_error = normalize_angle_prefer_left(scan_start_heading - heading)
    if not scanning and abs(heading_error) > 0.08:
        return (
            clamp(
                2.0 * heading_error - 0.15 * angular_velocity,
                -max_angular_speed,
                max_angular_speed,
            ),
            scan_direction,
            False,
            0.0,
        )

    if scanning:
        scan_offset += heading_delta
    else:
        scanning = True
        scan_offset = scan_start_offset

    if scan_direction > 0 and scan_offset >= sweep_limit:
        scan_direction = -1
    elif scan_direction < 0 and scan_offset <= -sweep_limit:
        scan_direction = 1
    return scan_direction * scan_speed, scan_direction, scanning, scan_offset


class AsvMissionController(Node):
    def __init__(self):
        super().__init__("asv_mission_controller")

        self.declare_parameter("waypoints", [
            -4.8, -8.0, -5.8, -4.0, -4.7, 0.5,
            -8.0, 5.7, -14.5, 7.9, -20.0, 7.8,
            -25.0, 3.0, -26.7, -2.0, -25.0, -7.5,
            -22.0, -10.8, -16.0, -11.5, -10.0, -11.5,
            -6.0, -11.0, -4.47, -11.0,
        ])
        self.declare_parameter("surface_imaging_pose", [-22.0, -10.8])
        self.declare_parameter("underwater_imaging_pose", [-25.0, -7.5])
        self.declare_parameter("docking_pose", [-4.47, -11.0])
        self.declare_parameter("lookahead_distance", 1.2)
        self.declare_parameter("gate_staging_tolerance", 1.0)
        self.declare_parameter("cruise_speed", 0.7743)
        self.declare_parameter("max_angular_speed", 1.2368)
        self.declare_parameter("pair_steering_gain", 1.8827)
        self.declare_parameter("pair_pass_range", 2.8508)
        self.declare_parameter("route_guidance", False)
        # with route guidance: a lone ball farther than this (m) does not stop the robot to turn in place
        self.declare_parameter("unmatched_turn_range", 3.0)
        self.declare_parameter("use_imu_heading", False)
        self.declare_parameter("imaging_mission", True)
        self.declare_parameter("dock_stop_gap", 0.20)
        self.declare_parameter("photo_settle_time", 0.8)
        self.declare_parameter("photo_timeout", 4.0)
        self.declare_parameter("imaging_center_timeout", 8.0)
        self.declare_parameter("route_approach_distance", 4.0439)
        self.declare_parameter("route_pass_margin", 0.3)
        self.declare_parameter("route_pass_lateral", 2.5)
        self.declare_parameter("pair_exit_clearance", -0.1987)
        self.declare_parameter("search_turn_direction", 1.0)
        self.declare_parameter("turn_in_place_threshold", 0.35)
        self.declare_parameter("geofence", [-28.5, 28.5, -13.5, 13.5])
        self.declare_parameter("sensor_timeout", 1.0)
        self.declare_parameter("mission_timeout", 900.0)
        self.declare_parameter("imaging_hold_time", 3.0)
        self.declare_parameter("docking_hold_time", 4.0)
        self.declare_parameter("require_vision_for_tasks", False)
        self.declare_parameter("expected_gate_count", 10)
        self.declare_parameter("spawn_pose", [-4.47, -11.0, 1.5708])
        self.declare_parameter("field", "left")  # left | right: gate tables and the color side

        self.waypoints = self._pair_parameter("waypoints")
        self.surface_pose = self._pair_parameter("surface_imaging_pose")[0]
        self.underwater_pose = self._pair_parameter("underwater_imaging_pose")[0]
        self.docking_pose = self._pair_parameter("docking_pose")[0]
        self.lookahead = self.get_parameter("lookahead_distance").value
        self.gate_staging_tolerance = self.get_parameter("gate_staging_tolerance").value
        self.cruise_speed = self.get_parameter("cruise_speed").value
        self.max_angular_speed = self.get_parameter("max_angular_speed").value
        self.turn_in_place_threshold = self.get_parameter("turn_in_place_threshold").value
        self.geofence = self.get_parameter("geofence").value
        self.sensor_timeout = self.get_parameter("sensor_timeout").value
        self.mission_timeout = self.get_parameter("mission_timeout").value
        self.imaging_hold_time = self.get_parameter("imaging_hold_time").value
        self.docking_hold_time = self.get_parameter("docking_hold_time").value
        self.require_vision_for_tasks = self.get_parameter("require_vision_for_tasks").value
        spawn_pose = list(self.get_parameter("spawn_pose").value)
        if len(spawn_pose) != 3:
            raise ValueError("Parameter spawn_pose harus berisi x,y,yaw")
        self.spawn_pose = tuple(float(value) for value in spawn_pose)
        self.field = get_field(self.get_parameter("field").value)
        self.dock = self.field["dock"]
        self.imaging_targets = self.field["imaging_targets"]
        self.gate_tracker = GateCheckpointTracker(
            expected_gate_count=self.get_parameter("expected_gate_count").value,
            expected_gates=self.field["gates"],
            left_color=self.field["left_color"],
        )

        self.use_imu_heading = (
            bool(self.get_parameter("use_imu_heading").value)
            or bool(self.get_parameter("route_guidance").value)
        )
        self.imu_yaw = None
        self.imu_yaw_origin = None
        self.dead_reckoner = ImuDeadReckoner(*self.spawn_pose)
        self.state = MissionState.WAIT_FOR_SENSORS
        self.position = None
        self.heading = 0.0
        self.odom_origin = None
        self.odom_heading_origin = None
        self.angular_velocity = 0.0
        self.last_odom_time = None
        self.last_image_time = None
        self.last_vision_time = None
        self.vision_detections = {}
        self.mission_start_time = None
        self.state_start_time = None
        self.route_index = 0
        self.imaging_pose_reached = False
        self.cross_track_error = 0.0
        self.heading_error = 0.0
        self.target_distance = 0.0
        self.pair_follower = PairFollower(
            cruise_speed=self.cruise_speed,
            max_angular_speed=self.max_angular_speed,
            steering_gain=self.get_parameter("pair_steering_gain").value,
            pass_range=self.get_parameter("pair_pass_range").value,
            exit_clearance=self.get_parameter("pair_exit_clearance").value,
            search_turn_direction=self.get_parameter("search_turn_direction").value,
            left_color=self.field["left_color"],
            unmatched_turn_range=self.get_parameter("unmatched_turn_range").value,
        )
        self.route_guidance = bool(self.get_parameter("route_guidance").value)
        self.route_approach_distance = self.get_parameter("route_approach_distance").value
        self.route = tuple(self.field["gates"][: self.gate_tracker.expected_gate_count])
        self.route_pass_margin = self.get_parameter("route_pass_margin").value
        self.route_pass_lateral = self.get_parameter("route_pass_lateral").value
        self.route_next = 0
        # Photographing the boxes and docking after the last gate (needs route guidance).
        self.imaging_mission = self.route_guidance and bool(
            self.get_parameter("imaging_mission").value
        )
        self.dock_stop_gap = self.get_parameter("dock_stop_gap").value
        self.dock_stop = field_dock_stop(self.field, self.dock_stop_gap)
        self.photo_settle_time = self.get_parameter("photo_settle_time").value
        self.photo_timeout = self.get_parameter("photo_timeout").value
        self.imaging_center_timeout = self.get_parameter("imaging_center_timeout").value
        self.vision_boxes = {}
        self.mission_active = False
        self.imaging_index = 0
        self.imaging_step = "travel"
        self.imaging_wp = 0
        self.imaging_step_start = 0.0
        self.centered_since = None
        self.photo_requested = False
        self.photo_request_time = 0.0
        self.photo_result = None
        self.photos = []
        self.dock_step = "travel"
        self.dock_last_range = None
        self.dock_last_position = None
        self.dock_start_position = None
        self.dock_vision_seen = False
        self.dock_heading_ref = None
        self.dock_stall = StallDetector()
        self.search_scan_direction = 1
        self.search_scanning = False
        self.search_scan_gate_index = 0
        self.search_scan_offset = 0.0
        self.search_scan_last_heading = None

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/asv/mission_state", 10)
        self.monitor_pub = self.create_publisher(String, "/asv/monitoring", 10)
        self.gate_debug_pub = self.create_publisher(String, "/asv/gate_debug", 10)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(Image, "/camera/image_raw", self.image_callback, 10)
        self.create_subscription(Imu, "/imu", self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(String, "/asv/vision/detections", self.vision_callback, 10)
        self.create_subscription(String, "/asv/imaging/photo", self.photo_callback, 10)
        self.capture_pub = self.create_publisher(String, "/asv/imaging/capture", 10)
        # For RViz: where the controller thinks the robot is, and the path it is following.
        self.pose_pub = self.create_publisher(PoseStamped, "/asv/pose_estimate", 10)
        self.plan_pub = self.create_publisher(Path, "/asv/plan_path", 1)
        self.plan_points = []
        self.plan_tick = 0
        self.timer = self.create_timer(0.05, self.control_callback)

        self.get_logger().info(
            "ASV mission controller aktif dalam mode visual centering "
            f"dengan {self.gate_tracker.expected_gate_count} gate referensi"
        )

    def _pair_parameter(self, name):
        values = list(self.get_parameter(name).value)
        if len(values) < 2 or len(values) % 2 != 0:
            raise ValueError(f"Parameter {name} harus berisi pasangan x,y")
        return list(zip(values[::2], values[1::2]))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def odom_callback(self, message):
        odom_position = (
            message.pose.pose.position.x,
            message.pose.pose.position.y,
        )
        q = message.pose.pose.orientation
        odom_heading = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if self.odom_origin is None:
            self.odom_origin = odom_position
            self.odom_heading_origin = odom_heading

        if self.use_imu_heading and self.imu_yaw is not None:
            self.position, self.heading = self.dead_reckoner.update(
                odom_position[0] - self.odom_origin[0],
                odom_position[1] - self.odom_origin[1],
                normalize_angle(odom_heading - self.odom_heading_origin),
                self.imu_yaw,
            )
        else:
            local_x = odom_position[0] - self.odom_origin[0]
            local_y = odom_position[1] - self.odom_origin[1]
            spawn_x, spawn_y, spawn_heading = self.spawn_pose
            self.position = (
                spawn_x + math.cos(spawn_heading) * local_x - math.sin(spawn_heading) * local_y,
                spawn_y + math.sin(spawn_heading) * local_x + math.cos(spawn_heading) * local_y,
            )
            self.heading = normalize_angle(
                spawn_heading + odom_heading - self.odom_heading_origin
            )
            if self.use_imu_heading:
                # IMU not heard yet: keep the dead reckoner on the same pose until it is
                self.dead_reckoner = ImuDeadReckoner(*self.position, self.heading)
        self.angular_velocity = message.twist.twist.angular.z
        self.last_odom_time = self.now()

    def imu_callback(self, message):
        q = message.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if self.imu_yaw_origin is None:
            self.imu_yaw_origin = yaw
        self.imu_yaw = normalize_angle(yaw - self.imu_yaw_origin)

    def image_callback(self, _message):
        self.last_image_time = self.now()

    def vision_callback(self, message):
        try:
            payload = json.loads(message.data)
            self.vision_detections = payload.get("colors", {})
            self.vision_boxes = payload.get("boxes", {})
            self.last_vision_time = self.now()
        except json.JSONDecodeError:
            self.get_logger().warning("Menerima data vision yang tidak valid")
            return

        current_time = self.now()
        if (
            self.state in (MissionState.FAIL_SAFE, MissionState.FINISHED)
            or self.position is None
            or self.last_odom_time is None
            or current_time - self.last_odom_time > self.sensor_timeout
        ):
            return

        previous_gate_index = self.gate_tracker.gate_index
        was_correcting_pair_order = self.gate_tracker.pair_order_correction
        checkpoint_event = self.gate_tracker.update(
            self.vision_detections, self.position, self.heading
        )
        if (
            not was_correcting_pair_order
            and self.gate_tracker.pair_order_correction
        ):
            self.get_logger().warning(
                "Urutan bola terbalik; memutar berlawanan arah sapuan hingga "
                "bola merah terdeteksi di kiri dan hijau di kanan"
            )
        if self.gate_tracker.gate_index > previous_gate_index:
            self.get_logger().info(
                f"Checkpoint gate {self.gate_tracker.gate_index}/"
                f"{self.gate_tracker.expected_gate_count}: {checkpoint_event}"
            )
        gate_debug = String()
        gate_debug.data = json.dumps(
            self.gate_tracker.snapshot(self.position, self.heading),
            separators=(",", ":"),
        )
        self.gate_debug_pub.publish(gate_debug)

    def photo_callback(self, message):
        try:
            result = json.loads(message.data)
        except json.JSONDecodeError:
            return
        self.photo_result = result
        self.photos.append(result)

    def control_callback(self):
        current_time = self.now()
        if self.state == MissionState.FAIL_SAFE or self.state == MissionState.FINISHED:
            self.publish_stop()
            self.publish_monitoring(current_time)
            return
        if self.position is None or self.last_odom_time is None:
            self.set_state(MissionState.WAIT_FOR_SENSORS, current_time)
            self.publish_stop()
            self.publish_monitoring(current_time)
            return

        if self.mission_start_time is None:
            self.mission_start_time = current_time
            self.state_start_time = current_time

        if self._sensor_stale(current_time):
            self.enter_fail_safe("sensor timeout", current_time)
        elif current_time - self.mission_start_time > self.mission_timeout:
            self.enter_fail_safe("mission timeout", current_time)
        elif not self._inside_geofence():
            self.enter_fail_safe("geofence violation", current_time)
        else:
            self.run_state(current_time)

        self.publish_visualization()
        self.publish_monitoring(current_time)

    def _sensor_stale(self, current_time):
        return current_time - self.last_odom_time > self.sensor_timeout

    def _inside_geofence(self):
        minimum_x, maximum_x, minimum_y, maximum_y = self.geofence
        return (
            minimum_x <= self.position[0] <= maximum_x
            and minimum_y <= self.position[1] <= maximum_y
        )

    def run_state(self, current_time):
        self.plan_points = []  # the branches below set it while they follow a path
        if self.state == MissionState.WAIT_FOR_SENSORS:
            self.set_state(MissionState.FOLLOW_ROUTE, current_time)

        if self.state == MissionState.FOLLOW_ROUTE:
            self.follow_visual_pair(current_time)
            return

        elif self.mission_active and self.state in (
            MissionState.UNDERWATER_IMAGING,
            MissionState.SURFACE_IMAGING,
        ):
            self.run_imaging(current_time)
        elif self.mission_active and self.state == MissionState.DOCKING:
            self.run_docking(current_time)
        elif self.state == MissionState.SURFACE_IMAGING:
            self.handle_imaging(self.surface_pose, "green", MissionState.UNDERWATER_IMAGING, current_time)
        elif self.state == MissionState.UNDERWATER_IMAGING:
            self.handle_imaging(self.underwater_pose, "blue", MissionState.DOCKING, current_time)
        elif self.state == MissionState.DOCKING:
            self.handle_docking(current_time)

    def follow_visual_pair(self, current_time):
        if self.last_vision_time is None:
            self.publish_stop()
            return
        candidates = self.gate_tracker.candidate_pairs(
            self.vision_detections,
            self.position,
            self.heading,
        )
        unmatched = self.gate_tracker.nearest_unmatched(self.vision_detections)
        linear_speed, angular_speed = self.pair_follower.update(
            current_time,
            candidates,
            self.last_vision_time,
            heading=self.heading,
            guide=self._route_guide(),
            unmatched_color=None if unmatched is None else unmatched[0],
            unmatched_range=None if unmatched is None else unmatched[1],
        )
        self._log_follow_mode_change()
        if self.pair_follower.mode.value == "TRACK":
            self.plan_points = []  # following the visible pair, not a planned path
        if (
            getattr(self, "route_guidance", False)
            and self.route_next >= len(self.route)
            and self.pair_follower.mode.value == "SEARCH"
        ):
            if self.imaging_mission:
                self.get_logger().info(
                    "Route guidance: last gate passed, photographing the boxes and docking"
                )
                self.begin_imaging_mission(current_time)
                self.publish_stop()
                return
            self.get_logger().info("Route guidance: last gate passed, stopping")
            self.set_state(MissionState.FINISHED, current_time)
            self.publish_stop()
            return
        command = Twist()
        command.linear.x = linear_speed
        command.angular.z = angular_speed
        self.cmd_pub.publish(command)

    def publish_visualization(self):
        """Pose estimate every tick, the followed path at 5 Hz (both in the field frame)."""
        if self.position is None:
            return
        stamp = self.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.frame_id = "field"
        pose.header.stamp = stamp
        pose.pose.position.x, pose.pose.position.y = self.position
        (
            pose.pose.orientation.x,
            pose.pose.orientation.y,
            pose.pose.orientation.z,
            pose.pose.orientation.w,
        ) = yaw_to_quaternion(self.heading)
        self.pose_pub.publish(pose)

        self.plan_tick += 1
        if self.plan_tick % 4:
            return
        path = Path()
        path.header.frame_id = "field"
        path.header.stamp = stamp
        for x, y in self.plan_points:
            point = PoseStamped()
            point.header = path.header
            point.pose.position.x, point.pose.position.y, point.pose.position.z = x, y, 0.05
            point.pose.orientation.w = 1.0
            path.poses.append(point)
        self.plan_pub.publish(path)

    def _route_guide(self):
        """Opt-in hint for the search mode: where the next gate is, from the course map.

        Vision still does all centering; this only decides where to look when no pair is visible.
        The robot follows a smooth path that arrives square to the gate (see gate_path).
        """
        if not getattr(self, "route_guidance", False) or self.position is None:
            return None
        self._update_route_progress()
        if self.route_next >= len(self.route):
            return None
        self.plan_points = gate_path(
            self.route[self.route_next], self.position, self.route_approach_distance
        )
        return gate_guidance(
            self.route[self.route_next],
            self.position,
            self.heading,
            self.route_approach_distance,
        )

    def _update_route_progress(self):
        """Advance the route target once the robot is past a gate's plane, near its center.

        Position only (odometry); the pair follower still does the centering. A gate that was
        passed without noticing (several planes crossed at once) is skipped over.
        """
        while self.route_next < len(self.route):
            gate = self.route[self.route_next]
            center = GateCheckpointTracker.gate_center(gate)
            direction_x, direction_y = gate["direction"]
            delta_x = self.position[0] - center[0]
            delta_y = self.position[1] - center[1]
            progress = delta_x * direction_x + delta_y * direction_y
            lateral = abs(delta_x * -direction_y + delta_y * direction_x)
            if progress < self.route_pass_margin or lateral > self.route_pass_lateral:
                return
            self.route_next += 1
            self.get_logger().info(
                f"Route guidance: past {gate['id']}, next target index {self.route_next}"
            )

    def _mission_step_label(self):
        if not getattr(self, "mission_active", False):
            return "route"
        if self.state == MissionState.DOCKING:
            return f"{self.dock['id']}:{self.dock_step}"
        if self.state in (MissionState.UNDERWATER_IMAGING, MissionState.SURFACE_IMAGING):
            target = self.imaging_targets[self.imaging_index]
            return f"{target['id']}:{self.imaging_step}"
        return "done"

    def _log_follow_mode_change(self):
        mode = self.pair_follower.mode.value
        previous = getattr(self, "_logged_follow_mode", None)
        if mode == previous:
            return
        self._logged_follow_mode = mode
        position = self.position if self.position is not None else (float("nan"),) * 2
        self.get_logger().info(
            f"Follow mode: {previous} -> {mode} "
            f"(x={position[0]:.2f} y={position[1]:.2f} heading={self.heading:.2f} "
            f"last_range={self.pair_follower.last_range} error={self.pair_follower.error:.3f})"
        )

    # ---- imaging and docking after the last gate -----------------------------------------
    def publish_command(self, linear, angular):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.cmd_pub.publish(command)

    def begin_imaging_mission(self, current_time):
        self.mission_active = True
        self.imaging_index = 0
        self._start_imaging_target(current_time)

    def _start_imaging_target(self, current_time):
        target = self.imaging_targets[self.imaging_index]
        self.imaging_step = "travel"
        self.imaging_wp = 0
        self.imaging_step_start = current_time
        self.centered_since = None
        self.photo_requested = False
        self.photo_result = None
        self.set_state(
            MissionState.UNDERWATER_IMAGING
            if target["color"] == "blue"
            else MissionState.SURFACE_IMAGING,
            current_time,
        )

    def _imaging_step(self, step, current_time):
        self.imaging_step = step
        self.imaging_step_start = current_time
        self.centered_since = None

    def run_imaging(self, current_time):
        target = self.imaging_targets[self.imaging_index]
        step = self.imaging_step
        if step == "travel":
            reached, dropped = self.follow_waypoints(list(target["waypoints"][self.imaging_wp:]))
            self.imaging_wp += dropped
            if not reached:
                return
            self.get_logger().info(
                f"{target['id']}: berhenti di titik box {target['color']}, berputar menghadap box"
            )
            self._imaging_step("face", current_time)
            self.publish_stop()
        elif step == "face":
            error = normalize_angle(bearing_to(self.position, target["box"]) - self.heading)
            angular, done = face_command(error)
            if done:
                self._imaging_step("center", current_time)
                self.publish_stop()
            else:
                self.publish_command(0.0, angular)
        elif step == "center":
            box = (
                pick_box(self.vision_boxes.get(target["color"]))
                if self._vision_is_fresh(current_time)
                else None
            )
            elapsed = current_time - self.imaging_step_start
            if box is not None:
                angular, centered = box_centering_command(box)
                if not centered:
                    self.centered_since = None
                    self.publish_command(0.0, angular)
                    return
                if self.centered_since is None:
                    self.centered_since = current_time
                self.publish_stop()
                if current_time - self.centered_since >= 0.5:
                    self._imaging_step("capture", current_time)
                return
            if elapsed > self.imaging_center_timeout:
                self.get_logger().warning(
                    f"Box {target['color']} tidak terlihat; foto diambil dari arah perkiraan"
                )
                self._imaging_step("capture", current_time)
                self.publish_stop()
                return
            # Not in view: wiggle around the estimated direction until the box shows up.
            direction = 1.0 if int(elapsed / 2.5) % 2 == 0 else -1.0
            self.publish_command(0.0, 0.35 * direction)
        elif step == "capture":
            self.publish_stop()
            if not self.photo_requested:
                if current_time - self.imaging_step_start >= self.photo_settle_time:
                    self.photo_result = None
                    request = String()
                    request.data = json.dumps(
                        {"label": target["label"], "color": target["color"]}
                    )
                    self.capture_pub.publish(request)
                    self.photo_requested = True
                    self.photo_request_time = current_time
                return
            result = self.photo_result
            if result is not None and result.get("label") == target["label"]:
                self.get_logger().info(
                    f"Foto {target['label']} tersimpan (box terlihat: {result.get('box_visible')})"
                )
            elif current_time - self.photo_request_time > self.photo_timeout:
                self.get_logger().warning(f"Foto {target['label']} tidak terkonfirmasi")
            else:
                return
            self.imaging_index += 1
            if self.imaging_index < len(self.imaging_targets):
                self._start_imaging_target(current_time)
            else:
                self.begin_docking(current_time)

    def begin_docking(self, current_time):
        self.dock_step = "travel"
        self.dock_last_range = None
        self.dock_last_position = None
        self.dock_start_position = None
        self.dock_vision_seen = False
        self.dock_heading_ref = None
        self.dock_stall.reset()
        self.set_state(MissionState.DOCKING, current_time)
        self.get_logger().info("Menuju bola biru di dock")

    def run_docking(self, current_time):
        if self.dock_step == "travel":
            if self.distance_to(self.dock["entry"]) > 0.6:
                error, distance = gate_guidance(
                    self.dock["gate"], self.position, self.heading, DOCK_APPROACH_DISTANCE
                )
                path = gate_path(self.dock["gate"], self.position, DOCK_APPROACH_DISTANCE)
                self.plan_points = path
                self.drive_to_carrot(polyline_carrot(path, 1.8), final=self.dock["entry"])
                return
            self.dock_step = "align"
            self.publish_stop()
        elif self.dock_step == "align":
            error = normalize_angle(self.dock["heading"] - self.heading)
            angular, done = face_command(error, tolerance=0.06)
            if done:
                self.dock_step = "final"
                self.dock_start_position = self.position
                self.publish_stop()
            else:
                self.publish_command(0.0, angular)
        else:
            self._dock_final_run(current_time)

    def _dock_final_run(self, current_time):
        """Straight run along the dock line at the balls, stopping just short of them (G13).

        The line comes from the pose estimate (IMU heading, error a few centimeters). Vision only
        steers when the whole cluster of three balls is in view; with one or two the mean bearing
        pulls the robot toward the edge of the cluster. The run ends at the dock stop (a small gap
        before the balls) or when blocked: wheel odometry stops
        advancing against an obstacle, so the pose estimate not moving while driving forward
        means the robot is touching something.
        """
        aim = (
            docking_aim(self.vision_detections.get("blue", []))
            if self._vision_is_fresh(current_time)
            else None
        )
        if aim is not None and aim[1] >= self.dock["vision_min_range"]:
            # Aim at the middle of the three balls and remember that direction as a world yaw.
            angular = docking_command(aim[0])[1]
            self.dock_heading_ref = normalize_angle(self.heading - aim[0])
            self.dock_vision_seen = True
        elif self.dock_heading_ref is not None:
            # Too close for the whole cluster to be in view: keep the last vision-aligned heading.
            # The pose estimate has drifted a few decimeters by now and would pull the robot off it.
            angular = heading_hold_command(self.dock_heading_ref, self.heading)
        else:
            angular = dock_line_command(
                self.position[1], self.heading, self.dock["line_y"],
                direction_heading=self.dock["heading"],
            )
        self.plan_points = [self.position, self.dock_stop]
        progress = dock_progress(self.position, self.dock, self.dock_stop_gap)
        speed = 0.3 if progress < -0.8 else 0.2
        pushed_in = progress >= 0.0
        blocked = self.dock_stall.update(current_time, self.position, speed > 0.0)
        travelled = math.dist(self.position, self.dock_start_position)
        if pushed_in or blocked:
            self.get_logger().info(
                f"{self.dock['id']}: posisi akhir tercapai di depan bola biru "
                f"({'berhenti di jarak aman' if pushed_in else 'terblokir'}, x={self.position[0]:.2f}, "
                f"vision={getattr(self, 'dock_vision_seen', False)})"
            )
        elif travelled > 6.0:
            self.get_logger().warning("Bola biru tidak tercapai; docking dihentikan")
        else:
            self.publish_command(speed, angular)
            return
        self.publish_stop()
        self.set_state(MissionState.FINISHED, current_time)

    def follow_waypoints(self, waypoints, final_radius=0.3, drop_radius=1.0, lookahead=1.8):
        """Drive through waypoints on a rounded path; returns (reached the last one, dropped).

        The robot chases a point `lookahead` ahead along robot -> remaining waypoints, so corners
        are cut with a radius of about the lookahead instead of stopping to turn at each one.
        """
        dropped = 0
        while len(waypoints) > 1 and self.distance_to(waypoints[0]) <= drop_radius:
            waypoints = waypoints[1:]
            dropped += 1
        if self.distance_to(waypoints[-1]) <= final_radius:
            return True, dropped
        self.plan_points = [self.position, *waypoints]
        carrot = polyline_carrot([self.position, *waypoints], lookahead)
        self.drive_to_carrot(carrot, final=waypoints[-1])
        return False, dropped

    def drive_to_carrot(self, carrot, final=None):
        error = normalize_angle(
            math.atan2(carrot[1] - self.position[1], carrot[0] - self.position[0]) - self.heading
        )
        self.heading_error = error
        distance = math.dist(self.position, carrot)
        if final is not None:
            self.target_distance = self.distance_to(final)
        scale = clamp(1.0 - abs(error) / 1.5, 0.3, 1.0)
        if final is not None:
            scale *= clamp(self.distance_to(final) / self.lookahead, 0.25, 1.0)
        linear_speed, angular_speed = compute_drive_command(
            self.cruise_speed,
            scale,
            max(distance, self.lookahead),
            self.lookahead,
            error,
            self.angular_velocity,
            self.max_angular_speed,
            1.6,
        )
        self.publish_command(linear_speed, angular_speed)

    def follow_target(self, target):
        distance = self.distance_to(target)
        target_heading = math.atan2(target[1] - self.position[1], target[0] - self.position[0])
        heading_error = normalize_angle_prefer_left(target_heading - self.heading)
        self.heading_error = heading_error
        self.target_distance = distance
        speed_scale = clamp(1.0 - abs(heading_error) / 1.5, 0.2, 1.0)
        linear_speed, angular_speed = compute_drive_command(
            self.cruise_speed,
            speed_scale,
            distance,
            self.lookahead,
            heading_error,
            self.angular_velocity,
            self.max_angular_speed,
            self.turn_in_place_threshold,
        )
        command = Twist()
        command.linear.x = linear_speed
        command.angular.z = angular_speed
        self.cmd_pub.publish(command)

    def search_for_visible_gate_color(self, gate):
        angular_speed = unmatched_color_search_turn(
            self.gate_tracker.unmatched_nearest_color,
            left_color=self.field["left_color"],
        )
        if angular_speed is None:
            if self.gate_tracker.state == GateState.SEARCH:
                self.face_gate_direction(gate)
            else:
                self.publish_stop()
            return

        command = Twist()
        command.angular.z = angular_speed
        self.cmd_pub.publish(command)

    def face_gate_direction(self, gate):
        if self.search_scan_gate_index != self.gate_tracker.gate_index:
            self.search_scan_gate_index = self.gate_tracker.gate_index
            self.search_scan_direction = 1
            self.search_scanning = False
            self.search_scan_offset = 0.0
            self.search_scan_last_heading = None
        if self.gate_tracker.pair_order_correction:
            command = Twist()
            command.angular.z = pair_order_correction_turn(
                self.search_scan_direction
            )
            self.cmd_pub.publish(command)
            self.search_scan_last_heading = self.heading
            self.search_scanning = True
            return
        heading_delta = (
            0.0
            if self.search_scan_last_heading is None
            else normalize_angle(self.heading - self.search_scan_last_heading)
        )
        (
            angular_speed,
            self.search_scan_direction,
            self.search_scanning,
            self.search_scan_offset,
        ) = gate_search_turn(
            gate,
            self.heading,
            self.angular_velocity,
            self.search_scan_direction,
            self.search_scanning,
            scan_offset=self.search_scan_offset,
            heading_delta=heading_delta,
            max_angular_speed=self.max_angular_speed,
        )
        self.search_scan_last_heading = self.heading if self.search_scanning else None
        command = Twist()
        command.angular.z = angular_speed
        self.cmd_pub.publish(command)

    def handle_imaging(self, target, color, next_state, current_time):
        if self.distance_to(target) > 0.7:
            self.follow_target(target)
            return

        self.publish_stop()
        image_is_fresh = (
            self.last_image_time is not None
            and current_time - self.last_image_time <= self.sensor_timeout * 2.0
        )
        vision_is_fresh = self._vision_is_fresh(current_time)
        target_is_visible = self._target_is_visible(color)
        vision_ready = not self.require_vision_for_tasks or (vision_is_fresh and target_is_visible)
        if image_is_fresh and vision_ready and current_time - self.state_start_time >= self.imaging_hold_time:
            self.set_state(next_state, current_time)

    def handle_docking(self, current_time):
        if self.distance_to(self.docking_pose) > 0.35:
            self.follow_target(self.docking_pose)
            return
        self.publish_stop()
        vision_ready = not self.require_vision_for_tasks or (
            self._vision_is_fresh(current_time) and self._target_is_visible("blue")
        )
        if vision_ready and current_time - self.state_start_time >= self.docking_hold_time:
            self.set_state(MissionState.FINISHED, current_time)

    def _vision_is_fresh(self, current_time):
        return self.last_vision_time is not None and current_time - self.last_vision_time <= 1.0

    def _target_is_visible(self, color):
        return bool(self.vision_detections.get(color))

    def distance_to(self, target):
        return math.hypot(target[0] - self.position[0], target[1] - self.position[1])

    def set_state(self, state, current_time):
        if self.state != state:
            self.get_logger().info(f"Mission state: {self.state.value} -> {state.value}")
            self.state = state
            self.state_start_time = current_time

    def enter_fail_safe(self, reason, current_time):
        self.get_logger().error(f"FAIL_SAFE: {reason}")
        self.set_state(MissionState.FAIL_SAFE, current_time)
        self.publish_stop()

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def publish_monitoring(self, current_time):
        state_message = String()
        state_message.data = self.state.value
        self.state_pub.publish(state_message)

        monitor_message = String()
        elapsed = 0.0 if self.mission_start_time is None else current_time - self.mission_start_time
        x, y = self.position if self.position is not None else (float("nan"), float("nan"))
        monitor_message.data = (
            f"state={self.state.value};x={x:.3f};y={y:.3f};"
            f"heading={self.heading:.3f};route_index={self.route_index};"
            f"gate_state={self.gate_tracker.state.value};"
            f"gate_index={self.gate_tracker.gate_index};"
            f"gate_event={self.gate_tracker.last_event};"
            f"mission_step={self._mission_step_label()};"
            f"follow_mode={self.pair_follower.mode.value};"
            f"pair_error={self.pair_follower.error:.3f};"
            f"cross_track={self.cross_track_error:.3f};"
            f"heading_error={self.heading_error:.3f};"
            f"target_distance={self.target_distance:.3f};elapsed={elapsed:.1f}"
        )
        self.monitor_pub.publish(monitor_message)


def main(args=None):
    rclpy.init(args=args)
    node = AsvMissionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
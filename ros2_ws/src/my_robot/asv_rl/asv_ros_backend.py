"""ROS 2 and Gazebo transport backend for the RL environment."""

import json
import math
import threading
import time

import gz.transport13 as gz_transport
import rclpy
from geometry_msgs.msg import Pose, Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class AsvRosGazeboBackend:
    def __init__(self, service_timeout=10.0, sensor_timeout=5.0, step_size=0.001):
        self.service_timeout = service_timeout
        self.sensor_timeout = sensor_timeout
        self.step_size = step_size
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()

        self.node = Node(
            "asv_rl_backend",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self._condition = threading.Condition()
        self._odom = None
        self._imu = None
        self._vision = None
        self._model_pose = None
        self._odom_sequence = 0
        self._vision_sequence = 0
        self._model_pose_sequence = 0
        self._sim_time = 0.0

        self._gz_node = gz_transport.Node()
        self._gz_node.subscribe(Pose_V, "/world/asv_field/pose/info", self._world_pose_callback)
        self.cmd_publisher = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.node.create_subscription(Clock, "/clock", self._clock_callback, 10)
        self.node.create_subscription(Odometry, "/odom", self._odom_callback, 10)
        self.node.create_subscription(Imu, "/imu", self._imu_callback, 10)
        self.node.create_subscription(
            String, "/asv/vision/detections", self._vision_callback, 10
        )
        self.control_client = self.node.create_client(
            ControlWorld, "/world/asv_field/control"
        )
        self.pose_client = self.node.create_client(
            SetEntityPose, "/world/asv_field/set_pose"
        )

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()
        self._wait_for_service(self.control_client, "world control")
        self._wait_for_service(self.pose_client, "set entity pose")
        with self._condition:
            ready = self._condition.wait_for(
                lambda: self._sim_time > 0.0 and self._model_pose is not None,
                timeout=self.sensor_timeout,
            )
        if not ready:
            self.close()
            raise TimeoutError("Gazebo did not publish clock and model pose")
        pause_request = ControlWorld.Request()
        pause_request.world_control.pause = True
        self._call(self.control_client, pause_request, "pause Gazebo world")

    def reset(self, pose, frame_skip):
        request = ControlWorld.Request()
        request.world_control.pause = True
        request.world_control.reset.model_only = True
        self._call(self.control_client, request, "reset Gazebo models")

        pose_request = SetEntityPose.Request()
        pose_request.entity = Entity(name="asv_mobile_robot", type=2)
        pose_request.pose = Pose()
        pose_request.pose.position.x = float(pose["x"])
        pose_request.pose.position.y = float(pose["y"])
        pose_request.pose.position.z = 0.06
        pose_request.pose.orientation.z = math.sin(float(pose["yaw"]) / 2.0)
        pose_request.pose.orientation.w = math.cos(float(pose["yaw"]) / 2.0)
        with self._condition:
            starting_pose_sequence = self._model_pose_sequence
        self._call(self.pose_client, pose_request, "set robot pose")
        measurements = self.step(0.0, 0.0, frame_skip)
        self._wait_for_world_pose(
            float(pose["x"]),
            float(pose["y"]),
            float(pose["yaw"]),
            timeout=self.sensor_timeout,
            after_sequence=starting_pose_sequence,
        )
        return measurements

    def step(self, linear_velocity, angular_velocity, frame_skip):
        with self._condition:
            starting_time = self._sim_time
            starting_odom_sequence = self._odom_sequence
            starting_vision_sequence = self._vision_sequence
            starting_pose_sequence = self._model_pose_sequence

        command = Twist()
        command.linear.x = float(linear_velocity)
        command.angular.z = float(angular_velocity)
        self.cmd_publisher.publish(command)

        run_request = ControlWorld.Request()
        run_request.world_control.pause = False
        self._call(self.control_client, run_request, "start Gazebo action interval")

        target_time = starting_time + int(frame_skip) * self.step_size
        with self._condition:
            advanced = self._condition.wait_for(
                lambda: (
                    self._sim_time >= target_time
                    and self._odom_sequence > starting_odom_sequence
                    and self._vision_sequence > starting_vision_sequence
                    and self._model_pose_sequence > starting_pose_sequence
                ),
                timeout=self.sensor_timeout,
            )
        pause_request = ControlWorld.Request()
        pause_request.world_control.pause = True
        self._call(self.control_client, pause_request, "pause after Gazebo action interval")
        if not advanced:
            raise TimeoutError(
                "Gazebo did not advance and publish fresh pose, odometry, and vision "
                "for the action interval"
            )

        with self._condition:
            odometry = self._odom
            imu = self._imu
            current_time = self._sim_time
            vision = self._vision if self._vision is not None else {"stamp": current_time, "colors": {}}

        colors = vision.get("colors", {})
        detection_age = max(0.0, current_time - float(vision.get("stamp", current_time)))

        world_pose = self._model_pose
        if world_pose is not None:
            position = world_pose["position"]
            orientation = world_pose["orientation"]
            heading = math.atan2(
                2.0 * (orientation["w"] * orientation["z"] + orientation["x"] * orientation["y"]),
                1.0
                - 2.0 * (orientation["y"] * orientation["y"] + orientation["z"] * orientation["z"]),
            )
        else:
            orientation = odometry.pose.pose.orientation
            heading = math.atan2(
                2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1.0
                - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
            )
            position = (
                odometry.pose.pose.position.x,
                odometry.pose.pose.position.y,
            )
        forward_velocity = 0.0 if odometry is None else odometry.twist.twist.linear.x
        yaw_rate = 0.0 if imu is None and odometry is None else (
            odometry.twist.twist.angular.z if imu is None else imu.angular_velocity.z
        )
        return {
            "colors": colors,
            "detection_age": detection_age,
            "forward_velocity": forward_velocity,
            "yaw_rate": yaw_rate,
            "position": position[:2],
            "heading": heading,
        }

    def close(self):
        self.cmd_publisher.publish(Twist())
        self.executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()

    def _wait_for_service(self, client, name):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            raise TimeoutError(f"Gazebo {name} service is unavailable")

    def _call(self, client, request, operation):
        future = client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(self.service_timeout):
            raise TimeoutError(f"Timed out attempting to {operation}")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f"Failed to {operation}")

    def _wait_for_world_pose(self, x, y, yaw, timeout, after_sequence=0):
        tolerance_xy = 0.05
        tolerance_yaw = 0.2
        deadline = time.monotonic() + timeout

        def matches():
            if (
                self._model_pose is None
                or self._model_pose_sequence <= after_sequence
            ):
                return False
            px, py, _ = self._model_pose["position"]
            q = self._model_pose["orientation"]
            heading = math.atan2(
                2.0 * (q["w"] * q["z"] + q["x"] * q["y"]),
                1.0 - 2.0 * (q["y"] * q["y"] + q["z"] * q["z"]),
            )
            dx = abs(px - x)
            dy = abs(py - y)
            dyaw = abs((heading - yaw + math.pi) % (2.0 * math.pi) - math.pi)
            return dx < tolerance_xy and dy < tolerance_xy and dyaw < tolerance_yaw

        with self._condition:
            remaining = max(0.0, deadline - time.monotonic())
            if matches():
                return
            if not self._condition.wait_for(matches, timeout=remaining):
                actual = self._model_pose
                actual_position = None if actual is None else actual["position"][:2]
                raise TimeoutError(
                    "Gazebo model pose did not converge to the requested reset pose "
                    f"(requested=({x:.3f}, {y:.3f}), actual={actual_position})"
                )

    def _world_pose_callback(self, message):
        for pose in message.pose:
            if pose.name != "asv_mobile_robot":
                continue
            with self._condition:
                self._model_pose = {
                    "position": (
                        float(pose.position.x),
                        float(pose.position.y),
                        float(pose.position.z),
                    ),
                    "orientation": {
                        "x": float(pose.orientation.x),
                        "y": float(pose.orientation.y),
                        "z": float(pose.orientation.z),
                        "w": float(pose.orientation.w),
                    },
                }
                self._model_pose_sequence += 1
                self._condition.notify_all()
            return

    def _odom_callback(self, message):
        with self._condition:
            self._odom = message
            self._odom_sequence += 1
            self._condition.notify_all()

    def _clock_callback(self, message):
        with self._condition:
            self._sim_time = (
                message.clock.sec + message.clock.nanosec / 1e9
            )
            self._condition.notify_all()

    def _imu_callback(self, message):
        with self._condition:
            self._imu = message
            self._condition.notify_all()

    def _vision_callback(self, message):
        try:
            detections = json.loads(message.data)
            vision = {
                "stamp": float(detections["stamp"]),
                "colors": detections.get("colors", {}),
            }
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            vision = {"stamp": 0.0, "colors": {}}
        with self._condition:
            self._vision = vision
            self._vision_sequence += 1
            self._condition.notify_all()
#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


MOTION_STEPS = (
    ("MAJU", 0.15, 0.0, 1.0),
    ("BERHENTI", 0.0, 0.0, 0.25),
    ("MUNDUR", -0.15, 0.0, 1.0),
    ("BERHENTI", 0.0, 0.0, 0.25),
    ("PUTAR_KIRI", 0.0, 0.3, 1.0),
    ("BERHENTI", 0.0, 0.0, 0.25),
    ("PUTAR_KANAN", 0.0, -0.3, 1.0),
    ("BERHENTI", 0.0, 0.0, 0.25),
)


def motion_step_at(elapsed_seconds):
    cycle_duration = sum(step[3] for step in MOTION_STEPS)
    cycle_position = elapsed_seconds % cycle_duration
    for step in MOTION_STEPS:
        if cycle_position < step[3]:
            return step
        cycle_position -= step[3]
    return MOTION_STEPS[0]


class AsvMotionTest(Node):
    def __init__(self):
        super().__init__("asv_motion_test")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/asv/monitoring", 10)
        self.started_at = self.now()
        self.current_step = None
        self.stopping = False
        self.create_timer(0.05, self.publish_step)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publish_step(self):
        if self.stopping:
            self.cmd_pub.publish(Twist())
            return

        elapsed = self.now() - self.started_at
        name, linear_x, angular_z, _duration = motion_step_at(elapsed)
        command = Twist()
        command.linear.x = linear_x
        command.angular.z = angular_z
        self.cmd_pub.publish(command)

        if name != self.current_step:
            self.current_step = name
            status = String()
            status.data = (
                f"motion_test={name};linear_x={linear_x:.2f};"
                f"angular_z={angular_z:.2f};elapsed={elapsed:.1f}"
            )
            self.status_pub.publish(status)
            self.get_logger().info(status.data)


def main(args=None):
    rclpy.init(args=args)
    node = AsvMotionTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stopping = True
        for _ in range(3):
            node.publish_step()
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

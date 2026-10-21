#!/usr/bin/env python3
"""Open-loop command sequence for plant identification (run with the mission controller disabled).

Publishes a fixed list of (duration, linear, angular) segments on /cmd_vel using sim time,
so the recorded ground truth shows what the diff-drive robot really does for each command.
"""

import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter

SEGMENTS = [
    (3.0, 0.0, 0.0),
    (5.0, 0.40, 0.0),
    (2.0, 0.0, 0.0),
    (5.0, 0.0, 0.50),
    (2.0, 0.0, 0.0),
    (5.0, 0.0, -0.50),
    (2.0, 0.0, 0.0),
    (5.0, 0.0, 1.00),
    (2.0, 0.0, 0.0),
    (6.0, 0.40, 0.25),
    (2.0, 0.0, 0.0),
    (6.0, 0.40, -0.25),
    (2.0, 0.0, 0.0),
    (6.0, 0.40, 0.08),
    (2.0, 0.0, 0.0),
]
TOTAL = sum(segment[0] for segment in SEGMENTS)


class PlantTest(Node):
    def __init__(self):
        super().__init__("sim_lab_plant_test", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)
        ])
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.start = None
        self.create_timer(0.05, self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.start is None:
            self.start = now
        elapsed = now - self.start
        message = Twist()
        for duration, linear, angular in SEGMENTS:
            if elapsed < duration:
                message.linear.x = linear
                message.angular.z = angular
                break
            elapsed -= duration
        self.pub.publish(message)


def main():
    rclpy.init()
    node = PlantTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())

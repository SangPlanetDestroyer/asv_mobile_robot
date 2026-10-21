#!/usr/bin/env python3
"""Planar pose from wheel odometry distance along an IMU heading.

Wheel odometry gets its heading from the wheel speed difference, which slips when the robot
turns in place (0.2 rad after one search sweep, meters of position error after a minute). The IMU
orientation does not slip, so the heading comes from the IMU and only the distance travelled is
taken from the wheels. Turning in place then never moves the estimate.
"""

import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ImuDeadReckoner:
    def __init__(self, spawn_x, spawn_y, spawn_yaw):
        self.position = (spawn_x, spawn_y)
        self.spawn_yaw = spawn_yaw
        self.yaw = spawn_yaw
        self._last_odom = None  # (x, y, yaw) of the previous odometry message

    def update(self, odom_x, odom_y, odom_yaw, imu_yaw):
        """odom_* is the wheel odometry in its own frame; imu_yaw is the rotation since start."""
        yaw = wrap(self.spawn_yaw + imu_yaw)
        if self._last_odom is not None:
            last_x, last_y, last_odom_yaw = self._last_odom
            mid_odom_yaw = last_odom_yaw + 0.5 * wrap(odom_yaw - last_odom_yaw)
            # signed distance travelled along the robot's own axis during this step
            distance = (odom_x - last_x) * math.cos(mid_odom_yaw) + (odom_y - last_y) * math.sin(
                mid_odom_yaw
            )
            mid_yaw = self.yaw + 0.5 * wrap(yaw - self.yaw)
            self.position = (
                self.position[0] + distance * math.cos(mid_yaw),
                self.position[1] + distance * math.sin(mid_yaw),
            )
        self._last_odom = (odom_x, odom_y, odom_yaw)
        self.yaw = yaw
        return self.position, self.yaw

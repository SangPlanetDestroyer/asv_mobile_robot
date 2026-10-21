import math
import unittest

from asv_dead_reckoning import ImuDeadReckoner


class ImuDeadReckonerTests(unittest.TestCase):
    def test_straight_drive_follows_the_spawn_heading(self):
        reckoner = ImuDeadReckoner(-4.47, -11.0, math.pi / 2)
        reckoner.update(0.0, 0.0, 0.0, 0.0)
        position, yaw = reckoner.update(2.0, 0.0, 0.0, 0.0)  # odom frame starts at yaw 0

        self.assertAlmostEqual(position[0], -4.47)
        self.assertAlmostEqual(position[1], -9.0)
        self.assertAlmostEqual(yaw, math.pi / 2)

    def test_turning_in_place_never_moves_the_estimate(self):
        reckoner = ImuDeadReckoner(1.0, 2.0, 0.0)
        reckoner.update(0.0, 0.0, 0.0, 0.0)
        for step in range(1, 40):
            position, _ = reckoner.update(0.0, 0.0, 0.05 * step, 0.03 * step)

        self.assertAlmostEqual(position[0], 1.0)
        self.assertAlmostEqual(position[1], 2.0)

    def test_wheel_odometry_heading_error_is_ignored_when_the_imu_says_straight(self):
        reckoner = ImuDeadReckoner(0.0, 0.0, 0.0)
        reckoner.update(0.0, 0.0, 0.3, 0.0)
        # wheel odometry believes the robot drifted 0.3 rad left, the IMU says it drove straight
        for step in range(1, 11):
            distance = 0.1 * step
            position, yaw = reckoner.update(
                distance * math.cos(0.3), distance * math.sin(0.3), 0.3, 0.0
            )

        self.assertAlmostEqual(position[0], 1.0, places=6)
        self.assertAlmostEqual(position[1], 0.0, places=6)
        self.assertAlmostEqual(yaw, 0.0)

    def test_arc_uses_the_mean_heading_of_each_step(self):
        reckoner = ImuDeadReckoner(0.0, 0.0, 0.0)
        reckoner.update(0.0, 0.0, 0.0, 0.0)
        radius, steps = 1.0, 200
        position = (0.0, 0.0)
        for step in range(1, steps + 1):
            angle = (math.pi / 2) * step / steps  # quarter circle to the left
            odom_x, odom_y = radius * math.sin(angle), radius * (1 - math.cos(angle))
            position, _ = reckoner.update(odom_x, odom_y, angle, angle)

        self.assertAlmostEqual(position[0], 1.0, places=3)
        self.assertAlmostEqual(position[1], 1.0, places=3)


if __name__ == "__main__":
    unittest.main()

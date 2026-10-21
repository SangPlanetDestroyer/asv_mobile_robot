import math
import unittest

import cv2
import numpy as np

from asv_vision import detect_ball_circles


class DetectBallCirclesTests(unittest.TestCase):
    def setUp(self):
        self.width = 640
        self.height = 480
        self.diameter_m = 0.70
        self.horizontal_fov = 1.047
        focal_length = self.width / (2.0 * math.tan(self.horizontal_fov / 2.0))
        self.focal_length = focal_length

    def detection_for_range(self, range_m):
        mask = np.zeros((self.height, self.width), dtype=np.uint8)
        radius = round(self.focal_length * self.diameter_m / (2.0 * range_m))
        cv2.circle(mask, (self.width // 2, self.height // 2), radius, 255, -1)

        return detect_ball_circles(
            mask,
            self.width,
            self.height,
            self.diameter_m,
            horizontal_fov=self.horizontal_fov,
        )

    def test_detects_balls_with_estimated_range_at_or_below_five_meters(self):
        detections = self.detection_for_range(4.0)

        self.assertTrue(detections)
        self.assertTrue(
            all(detection["estimated_range_m"] <= 5.0 for detection in detections)
        )

    def test_rejects_balls_with_estimated_range_over_five_meters(self):
        self.assertEqual(self.detection_for_range(6.0), [])


if __name__ == "__main__":
    unittest.main()

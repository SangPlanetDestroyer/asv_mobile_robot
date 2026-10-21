import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from asv_vision import (
    MIN_VISIBLE_CIRCLE_FRACTION,
    build_color_mask,
    detect_ball_circles,
)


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

    def test_accepts_circle_with_partial_arc_support(self):
        candidate = {
            "visible_fraction": 0.32,
            "estimated_range_m": 2.0,
            "pixel_area": 100.0,
        }
        mask = np.zeros((self.height, self.width), dtype=np.uint8)

        with (
            patch(
                "asv_vision.cv2.HoughCircles",
                return_value=np.array([[[320.0, 240.0, 40.0]]], dtype=np.float32),
            ),
            patch("asv_vision._make_circle_detection", return_value=candidate),
        ):
            detections = detect_ball_circles(
                mask,
                self.width,
                self.height,
                self.diameter_m,
                horizontal_fov=self.horizontal_fov,
            )

        self.assertEqual(MIN_VISIBLE_CIRCLE_FRACTION, 0.28)
        self.assertEqual(detections, [candidate])


class ColorSegmentationTests(unittest.TestCase):
    def test_red_mask_includes_wider_hue_and_low_light_limits(self):
        hsv = np.zeros((20, 60, 3), dtype=np.uint8)
        hsv[5:15, 5:15] = (7, 60, 45)
        hsv[5:15, 25:35] = (172, 60, 45)
        hsv[5:15, 45:55] = (25, 255, 255)

        mask = build_color_mask(hsv, "red")

        self.assertEqual(mask[10, 10], 255)
        self.assertEqual(mask[10, 30], 255)
        self.assertEqual(mask[10, 50], 0)

    def test_red_mask_accepts_the_red_balls_but_not_the_brown_walls(self):
        hsv = np.zeros((20, 100, 3), dtype=np.uint8)
        balls = [(0, 244, 230), (1, 234, 180), (2, 202, 240), (0, 232, 110), (178, 230, 120)]
        walls = [(15, 164, 112), (14, 166, 95), (11, 200, 115)]
        for index, color in enumerate(balls + walls):
            hsv[5:15, index * 12 : index * 12 + 10] = color

        mask = build_color_mask(hsv, "red")

        for index in range(len(balls)):
            self.assertEqual(mask[10, index * 12 + 5], 255, f"ball {index}")
        for index in range(len(balls), len(balls) + len(walls)):
            self.assertEqual(mask[10, index * 12 + 5], 0, f"wall {index - len(balls)}")


if __name__ == "__main__":
    unittest.main()

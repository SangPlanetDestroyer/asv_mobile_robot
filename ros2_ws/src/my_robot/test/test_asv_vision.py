import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from asv_vision import (
    MIN_VISIBLE_CIRCLE_FRACTION,
    build_color_mask,
    detect_ball_circles,
    detect_boxes,
    draw_debug_image,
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


class BoxDetectionTests(unittest.TestCase):
    def blank(self):
        return np.zeros((480, 640), dtype=np.uint8)

    def test_solid_rectangle_is_a_box_with_range_from_its_height(self):
        mask = self.blank()
        mask[260:350, 200:400] = 255  # 200 x 90 px

        boxes = detect_boxes(mask, 640, 480, horizontal_fov=1.047, box_height_m=0.6)

        self.assertEqual(len(boxes), 1)
        box = boxes[0]
        focal = 640 / (2.0 * np.tan(1.047 / 2.0))
        self.assertAlmostEqual(box["estimated_range_m"], focal * 0.6 / 90, delta=0.01)
        self.assertAlmostEqual(box["bearing_rad"], np.arctan2(300 - 320, focal), places=3)
        self.assertGreaterEqual(box["fill"], 0.95)

    def test_ball_and_cropped_ball_are_not_boxes(self):
        mask = self.blank()
        cv2.circle(mask, (200, 240), 60, 255, -1)  # whole ball
        cv2.circle(mask, (10, 240), 60, 255, -1)  # ball cropped by the left image border
        cv2.circle(mask, (500, 240), 60, 255, -1)

        self.assertEqual(detect_boxes(mask, 640, 480), [])

    def test_small_specks_and_slivers_are_ignored(self):
        mask = self.blank()
        mask[100:110, 100:110] = 255
        mask[200:205, 100:400] = 255

        self.assertEqual(detect_boxes(mask, 640, 480), [])

    def test_largest_box_comes_first_and_a_ball_next_to_it_is_ignored(self):
        mask = self.blank()
        mask[250:330, 100:260] = 255
        mask[260:300, 400:450] = 255
        cv2.circle(mask, (550, 250), 40, 255, -1)

        boxes = detect_boxes(mask, 640, 480)

        self.assertEqual(len(boxes), 2)
        self.assertGreater(boxes[0]["pixel_area"], boxes[1]["pixel_area"])


class DebugImageTests(unittest.TestCase):
    def test_debug_image_draws_the_centerline_balls_and_boxes_without_touching_the_input(self):
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        colors = {"red": [{"bbox": [100, 100, 40, 40], "estimated_range_m": 3.2}], "green": []}
        boxes = {"blue": [{"bbox": [300, 300, 100, 60], "estimated_range_m": 2.0}], "green": []}

        debug = draw_debug_image(image, colors, boxes)

        self.assertEqual(int(image.sum()), 0)  # the input frame is left alone
        self.assertEqual(tuple(debug[10, 320]), (0, 255, 255))  # vertical center line
        self.assertTrue(debug[120:140, 100:140].any())  # circle outline around the red ball
        self.assertEqual(tuple(debug[300, 350]), (255, 120, 0))  # blue box outline (BGR)


if __name__ == "__main__":
    unittest.main()

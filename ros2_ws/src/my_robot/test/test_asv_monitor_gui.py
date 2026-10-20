import math
import unittest

import numpy as np

from asv_monitor_gui import AsvMonitorGui, frame_to_pil_image


class FrameToPilImageTests(unittest.TestCase):
    def test_preserves_frame_dimensions_and_rgb_pixels(self):
        frame = np.array([[[255, 0, 128], [1, 2, 3]]], dtype=np.uint8)

        image = frame_to_pil_image(frame)

        self.assertEqual(image.size, (2, 1))
        self.assertEqual(image.mode, "RGB")
        self.assertEqual(list(image.getdata()), [(255, 0, 128), (1, 2, 3)])

    def test_annotated_frame_has_vertical_centerline(self):
        gui = AsvMonitorGui.__new__(AsvMonitorGui)
        gui.last_detections = {}
        gui.gate_debug = {}
        frame = np.zeros((7, 9, 3), dtype=np.uint8)

        image = gui._annotate_frame(frame)

        self.assertEqual(image.getpixel((4, 3)), (255, 255, 0))
        self.assertEqual(image.getpixel((3, 3)), (0, 0, 0))

    def test_annotated_frame_shows_midpoint_path_and_detected_ball_label(self):
        gui = AsvMonitorGui.__new__(AsvMonitorGui)
        gui.last_detections = {
            "red": [
                {
                    "bbox": [10, 10, 20, 20],
                    "estimated_range_m": 2.0,
                }
            ],
            "green": [],
        }
        gui.gate_debug = {
            "gate": {
                "id": "TEST",
                "red": [0.0, 4.0],
                "green": [2.0, 4.0],
                "center": [1.0, 4.0],
            },
            "robot_position": [0.0, 0.0],
            "robot_heading": math.pi / 2.0,
            "state": "DRIVE",
            "observed_pair": {
                "red_center_px": [20.0, 20.0],
                "green_center_px": None,
            },
        }
        frame = np.zeros((480, 640, 3), dtype=np.uint8)

        image = gui._annotate_frame(frame)

        self.assertEqual(image.getpixel((389, 360)), (255, 255, 0))
        self.assertEqual(image.getpixel((29, 20)), (255, 255, 0))


if __name__ == "__main__":
    unittest.main()

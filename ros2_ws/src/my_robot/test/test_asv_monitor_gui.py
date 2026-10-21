import json
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from PIL import Image as PilImage

from asv_monitor_gui import (
    AsvMonitorGui,
    box_sections,
    fit_image,
    frame_to_pil_image,
    message_to_rgb,
    photo_caption,
)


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


def image_message(encoding, pixels, step=None):
    pixels = np.asarray(pixels, dtype=np.uint8)
    height, width = pixels.shape[:2]
    channels = 1 if pixels.ndim == 2 else pixels.shape[2]
    step = width * channels if step is None else step
    rows = np.zeros((height, step), dtype=np.uint8)
    rows[:, : width * channels] = pixels.reshape(height, width * channels)
    return SimpleNamespace(
        encoding=encoding, height=height, width=width, step=step, data=rows.tobytes()
    )


class BoxPhotoSectionTests(unittest.TestCase):
    def test_sections_follow_the_visiting_order_blue_then_green(self):
        sections = box_sections()

        self.assertEqual([s["color"] for s in sections], ["blue", "green"])
        self.assertEqual([s["id"] for s in sections], ["G11", "G12"])
        self.assertEqual(sections[0]["topic"], "/asv/imaging/underwater_blue")
        self.assertEqual(sections[1]["topic"], "/asv/imaging/surface_green")
        self.assertEqual(sections[0]["info_topic"], "/asv/imaging/underwater_blue/info")
        self.assertEqual(sections[1]["info_topic"], "/asv/imaging/surface_green/info")
        self.assertIn("biru", sections[0]["title"])
        self.assertIn("hijau", sections[1]["title"])

    def test_message_to_rgb_handles_rgb_bgr_mono_and_row_padding(self):
        pixel = [[[10, 20, 30]]]
        self.assertEqual(message_to_rgb(image_message("rgb8", pixel)).tolist(), pixel)
        self.assertEqual(message_to_rgb(image_message("bgr8", pixel)).tolist(), [[[30, 20, 10]]])
        mono = message_to_rgb(image_message("mono8", [[7, 9]]))
        self.assertEqual(mono.tolist(), [[[7, 7, 7], [9, 9, 9]]])
        padded = message_to_rgb(image_message("rgb8", [[[1, 2, 3], [4, 5, 6]]], step=10))
        self.assertEqual(padded.tolist(), [[[1, 2, 3], [4, 5, 6]]])

    def test_message_to_rgb_rejects_unknown_encoding_and_short_frames(self):
        with self.assertRaises(ValueError):
            message_to_rgb(image_message("16UC1", [[1]]))
        short = image_message("rgb8", [[[1, 2, 3]]])
        short.height = 5
        with self.assertRaises(ValueError):
            message_to_rgb(short)

    def test_fit_image_keeps_the_aspect_ratio_and_never_upscales(self):
        big = fit_image(PilImage.new("RGB", (640, 480)), (316, 237))
        self.assertLessEqual(big.size[0], 316)
        self.assertLessEqual(big.size[1], 237)
        self.assertAlmostEqual(big.size[0] / big.size[1], 640 / 480, places=1)
        small = fit_image(PilImage.new("RGB", (100, 50)), (316, 237))
        self.assertEqual(small.size, (100, 50))

    def test_caption_before_and_after_the_photo(self):
        section = box_sections()[0]
        self.assertIn("menunggu", photo_caption(section, None))

        record = {"wall_time": 0, "box_visible": True, "box": {"estimated_range_m": 2.041}}
        caption = photo_caption(section, record)
        self.assertIn("G11", caption)
        self.assertIn("box terlihat: ya", caption)
        self.assertIn("jarak 2.04 m", caption)

        missed = photo_caption(section, {"box_visible": False, "box": None})
        self.assertIn("box terlihat: tidak", missed)
        self.assertNotIn("jarak", missed)

    def gui_with_widgets(self):
        gui = AsvMonitorGui.__new__(AsvMonitorGui)
        gui.box_sections = box_sections()
        gui.box_frames = {}
        gui.box_records = {}
        gui.box_dirty = set()
        gui.box_widgets = {
            s["label"]: {"image": Mock(), "caption": Mock()} for s in gui.box_sections
        }
        return gui

    def test_a_photo_message_is_stored_and_queued_for_drawing(self):
        gui = self.gui_with_widgets()

        gui._on_box_photo("surface_green", image_message("bgr8", [[[0, 255, 0]]]))

        self.assertEqual(gui.box_frames["surface_green"].tolist(), [[[0, 255, 0][::-1]]])
        self.assertEqual(gui.box_dirty, {"surface_green"})
        self.assertNotIn("underwater_blue", gui.box_frames)

    def test_a_bad_photo_message_shows_the_error_in_its_own_section(self):
        gui = self.gui_with_widgets()

        gui._on_box_photo("underwater_blue", image_message("16UC1", [[1]]))

        gui.box_widgets["underwater_blue"]["image"].configure.assert_called_once()
        self.assertEqual(gui.box_dirty, set())

    def test_the_record_updates_only_the_matching_caption(self):
        gui = self.gui_with_widgets()
        record = {"label": "underwater_blue", "box_visible": True, "box": {"estimated_range_m": 2.0}}

        gui._on_photo_record(SimpleNamespace(data=json.dumps(record)))

        gui.box_widgets["underwater_blue"]["caption"].configure.assert_called_once()
        gui.box_widgets["surface_green"]["caption"].configure.assert_not_called()
        self.assertEqual(gui.box_records["underwater_blue"], record)

    def test_unknown_labels_and_invalid_records_are_ignored(self):
        gui = self.gui_with_widgets()

        gui._on_photo_record(SimpleNamespace(data=json.dumps({"label": "dock"})))
        gui._on_photo_record(SimpleNamespace(data="not json"))

        self.assertEqual(gui.box_records, {})


if __name__ == "__main__":
    unittest.main()

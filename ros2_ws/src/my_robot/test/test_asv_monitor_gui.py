import unittest

import numpy as np

from asv_monitor_gui import frame_to_pil_image


class FrameToPilImageTests(unittest.TestCase):
    def test_preserves_frame_dimensions_and_rgb_pixels(self):
        frame = np.array([[[255, 0, 128], [1, 2, 3]]], dtype=np.uint8)

        image = frame_to_pil_image(frame)

        self.assertEqual(image.size, (2, 1))
        self.assertEqual(image.mode, "RGB")
        self.assertEqual(list(image.getdata()), [(255, 0, 128), (1, 2, 3)])


if __name__ == "__main__":
    unittest.main()

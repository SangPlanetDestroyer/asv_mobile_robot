import unittest
from pathlib import Path

import yaml

from asv_rviz_config import VIEWS, prepare_config

CONFIG = Path(__file__).resolve().parent.parent / "rviz" / "asv.rviz"


def views_of(text):
    return yaml.safe_load(text)["Visualization Manager"]["Views"]


class RvizConfigTests(unittest.TestCase):
    def setUp(self):
        self.text = CONFIG.read_text(encoding="utf-8")

    def test_the_saved_config_has_the_top_down_and_two_3d_views(self):
        saved = {item["Name"]: item["Class"] for item in views_of(self.text)["Saved"]}
        self.assertEqual(set(saved), set(VIEWS.values()))
        self.assertTrue(saved[VIEWS["top"]].endswith("TopDownOrtho"))
        self.assertTrue(saved[VIEWS["orbit"]].endswith("Orbit"))
        self.assertTrue(saved[VIEWS["follow"]].endswith("ThirdPersonFollower"))

    def test_the_default_view_is_the_top_down_one(self):
        current = views_of(prepare_config(self.text))["Current"]
        self.assertTrue(current["Class"].endswith("TopDownOrtho"))
        self.assertEqual(current["X"], -15)

    def test_3d_views_start_as_the_current_view(self):
        orbit = views_of(prepare_config(self.text, view="orbit"))["Current"]
        self.assertTrue(orbit["Class"].endswith("Orbit"))
        self.assertEqual(orbit["Name"], "Current View")
        follow = views_of(prepare_config(self.text, view="follow"))["Current"]
        self.assertEqual(follow["Target Frame"], "base_link")

    def test_right_field_moves_the_grid_and_every_view_to_x_15(self):
        config = yaml.safe_load(prepare_config(self.text, field="right", view="orbit"))
        manager = config["Visualization Manager"]
        grid = next(d for d in manager["Displays"] if d["Class"].endswith("Grid"))
        self.assertEqual(grid["Offset"]["X"], 15)
        self.assertEqual(manager["Views"]["Current"]["Focal Point"]["X"], 15)
        top = next(v for v in manager["Views"]["Saved"] if v["Name"] == VIEWS["top"])
        self.assertEqual(top["X"], 15)
        self.assertNotIn("-15", prepare_config(self.text, field="right"))

    def test_left_field_is_left_unchanged_and_unknown_views_are_rejected(self):
        self.assertEqual(yaml.safe_load(prepare_config(self.text)), yaml.safe_load(self.text))
        with self.assertRaises(ValueError):
            prepare_config(self.text, view="sideways")


if __name__ == "__main__":
    unittest.main()

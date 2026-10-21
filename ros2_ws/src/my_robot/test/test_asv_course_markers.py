import math
import unittest

from asv_course_markers import course_marker_specs
from asv_gate_checkpoint import DOCK_GATE, LEFT_LANE_GATES
from asv_mission_plan import COURSE_BOXES, DOCK, IMAGING_TARGETS, dock_stop_x


class CourseMarkerTests(unittest.TestCase):
    def setUp(self):
        self.specs = course_marker_specs()

    def by_ns(self, ns):
        return [s for s in self.specs if s["ns"] == ns]

    def test_every_marker_has_a_unique_id_inside_its_namespace(self):
        ids = [(s["ns"], s["id"]) for s in self.specs]
        self.assertEqual(len(ids), len(set(ids)))

    def test_all_ten_gates_have_red_left_and_green_right_balls_where_the_table_says(self):
        balls = {s["id"]: s for s in self.by_ns("gate_balls")}
        for number, gate in enumerate(LEFT_LANE_GATES, start=1):
            red, green = balls[number * 10 + 1], balls[number * 10 + 2]
            self.assertEqual(red["position"][:2], tuple(gate["red"]))
            self.assertEqual(green["position"][:2], tuple(gate["green"]))
            self.assertGreater(red["color"][0], red["color"][1])  # reddish
            self.assertGreater(green["color"][1], green["color"][0])  # greenish

    def test_gates_are_labelled_g01_to_g10_and_g13(self):
        labels = {s["text"] for s in self.by_ns("gate_labels")}
        self.assertEqual(labels, {f"G{n:02d}" for n in range(1, 11)} | {"G13"})

    def test_g13_uses_the_same_marker_set_as_the_other_gates_with_blue_balls(self):
        balls = {s["id"]: s for s in self.by_ns("gate_balls")}
        self.assertEqual(balls[131]["position"][:2], tuple(DOCK_GATE["red"]))
        self.assertEqual(balls[132]["position"][:2], tuple(DOCK_GATE["green"]))
        self.assertGreater(balls[131]["color"][2], balls[131]["color"][0])  # blue
        directions = {s["id"]: s for s in self.by_ns("gate_directions")}
        end = directions[13]["points"][1]
        self.assertAlmostEqual(end[0] - directions[13]["points"][0][0], 1.0)  # east

    def test_photo_stops_g11_and_g12_sit_at_the_last_viewpoint_of_their_box(self):
        stops = [s for s in self.by_ns("photo_stops") if s["type"] == "cylinder"]
        self.assertEqual(len(stops), 2)
        expected = {tuple(t["waypoints"][-1]) for t in IMAGING_TARGETS}
        self.assertEqual({s["position"][:2] for s in stops}, expected)
        texts = [s["text"] for s in self.by_ns("photo_stops") if s["type"] == "text"]
        self.assertTrue(any(t.startswith("G11") for t in texts))
        self.assertTrue(any(t.startswith("G12") for t in texts))

    def test_boxes_match_the_world_dimensions_and_rest_on_the_floor(self):
        boxes = self.by_ns("boxes")
        self.assertEqual(len(boxes), len(COURSE_BOXES))
        for spec, box in zip(boxes, COURSE_BOXES):
            self.assertEqual(spec["position"][:2], tuple(box["center"]))
            self.assertAlmostEqual(spec["position"][2], box["size"][2] / 2.0)
            self.assertEqual(spec["scale"], tuple(box["size"]))

    def test_dock_stop_marker_is_where_the_robot_stops(self):
        stop = next(s for s in self.by_ns("dock_stop") if s["type"] == "cylinder")
        self.assertAlmostEqual(stop["position"][0], dock_stop_x())
        self.assertAlmostEqual(stop["position"][1], DOCK["line_y"])

    def test_every_marker_has_a_valid_color_and_a_type_rviz_can_draw(self):
        for spec in self.specs:
            self.assertEqual(len(spec["color"]), 4)
            self.assertTrue(all(0.0 <= c <= 1.0 for c in spec["color"]))
            self.assertIn(spec["type"], ("sphere", "cube", "cylinder", "arrow", "text"))
            self.assertTrue("position" in spec or "points" in spec)
            if spec["type"] == "text":
                self.assertTrue(spec["text"])
            self.assertTrue(all(math.isfinite(v) for v in spec["scale"]))


if __name__ == "__main__":
    unittest.main()

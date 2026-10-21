import math
import re
import unittest
from pathlib import Path

from asv_course_markers import course_marker_specs
from asv_field_layout import FIELDS, field_dock_stop, field_mission_points, get_field
from asv_mission_plan import dock_line_command, dock_progress
from asv_pair_follower import PairFollower, pair_is_ordered
from asv_gate_checkpoint import GateCheckpointTracker

WORLD = Path(__file__).resolve().parent.parent / "worlds" / "asv_field.world"
BALL = re.compile(
    r'<visual name="ball_[a-z_0-9]+"><pose>([-\d.]+) ([-\d.]+) ([-\d.]+)[^<]*</pose>'
    r"<geometry><sphere>.*?<diffuse>([-\d.]+) ([-\d.]+) ([-\d.]+)"
)
BOX = re.compile(
    r'<visual name="(box_[a-z_]+)">\s*<pose>([-\d.]+) ([-\d.]+) ([-\d.]+)[^<]*</pose>\s*'
    r"<geometry><box><size>([-\d.]+) ([-\d.]+) ([-\d.]+)</size>"
)


def world_balls(side):
    balls = {"red": [], "green": [], "blue": []}
    for x, y, _z, r, g, b in BALL.findall(WORLD.read_text()):
        x, y, r, g, b = map(float, (x, y, r, g, b))
        if (x < 0.0) != (side == "left"):
            continue
        color = "red" if r > 0.6 and g < 0.3 else "green" if g > 0.6 and r < 0.3 else "blue" if b > 0.6 else None
        if color:
            balls[color].append((x, y))
    return balls


def side_of(direction, origin, point):
    """Cross product sign: positive when the point is on the left of the travel direction."""
    return direction[0] * (point[1] - origin[1]) - direction[1] * (point[0] - origin[0])


class FieldLayoutTests(unittest.TestCase):
    def test_both_fields_exist_and_unknown_ones_are_rejected(self):
        self.assertEqual(set(FIELDS), {"left", "right"})
        with self.assertRaises(ValueError):
            get_field("middle")

    def test_every_gate_ball_is_a_ball_of_that_color_in_the_world_and_none_is_left_out(self):
        for name in ("left", "right"):
            field = get_field(name)
            balls = world_balls(name)
            for color in ("red", "green"):
                used = [tuple(gate[color]) for gate in field["gates"]]
                for ball in used:
                    self.assertTrue(
                        any(math.dist(ball, other) < 0.02 for other in balls[color]),
                        f"{name} {color} {ball} not in the world",
                    )
                self.assertEqual(len(used), len(balls[color]))

    def test_the_dock_balls_are_the_blue_balls_of_the_world(self):
        for name in ("left", "right"):
            dock = get_field(name)["dock"]
            blue = world_balls(name)["blue"]
            self.assertEqual(len(blue), 3)
            for ball in dock["balls"]:
                self.assertTrue(any(math.dist(ball, other) < 0.02 for other in blue))

    def test_the_boxes_match_the_world(self):
        boxes = {n: (float(x), float(y)) for n, x, y, _z, *_ in BOX.findall(WORLD.read_text())}
        names = {"left": ("box_blue_left_outer", "box_green_left_inner", "box_brown_left_inner_end"),
                 "right": ("box_blue_right_outer", "box_green_right_inner", "box_brown_right_inner_end")}
        for name in ("left", "right"):
            for box, world_name in zip(get_field(name)["boxes"], names[name]):
                self.assertAlmostEqual(box["center"][0], boxes[world_name][0], places=2)
                self.assertAlmostEqual(box["center"][1], boxes[world_name][1], places=2)
        for name in ("left", "right"):
            for target, box in zip(get_field(name)["imaging_targets"], get_field(name)["boxes"]):
                self.assertEqual(tuple(target["box"]), tuple(box["center"]))

    def test_gates_are_1_8_m_wide_and_face_perpendicular_to_the_pair(self):
        for name in ("left", "right"):
            for gate in get_field(name)["gates"]:
                dx = gate["green"][0] - gate["red"][0]
                dy = gate["green"][1] - gate["red"][1]
                self.assertAlmostEqual(math.hypot(dx, dy), 1.8, delta=0.15, msg=gate["id"])
                cosine = abs(dx * gate["direction"][0] + dy * gate["direction"][1]) / math.hypot(dx, dy)
                self.assertLess(cosine, 0.25, gate["id"])  # direction is across the pair

    def test_left_color_is_on_the_robots_left_in_every_gate_of_each_field(self):
        for name in ("left", "right"):
            field = get_field(name)
            other = "green" if field["left_color"] == "red" else "red"
            for gate in field["gates"] + (field["dock_gate"],):
                if gate["id"] == "G13":
                    continue  # blue balls, the slots only name the sides
                center = ((gate["red"][0] + gate["green"][0]) / 2.0, (gate["red"][1] + gate["green"][1]) / 2.0)
                self.assertGreater(side_of(gate["direction"], center, gate[field["left_color"]]), 0.0, gate["id"])
                self.assertLess(side_of(gate["direction"], center, gate[other]), 0.0, gate["id"])

    def test_the_course_is_a_chain_from_the_spawn_through_all_gates_to_the_dock(self):
        for name in ("left", "right"):
            field = get_field(name)
            position = field["spawn"][:2]
            for gate in field["gates"]:
                center = ((gate["red"][0] + gate["green"][0]) / 2.0, (gate["red"][1] + gate["green"][1]) / 2.0)
                forward = (center[0] - position[0]) * gate["direction"][0] + (center[1] - position[1]) * gate["direction"][1]
                self.assertGreater(forward, 0.5, f"{name} {gate['id']} is not ahead along its direction")
                position = center

    def test_the_right_field_runs_the_course_the_other_way_round(self):
        left, right = get_field("left"), get_field("right")
        self.assertEqual(left["gates"][3]["direction"], (-1.0, 0.0))
        self.assertEqual(right["gates"][3]["direction"], (1.0, 0.0))
        self.assertEqual(right["dock_gate"]["direction"], (-1.0, 0.0))
        self.assertEqual(left["left_color"], "red")
        self.assertEqual(right["left_color"], "green")

    def test_dock_stop_is_short_of_the_balls_on_the_approach_side(self):
        for name in ("left", "right"):
            field = get_field(name)
            dock = field["dock"]
            stop = field_dock_stop(field)
            self.assertAlmostEqual(stop[1], dock["line_y"])
            distance_to_center = math.dist(stop, dock["center"])
            self.assertAlmostEqual(distance_to_center, dock["ball_radius"] + dock["front_offset"] + dock["stop_gap"])
            direction = dock["gate"]["direction"]
            self.assertLess((stop[0] - dock["center"][0]) * direction[0], 0.0)  # before the balls
            self.assertAlmostEqual(dock_progress(stop, dock), 0.0)
            behind = (stop[0] - direction[0], stop[1])
            self.assertAlmostEqual(dock_progress(behind, dock), -1.0)
            self.assertGreater(dock_progress((stop[0] + direction[0] * 0.1, stop[1]), dock), 0.0)

    def test_dock_entry_is_four_meters_before_the_gate_center_along_the_dock_line(self):
        dock = get_field("right")["dock"]
        self.assertAlmostEqual(dock["entry"][0], dock["center"][0] + 4.0)
        self.assertAlmostEqual(dock["entry"][1], dock["line_y"])
        self.assertAlmostEqual(abs(dock["heading"]), math.pi)

    def test_dock_line_command_steers_back_onto_the_line_facing_west(self):
        line = -12.8
        # facing west (pi), line to the south = to the left: turn left
        self.assertGreater(dock_line_command(-12.4, math.pi, line, direction_heading=math.pi), 0.0)
        self.assertLess(dock_line_command(-13.2, math.pi, line, direction_heading=math.pi), 0.0)
        self.assertAlmostEqual(dock_line_command(line, math.pi, line, direction_heading=math.pi), 0.0)
        # facing east it is the old behavior
        self.assertLess(dock_line_command(-12.4, 0.0, line), 0.0)

    def test_photo_stops_of_the_right_field_face_their_boxes(self):
        field = get_field("right")
        points = {p["id"]: p for p in field_mission_points(field)}
        self.assertEqual(set(points), {"G11", "G12"})
        for target in field["imaging_targets"]:
            stop = points[target["id"]]["position"]
            self.assertLess(math.dist(stop, target["box"]), 3.0)
            self.assertGreater(stop[0], 20.0)

    def test_course_markers_follow_the_field(self):
        specs = course_marker_specs("right")
        balls = {s["id"]: s for s in specs if s["ns"] == "gate_balls"}
        right = get_field("right")
        self.assertEqual(balls[11]["position"][:2], tuple(right["gates"][0]["red"]))
        self.assertEqual(balls[131]["position"][:2], tuple(right["dock_gate"]["red"]))
        self.assertGreater(min(s["position"][0] for s in specs if s["ns"] == "gate_balls"), 0.0)
        left_specs = course_marker_specs()
        self.assertLess(max(s["position"][0] for s in left_specs if s["ns"] == "gate_balls"), 0.0)


def mirrored_pair(left_color, mid_right, depth, width=1.8):
    """Pair with the `left_color` ball on the robot's left."""
    left_right_pos, right_right_pos = mid_right - width / 2.0, mid_right + width / 2.0
    positions = {left_color: left_right_pos, "green" if left_color == "red" else "red": right_right_pos}
    pair = {}
    for color, right_pos in positions.items():
        pair[f"{color}_bearing"] = math.atan2(right_pos, depth)
        pair[f"{color}_range"] = depth
    pair["bearing"] = (pair["red_bearing"] + pair["green_bearing"]) / 2.0
    pair["range"] = depth
    return pair


class MirroredColorTests(unittest.TestCase):
    def test_pair_order_depends_on_the_field_colors(self):
        red_left = mirrored_pair("red", 0.0, 3.0)
        green_left = mirrored_pair("green", 0.0, 3.0)
        self.assertTrue(pair_is_ordered(red_left, "red"))
        self.assertFalse(pair_is_ordered(red_left, "green"))
        self.assertTrue(pair_is_ordered(green_left, "green"))
        self.assertFalse(pair_is_ordered(green_left, "red"))

    def test_follower_drives_a_green_left_pair_only_on_the_right_field(self):
        pair = mirrored_pair("green", 0.0, 3.0)
        right = PairFollower(left_color="green")
        left = PairFollower()
        right.update(1.0, [pair], 1.0)
        left.update(1.0, [pair], 1.0)
        self.assertEqual(right.mode.value, "TRACK")
        self.assertNotEqual(left.mode.value, "TRACK")

    def test_aim_error_of_a_green_left_pair_points_to_its_middle(self):
        follower = PairFollower(left_color="green")
        follower.update(1.0, [mirrored_pair("green", 0.8, 3.0)], 1.0)
        self.assertGreater(follower.error, 0.0)  # the gate is to the right

    def test_unmatched_ball_turn_is_mirrored(self):
        for left_color, other in (("red", "green"), ("green", "red")):
            follower = PairFollower(left_color=left_color)
            self.assertLess(follower.update(1.0, [], 1.0, unmatched_color=left_color)[1], 0.0)
            follower = PairFollower(left_color=left_color)
            self.assertGreater(follower.update(1.0, [], 1.0, unmatched_color=other)[1], 0.0)

    def test_tracker_calls_a_swapped_order_inverted_only_for_the_matching_field(self):
        pair = {"red_x": 0.9, "green_x": -0.9}  # green on the left of the camera axis
        green_left = GateCheckpointTracker(left_color="green")
        red_left = GateCheckpointTracker()
        self.assertFalse(green_left._pair_order_is_inverted(pair))
        self.assertTrue(green_left._pair_order_is_correct(pair))
        self.assertTrue(red_left._pair_order_is_inverted(pair))
        self.assertFalse(red_left._pair_order_is_correct(pair))


if __name__ == "__main__":
    unittest.main()

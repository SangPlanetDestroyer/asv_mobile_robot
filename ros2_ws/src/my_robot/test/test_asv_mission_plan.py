import math
import unittest

from asv_gate_checkpoint import DOCK_GATE, LEFT_LANE_GATES
from asv_mission_plan import (
    DOCK,
    DOCK_APPROACH_DISTANCE,
    IMAGING_TARGETS,
    bearing_to,
    dock_stop_x,
    heading_hold_command,
    mission_points,
    box_centering_command,
    StallDetector,
    dock_line_command,
    docking_aim,
    docking_command,
    face_command,
    pick_box,
)
from asv_pair_follower import gate_center, gate_pre_approach


class MissionPlanTests(unittest.TestCase):
    def test_blue_box_is_photographed_before_the_green_box(self):
        self.assertEqual([t["color"] for t in IMAGING_TARGETS], ["blue", "green"])

    def test_viewpoints_keep_clear_of_both_boxes(self):
        # blue box 1.55 x 0.80 at (-24.85,-8.78), green box 1.35 x 0.75 at (-22.05,-12.08)
        boxes = (((-24.85, -8.78), 0.775, 0.4), ((-22.05, -12.08), 0.675, 0.375))
        points = [wp for target in IMAGING_TARGETS for wp in target["waypoints"]]
        points.append(DOCK["entry"])
        for point in points:
            for (cx, cy), half_x, half_y in boxes:
                outside_x = abs(point[0] - cx) - half_x
                outside_y = abs(point[1] - cy) - half_y
                self.assertGreater(max(outside_x, outside_y), 1.0, f"{point} too close to a box")

    def test_the_box_is_in_front_of_the_last_viewpoint(self):
        for target in IMAGING_TARGETS:
            viewpoint = target["waypoints"][-1]
            distance = math.dist(viewpoint, target["box"])
            self.assertTrue(1.5 <= distance <= 3.0, distance)

    def test_dock_entry_is_on_the_dock_line_in_front_of_the_balls(self):
        entry = DOCK["entry"]
        self.assertAlmostEqual(entry[1], DOCK["line_y"])
        self.assertAlmostEqual(DOCK["center"][0] - entry[0], DOCK_APPROACH_DISTANCE)
        self.assertLess(abs(entry[1] - DOCK["balls"][1][1]), 0.1)  # in line with the middle ball
        self.assertEqual(DOCK["heading"], 0.0)

    def test_g13_is_a_gate_in_the_same_form_as_g01_to_g10(self):
        reference = LEFT_LANE_GATES[0]
        self.assertEqual(set(DOCK_GATE), set(reference))
        self.assertEqual(DOCK_GATE["id"], "G13")
        # red is the left ball and green the right one for a robot travelling along `direction`
        direction = DOCK_GATE["direction"]
        left_of = lambda ball: direction[0] * (ball[1] - DOCK_GATE["green"][1]) - direction[1] * (ball[0] - DOCK_GATE["green"][0])
        self.assertGreater(left_of(DOCK_GATE["red"]), 0.0)
        self.assertAlmostEqual(gate_center(DOCK_GATE)[1], (-11.95 - 13.70) / 2.0)
        self.assertEqual(DOCK["entry"], gate_pre_approach(DOCK_GATE, DOCK_APPROACH_DISTANCE))

    def test_bearing_and_face_command(self):
        self.assertAlmostEqual(bearing_to((0.0, 0.0), (0.0, -3.0)), -math.pi / 2)
        angular, done = face_command(0.5)
        self.assertGreater(angular, 0.0)
        self.assertFalse(done)
        self.assertEqual(face_command(0.03), (0.0, True))
        self.assertEqual(face_command(-2.0)[0], -0.6)

    def test_box_centering_turns_toward_the_box(self):
        right = box_centering_command({"bearing_rad": 0.2})
        left = box_centering_command({"bearing_rad": -0.2})
        self.assertLess(right[0], 0.0)
        self.assertGreater(left[0], 0.0)
        self.assertEqual(box_centering_command({"bearing_rad": 0.01}), (0.0, True))

    def test_pick_box_skips_slivers(self):
        slivers = [{"width_px": 30, "bearing_rad": 0.0}]
        self.assertIsNone(pick_box(slivers))
        self.assertIsNone(pick_box([]))
        wide = {"width_px": 200, "bearing_rad": 0.0}
        self.assertIs(pick_box([wide, slivers[0]]), wide)

    def test_docking_aims_at_the_middle_of_the_cluster(self):
        balls = [
            {"estimated_range_m": 4.0, "bearing_rad": -0.2},
            {"estimated_range_m": 4.1, "bearing_rad": 0.0},
            {"estimated_range_m": 4.3, "bearing_rad": 0.2},
            {"estimated_range_m": 9.0, "bearing_rad": 0.9},  # far away, not part of the cluster
        ]
        bearing, nearest = docking_aim(balls)
        self.assertAlmostEqual(bearing, 0.0, places=6)
        self.assertEqual(nearest, 4.0)
        self.assertIsNone(docking_aim([]))

    def test_docking_does_not_trust_a_partial_cluster(self):
        two = [
            {"estimated_range_m": 4.0, "bearing_rad": 0.05},
            {"estimated_range_m": 4.1, "bearing_rad": 0.2},
        ]
        self.assertIsNone(docking_aim(two))
        self.assertIsNotNone(docking_aim(two, minimum_balls=2))

    def test_dock_line_command_steers_back_to_the_line(self):
        line = DOCK["line_y"]
        self.assertAlmostEqual(dock_line_command(line, 0.0, line), 0.0)
        self.assertLess(dock_line_command(line + 0.4, 0.0, line), 0.0)  # north of the line: turn right
        self.assertGreater(dock_line_command(line - 0.4, 0.0, line), 0.0)  # south: turn left
        self.assertLessEqual(abs(dock_line_command(line + 5.0, 0.0, line)), 0.5)

    def test_stall_detector_fires_only_after_standing_still_while_driving(self):
        detector = StallDetector(window=1.5, movement=0.03)
        position = (-5.6, -12.75)
        self.assertFalse(detector.update(0.0, position, True))
        self.assertFalse(detector.update(1.0, position, True))
        self.assertTrue(detector.update(1.6, position, True))

        moving = StallDetector()
        for step in range(30):
            self.assertFalse(moving.update(step * 0.1, (step * 0.05, 0.0), True))

        idle = StallDetector()
        idle.update(0.0, position, False)
        self.assertFalse(idle.update(5.0, position, False))  # not driving: not a stall

    def test_dock_stop_leaves_a_gap_in_front_of_the_balls(self):
        ball_x = DOCK["balls"][1][0]
        front = dock_stop_x() + DOCK["front_offset"]  # front of the robot
        widest_point = ball_x - DOCK["ball_radius"]
        self.assertAlmostEqual(widest_point - front, DOCK["stop_gap"])
        self.assertAlmostEqual(dock_stop_x(0.0) - dock_stop_x(0.3), 0.3)  # a bigger gap stops earlier
        self.assertLess(dock_stop_x(), ball_x - 0.4)

    def test_docking_command(self):
        linear, angular = docking_command(0.2)
        self.assertEqual(linear, 0.30)
        self.assertLess(angular, 0.0)

    def test_photo_stops_are_g11_and_g12_in_visiting_order(self):
        points = mission_points()
        self.assertEqual([p["id"] for p in points], ["G11", "G12"])
        self.assertEqual([p["label"] for p in points], ["underwater_blue", "surface_green"])

    def test_g11_and_g12_stop_in_front_of_their_box_facing_it(self):
        points = mission_points()
        for point, target in zip(points[:2], IMAGING_TARGETS):
            self.assertEqual(point["position"], target["waypoints"][-1])
            to_box = bearing_to(point["position"], target["box"])
            self.assertAlmostEqual(math.atan2(math.sin(point["heading"] - to_box), math.cos(point["heading"] - to_box)), 0.0)
        # the blue box is north of its stop point, the green box south of its stop point
        self.assertAlmostEqual(points[0]["heading"], math.pi / 2, places=2)
        self.assertAlmostEqual(points[1]["heading"], -math.pi / 2, places=2)

    def test_heading_hold_turns_back_toward_the_reference(self):
        self.assertEqual(heading_hold_command(0.0, 0.0), 0.0)
        self.assertLess(heading_hold_command(0.0, 0.2), 0.0)  # drifted left: turn right
        self.assertGreater(heading_hold_command(0.0, -0.2), 0.0)
        self.assertLessEqual(abs(heading_hold_command(0.0, 3.0)), 0.5)
        # across the +-pi seam the short way round is used
        # reference 3.10 rad, heading -3.10 rad (= 3.18): the short way round is a small right turn
        self.assertLess(heading_hold_command(3.1, -3.1), 0.0)
        self.assertLess(abs(heading_hold_command(3.1, -3.1)), 0.2)


if __name__ == "__main__":
    unittest.main()

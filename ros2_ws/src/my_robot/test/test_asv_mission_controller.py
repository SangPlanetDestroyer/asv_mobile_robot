import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from asv_gate_checkpoint import GateState
from asv_mission_controller import (
    AsvMissionController,
    MissionState,
    compute_drive_command,
    fuzzy_pair_centering_command,
    gate_navigation_target,
    gate_search_turn,
    normalize_angle,
    normalize_angle_prefer_left,
    pair_order_correction_turn,
    pair_centerline_error,
    unmatched_color_search_turn,
)


TEST_GATE = {
    "red": (-0.9, 5.68),
    "green": (0.68, 5.61),
    "direction": (0.0, 1.0),
}


class DriveCommandTests(unittest.TestCase):
    def setUp(self):
        self.parameters = {
            "cruise_speed": 0.55,
            "speed_scale": 1.0,
            "distance": 2.0,
            "lookahead": 1.2,
            "angular_velocity": 0.0,
            "max_angular_speed": 1.2,
            "turn_in_place_threshold": 0.35,
        }

    def command_for_heading(self, heading_error):
        return compute_drive_command(
            **self.parameters,
            heading_error=heading_error,
        )

    def test_sharp_turn_rotates_in_place_in_requested_direction(self):
        forward_speed, angular_speed = self.command_for_heading(0.8)
        reverse_forward_speed, reverse_angular_speed = self.command_for_heading(-0.8)

        self.assertEqual(forward_speed, 0.0)
        self.assertEqual(reverse_forward_speed, 0.0)
        self.assertGreater(angular_speed, 0.0)
        self.assertLess(reverse_angular_speed, 0.0)

    def test_small_heading_error_keeps_forward_motion(self):
        forward_speed, angular_speed = self.command_for_heading(0.3)

        self.assertGreater(forward_speed, 0.0)
        self.assertGreater(angular_speed, 0.0)

    def test_turn_speed_is_capped(self):
        _, angular_speed = self.command_for_heading(2.0)

        self.assertEqual(angular_speed, self.parameters["max_angular_speed"])

    def test_fuzzy_pair_centering_turns_toward_camera_centerline(self):
        right_turn, _ = fuzzy_pair_centering_command(
            0.2, False, self.parameters["max_angular_speed"]
        )
        left_turn, _ = fuzzy_pair_centering_command(
            -0.2, False, self.parameters["max_angular_speed"]
        )

        self.assertLess(right_turn, 0.0)
        self.assertGreater(left_turn, 0.0)

    def test_fuzzy_output_increases_with_offset_and_is_capped(self):
        small_turn, _ = fuzzy_pair_centering_command(
            -0.12, False, self.parameters["max_angular_speed"]
        )
        larger_turn, _ = fuzzy_pair_centering_command(
            -0.6, False, self.parameters["max_angular_speed"]
        )
        capped_turn, _ = fuzzy_pair_centering_command(
            -1.2, False, 0.5
        )

        self.assertGreater(abs(larger_turn), abs(small_turn))
        self.assertEqual(capped_turn, 0.5)

    def test_pair_centering_hysteresis_uses_separate_enter_and_exit_thresholds(self):
        angular_speed, is_centered = fuzzy_pair_centering_command(
            0.03, False, self.parameters["max_angular_speed"]
        )
        self.assertEqual(angular_speed, 0.0)
        self.assertTrue(is_centered)

        angular_speed, is_centered = fuzzy_pair_centering_command(
            0.06, is_centered, self.parameters["max_angular_speed"]
        )
        self.assertEqual(angular_speed, 0.0)
        self.assertTrue(is_centered)

        angular_speed, is_centered = fuzzy_pair_centering_command(
            0.09, is_centered, self.parameters["max_angular_speed"]
        )
        self.assertLess(angular_speed, 0.0)
        self.assertFalse(is_centered)

    def test_centering_reenters_deadband_at_inner_threshold(self):
        angular_speed, is_centered = fuzzy_pair_centering_command(
            0.03, False, self.parameters["max_angular_speed"]
        )
        self.assertEqual(angular_speed, 0.0)

        angular_speed, is_centered = fuzzy_pair_centering_command(
            0.04, is_centered, self.parameters["max_angular_speed"]
        )
        self.assertEqual(angular_speed, 0.0)
        self.assertTrue(is_centered)

    def test_pair_centerline_error_balances_red_and_green_against_camera_line(self):
        self.assertAlmostEqual(pair_centerline_error(-0.15, 0.25), 0.05)
        self.assertAlmostEqual(pair_centerline_error(-0.2, 0.2), 0.0)

    def test_missing_visual_pair_publishes_stop(self):
        controller = AsvMissionController.__new__(AsvMissionController)
        controller.state = MissionState.FOLLOW_ROUTE
        controller.gate_tracker = SimpleNamespace(
            candidate_pairs=Mock(return_value=[])
        )
        controller.vision_detections = {}
        controller.position = (0.0, 0.0)
        controller.heading = 0.0
        controller._vision_is_fresh = Mock(return_value=True)
        controller.pair_centering_is_centered = True
        controller.publish_stop = Mock()

        controller.run_state(1.0)

        controller.publish_stop.assert_called_once_with()
        self.assertFalse(controller.pair_centering_is_centered)

    def test_visual_pair_control_moves_forward_and_centers_with_angular_velocity(self):
        controller = AsvMissionController.__new__(AsvMissionController)
        controller.pair_centering_is_centered = False
        controller.max_angular_speed = 1.2
        controller.cruise_speed = 0.55
        controller.cmd_pub = Mock()
        command = SimpleNamespace(
            linear=SimpleNamespace(x=0.0),
            angular=SimpleNamespace(z=0.0),
        )

        with patch("asv_mission_controller.Twist", return_value=command):
            controller.follow_visual_pair({"red_bearing": -0.1, "green_bearing": 0.3})

        controller.cmd_pub.publish.assert_called_once_with(command)
        self.assertEqual(command.linear.x, 0.55)
        self.assertLess(command.angular.z, 0.0)

    def test_reverse_heading_tie_always_prefers_left(self):
        self.assertEqual(normalize_angle_prefer_left(math.pi - 0.04), math.pi)
        self.assertEqual(normalize_angle_prefer_left(-math.pi + 0.04), math.pi)

    def test_pair_order_correction_turns_opposite_to_scan_direction(self):
        self.assertLess(pair_order_correction_turn(1), 0.0)
        self.assertGreater(pair_order_correction_turn(-1), 0.0)

    def test_unmatched_nearest_red_turns_right_and_green_turns_left(self):
        self.assertLess(unmatched_color_search_turn("red"), 0.0)
        self.assertGreater(unmatched_color_search_turn("green"), 0.0)
        self.assertIsNone(unmatched_color_search_turn(None))

    def test_gate_targets_stage_midpoint_and_exit_in_traversal_order(self):
        approach = gate_navigation_target(TEST_GATE, GateState.SEARCH)
        midpoint = gate_navigation_target(TEST_GATE, GateState.DRIVE)
        exit_target = gate_navigation_target(
            TEST_GATE,
            GateState.DRIVE,
            pass_tracking=True,
        )

        self.assertAlmostEqual(approach[0], -0.11)
        self.assertAlmostEqual(approach[1], 2.145)
        self.assertAlmostEqual(midpoint[0], -0.11)
        self.assertAlmostEqual(midpoint[1], 5.645)
        self.assertAlmostEqual(exit_target[0], -0.11)
        self.assertAlmostEqual(exit_target[1], 6.845)

    def test_search_turn_sweeps_180_degrees_each_way(self):
        heading = -math.pi / 2.0
        direction = 1
        scanning = True
        scan_offset = -math.pi
        last_heading = heading

        for _ in range(100):
            heading = normalize_angle(heading + 0.1)
            heading_delta = normalize_angle(heading - last_heading)
            _, direction, scanning, scan_offset = gate_search_turn(
                TEST_GATE,
                heading=heading,
                angular_velocity=0.0,
                scan_direction=direction,
                scanning=scanning,
                scan_offset=scan_offset,
                heading_delta=heading_delta,
            )
            last_heading = heading
            if direction < 0:
                break

        self.assertEqual(direction, -1)
        self.assertTrue(scanning)
        self.assertGreaterEqual(scan_offset, math.pi)

        for _ in range(100):
            heading = normalize_angle(heading - 0.1)
            heading_delta = normalize_angle(heading - last_heading)
            _, direction, scanning, scan_offset = gate_search_turn(
                TEST_GATE,
                heading=heading,
                angular_velocity=0.0,
                scan_direction=direction,
                scanning=scanning,
                scan_offset=scan_offset,
                heading_delta=heading_delta,
            )
            last_heading = heading
            if direction > 0:
                break

        self.assertEqual(direction, 1)
        self.assertTrue(scanning)
        self.assertLessEqual(scan_offset, -math.pi)

    def test_search_turn_rotates_toward_gate_heading(self):
        angular_speed, direction, scanning, scan_offset = gate_search_turn(
            TEST_GATE,
            heading=0.0,
            angular_velocity=0.0,
            scan_direction=1,
            scanning=False,
        )

        self.assertLess(angular_speed, 0.0)
        self.assertEqual(direction, 1)
        self.assertFalse(scanning)
        self.assertEqual(scan_offset, 0.0)

        angular_speed, direction, scanning, scan_offset = gate_search_turn(
            TEST_GATE,
            heading=-math.pi / 2.0,
            angular_velocity=0.0,
            scan_direction=direction,
            scanning=scanning,
        )
        self.assertGreater(angular_speed, 0.0)
        self.assertTrue(scanning)
        self.assertEqual(scan_offset, -math.pi)


if __name__ == "__main__":
    unittest.main()

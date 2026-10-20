import math
import unittest

from asv_gate_checkpoint import GateState
from asv_mission_controller import (
    compute_drive_command,
    gate_navigation_target,
    gate_search_turn,
    normalize_angle_prefer_left,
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

    def test_reverse_heading_tie_always_prefers_left(self):
        self.assertEqual(normalize_angle_prefer_left(math.pi - 0.04), math.pi)
        self.assertEqual(normalize_angle_prefer_left(-math.pi + 0.04), math.pi)

    def test_gate_targets_stage_midpoint_and_exit_in_traversal_order(self):
        approach = gate_navigation_target(TEST_GATE, GateState.SEARCH)
        midpoint = gate_navigation_target(TEST_GATE, GateState.ALIGN)
        exit_target = gate_navigation_target(TEST_GATE, GateState.VERIFY_PASS)

        self.assertAlmostEqual(approach[0], -0.11)
        self.assertAlmostEqual(approach[1], 2.145)
        self.assertAlmostEqual(midpoint[0], -0.11)
        self.assertAlmostEqual(midpoint[1], 5.645)
        self.assertAlmostEqual(exit_target[0], -0.11)
        self.assertAlmostEqual(exit_target[1], 6.845)

    def test_terminal_gate_states_do_not_produce_motion_targets(self):
        self.assertIsNone(gate_navigation_target(TEST_GATE, GateState.COMPLETE))
        self.assertIsNone(gate_navigation_target(TEST_GATE, GateState.MISSED))

    def test_search_turn_sweeps_90_degrees_right_then_reverses(self):
        sweep_speed, direction, scanning = gate_search_turn(
            TEST_GATE,
            heading=math.pi / 2.0,
            angular_velocity=0.0,
            scan_direction=1,
            scanning=True,
        )
        upper_limit_speed, upper_direction, scanning = gate_search_turn(
            TEST_GATE,
            heading=math.pi / 2.0 + math.pi / 2.0 + 0.01,
            angular_velocity=0.0,
            scan_direction=direction,
            scanning=True,
        )
        lower_limit_speed, lower_direction, scanning = gate_search_turn(
            TEST_GATE,
            heading=math.pi / 2.0 - math.pi / 2.0 - 0.01,
            angular_velocity=0.0,
            scan_direction=upper_direction,
            scanning=True,
        )

        self.assertGreater(sweep_speed, 0.0)
        self.assertTrue(scanning)
        self.assertEqual(direction, 1)
        self.assertLess(upper_limit_speed, 0.0)
        self.assertEqual(upper_direction, -1)
        self.assertGreater(lower_limit_speed, 0.0)
        self.assertEqual(lower_direction, 1)
        self.assertTrue(scanning)

    def test_search_turn_rotates_toward_gate_heading(self):
        angular_speed, direction, scanning = gate_search_turn(
            TEST_GATE,
            heading=0.0,
            angular_velocity=0.0,
            scan_direction=1,
            scanning=False,
        )

        self.assertGreater(angular_speed, 0.0)
        self.assertEqual(direction, 1)
        self.assertFalse(scanning)

        angular_speed, direction, scanning = gate_search_turn(
            TEST_GATE,
            heading=math.pi / 2.0,
            angular_velocity=0.0,
            scan_direction=direction,
            scanning=scanning,
        )
        self.assertGreater(angular_speed, 0.0)
        self.assertTrue(scanning)


if __name__ == "__main__":
    unittest.main()

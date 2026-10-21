import math
import unittest

from asv_pair_follower import (
    FollowMode,
    PairFollower,
    pair_aim_error,
    pair_geometry,
    pair_is_ordered,
)


def make_pair(mid_right, depth, width=1.8, tilt=0.0):
    """Pair whose balls sit symmetrically around (mid_right, depth)."""
    red_right = mid_right - width / 2.0
    green_right = mid_right + width / 2.0
    red_depth = depth - tilt
    green_depth = depth + tilt
    red_bearing = math.atan2(red_right, red_depth)
    green_bearing = math.atan2(green_right, green_depth)
    return {
        "red_bearing": red_bearing,
        "green_bearing": green_bearing,
        "red_range": red_depth,
        "green_range": green_depth,
        "bearing": (red_bearing + green_bearing) / 2.0,
        "range": depth,
    }


class PairGeometryTests(unittest.TestCase):
    def test_symmetric_pair_has_zero_offset_and_forward_normal(self):
        (mid_right, mid_forward), normal, width = pair_geometry(make_pair(0.0, 3.0))

        self.assertAlmostEqual(mid_right, 0.0)
        self.assertAlmostEqual(mid_forward, 3.0)
        self.assertAlmostEqual(normal[0], 0.0)
        self.assertAlmostEqual(normal[1], 1.0)
        self.assertAlmostEqual(width, 1.8)

    def test_midpoint_uses_depth_so_unequal_ranges_do_not_skew_it(self):
        (mid_right, mid_forward), _, _ = pair_geometry(make_pair(0.5, 3.0, tilt=0.3))

        self.assertAlmostEqual(mid_right, 0.5)
        self.assertAlmostEqual(mid_forward, 3.0)

    def test_aim_error_is_positive_when_gate_is_to_the_right(self):
        self.assertGreater(pair_aim_error(make_pair(0.8, 3.0)), 0.0)
        self.assertLess(pair_aim_error(make_pair(-0.8, 3.0)), 0.0)
        self.assertAlmostEqual(pair_aim_error(make_pair(0.0, 3.0)), 0.0)

    def test_red_must_be_left_of_green(self):
        pair = make_pair(0.0, 3.0)
        self.assertTrue(pair_is_ordered(pair))
        pair["red_bearing"], pair["green_bearing"] = (
            pair["green_bearing"],
            pair["red_bearing"],
        )
        self.assertFalse(pair_is_ordered(pair))


class PairFollowerTests(unittest.TestCase):
    def setUp(self):
        self.follower = PairFollower()
        self.time = 0.0

    def step(self, pairs, fresh=True, dt=0.05):
        self.time += dt
        measurement = self.time if fresh else self.time - 5.0
        return self.follower.update(self.time, pairs, measurement)

    def test_centered_pair_drives_straight_at_cruise_speed(self):
        linear, angular = self.step([make_pair(0.0, 3.0)])

        self.assertEqual(self.follower.mode, FollowMode.TRACK)
        self.assertAlmostEqual(linear, 0.55)
        self.assertAlmostEqual(angular, 0.0)

    def test_gate_on_the_right_turns_right_and_left_turns_left(self):
        _, right_turn = self.step([make_pair(0.7, 3.0)])
        self.follower.reset()
        _, left_turn = self.step([make_pair(-0.7, 3.0)])

        self.assertLess(right_turn, 0.0)
        self.assertGreater(left_turn, 0.0)

    def test_steering_is_continuous_around_the_deadband(self):
        outputs = []
        for error in (0.015, 0.02, 0.025, 0.03):
            follower = PairFollower(measurement_smoothing=1.0)
            pair = make_pair(3.0 * math.tan(error), 3.0)
            outputs.append(abs(follower.update(1.0, [pair], 1.0)[1]))

        self.assertEqual(outputs[0], 0.0)
        for before, after in zip(outputs, outputs[1:]):
            self.assertLess(after - before, 0.05)

    def test_angular_speed_is_capped_and_speed_never_stops_while_tracking(self):
        linear, angular = self.step([make_pair(2.5, 1.5)])

        self.assertEqual(angular, -1.2)
        self.assertGreaterEqual(linear, 0.55 * 0.35 - 1e-9)

    def test_inverted_pair_is_not_driven_through(self):
        pair = make_pair(0.0, 3.0)
        pair["red_bearing"], pair["green_bearing"] = (
            pair["green_bearing"],
            pair["red_bearing"],
        )

        self.step([pair])

        self.assertNotEqual(self.follower.mode, FollowMode.TRACK)

    def test_tracked_pair_is_kept_when_a_different_pair_is_slightly_nearer(self):
        tracked = make_pair(0.0, 3.0)
        self.step([tracked])
        other = make_pair(1.2, 2.8)
        same = make_pair(0.05, 2.95)

        selected = self.follower.select_pair([other, same])

        self.assertIs(selected, same)

    def test_nearest_pair_is_used_when_nothing_is_tracked(self):
        near = make_pair(0.0, 2.0)
        far = make_pair(0.0, 3.8)

        self.assertIs(self.follower.select_pair([far, near]), near)

    def test_pair_lost_near_gate_coasts_straight_through_it(self):
        self.step([make_pair(0.0, 1.6)])
        distance = 0.0
        for _ in range(60):
            linear, angular = self.step([])
            self.assertEqual(self.follower.mode, FollowMode.COAST)
            self.assertGreater(linear, 0.0)
            self.assertEqual(angular, 0.0)
            distance += linear * 0.05

        self.assertLess(distance, 1.6 + 0.6 + 1.0)

    def test_coast_ends_after_gate_length_and_search_begins(self):
        self.step([make_pair(0.0, 1.0)])
        modes = [self.step([]) and self.follower.mode for _ in range(120)]

        self.assertIn(FollowMode.COAST, modes)
        self.assertEqual(modes[-1], FollowMode.SEARCH)

    def test_far_dropout_only_coasts_briefly_before_searching(self):
        self.step([make_pair(0.0, 4.0)])
        for _ in range(8):
            self.step([])
        self.assertEqual(self.follower.mode, FollowMode.COAST)
        for _ in range(10):
            self.step([])

        self.assertEqual(self.follower.mode, FollowMode.SEARCH)

    def test_stale_measurement_is_treated_as_lost(self):
        self.step([make_pair(0.0, 3.0)])
        self.step([make_pair(0.0, 3.0)], fresh=False)

        self.assertEqual(self.follower.mode, FollowMode.COAST)

    def test_reacquired_pair_resumes_tracking(self):
        self.step([make_pair(0.0, 1.6)])
        for _ in range(10):
            self.step([])
        self.step([make_pair(0.2, 3.0)])

        self.assertEqual(self.follower.mode, FollowMode.TRACK)

    def test_search_without_any_pair_creeps_forward_before_sweeping(self):
        linear, angular = self.step([])
        self.assertEqual(self.follower.mode, FollowMode.SEARCH)
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)

        moved = 0.0
        sweep_started = False
        for _ in range(400):
            linear, angular = self.step([])
            moved += linear * 0.05
            if angular != 0.0:
                sweep_started = True
                break

        self.assertTrue(sweep_started)
        self.assertAlmostEqual(moved, 1.5, delta=0.2)

    def test_search_after_passing_sweeps_toward_configured_side_first(self):
        for direction in (1.0, -1.0):
            follower = PairFollower(search_turn_direction=direction)
            follower.update(1.0, [make_pair(0.0, 1.0)], 1.0)
            time = 1.0
            first_turn = 0.0
            for _ in range(400):
                time += 0.05
                linear, angular = follower.update(time, [], 0.0)
                if follower.mode == FollowMode.SEARCH and angular != 0.0:
                    first_turn = angular
                    break

            self.assertEqual(math.copysign(1.0, first_turn), direction)
            self.assertEqual(linear, 0.0)


if __name__ == "__main__":
    unittest.main()

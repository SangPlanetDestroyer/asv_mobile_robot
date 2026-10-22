import math
import unittest

from asv_pair_follower import (
    FollowMode,
    PairFollower,
    gate_center,
    gate_pre_approach,
    gate_guidance,
    gate_path,
    polyline_carrot,
    pair_aim_error,
    pair_midpoint,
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
    def test_symmetric_pair_has_zero_offset(self):
        mid_right, mid_forward = pair_midpoint(make_pair(0.0, 3.0))

        self.assertAlmostEqual(mid_right, 0.0)
        self.assertAlmostEqual(mid_forward, 3.0)

    def test_midpoint_uses_depth_so_unequal_ranges_do_not_skew_it(self):
        mid_right, mid_forward = pair_midpoint(make_pair(0.5, 3.0, tilt=0.3))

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
        self.step([make_pair(0.2, 1.5)])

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

    def test_next_gate_is_ignored_while_driving_through_the_current_one(self):
        self.step([make_pair(0.0, 1.6)])
        linear, angular = self.step([make_pair(-1.0, 3.4)])

        self.assertEqual(self.follower.mode, FollowMode.COAST)
        self.assertEqual(angular, 0.0)
        self.assertGreater(linear, 0.0)

    def test_same_gate_detected_again_while_passing_resumes_tracking(self):
        self.step([make_pair(0.0, 1.6)])
        for _ in range(4):
            self.step([])
        self.step([make_pair(0.05, 1.3)])

        self.assertEqual(self.follower.mode, FollowMode.TRACK)

    def test_next_gate_is_accepted_after_the_gate_plane_is_crossed(self):
        self.step([make_pair(0.0, 1.6)])
        while True:
            self.step([make_pair(-1.0, 3.4)])
            if self.follower.lost_travel >= self.follower.coast_distance:
                break
        self.step([make_pair(-1.0, 1.8)])

        self.assertEqual(self.follower.mode, FollowMode.TRACK)

    def test_search_sweep_uses_measured_heading_instead_of_commands(self):
        follower = PairFollower(search_turn_direction=1.0)
        follower.update(0.0, [make_pair(0.0, 1.0)], 0.0, heading=0.0)
        time = 0.0
        heading = 0.0
        turns = []
        for _ in range(2000):
            time += 0.05
            linear, angular = follower.update(time, [], 0.0, heading=heading)
            if follower.mode == FollowMode.SEARCH and angular != 0.0:
                heading += 0.5 * angular * 0.05  # robot only follows half of the command
                turns.append(heading)
            if turns and turns[-1] > 1.7 and angular < 0.0:
                break

        self.assertGreaterEqual(max(turns), 1.69)
        self.assertLess(max(turns), 1.85)

    def test_search_turns_toward_the_missing_partner_instead_of_creeping(self):
        follower = PairFollower()
        linear, angular = follower.update(1.0, [], 1.0, unmatched_color="green")
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)  # nearest ball is green: its red partner is on the left

        linear, angular = follower.update(1.05, [], 1.05, unmatched_color="red")
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)  # nearest ball is red: its green partner is on the right

    def test_no_unmatched_ball_keeps_normal_search(self):
        follower = PairFollower()
        linear, angular = follower.update(1.0, [], 1.0, unmatched_color=None)
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_exit_clearance_ends_coast_before_the_gate_plane(self):
        self.step([make_pair(0.0, 1.5)])
        self.assertAlmostEqual(self.follower.last_range, 1.5)
        self.step([])
        self.assertAlmostEqual(self.follower.coast_distance, 1.4)

    def test_coast_keeps_going_past_the_release_point_until_the_gate_is_behind(self):
        self.step([make_pair(0.0, 1.5)])
        self.step([])
        release, end = self.follower.coast_distance, self.follower.coast_end
        self.assertAlmostEqual(release, 1.4)
        self.assertAlmostEqual(end, 2.0)
        while self.follower.lost_travel < end - 0.05:
            self.step([])
            self.assertEqual(self.follower.mode, FollowMode.COAST)
        self.assertGreater(self.follower.lost_travel, release)

    def test_dropout_far_from_the_gate_fades_out_the_last_steering(self):
        _, tracked = self.step([make_pair(0.8, 4.0)])
        self.assertLess(tracked, 0.0)
        _, first = self.step([])
        for _ in range(8):
            _, later = self.step([])

        self.assertLess(first, 0.0)
        self.assertLess(abs(later), abs(first))
        self.assertEqual(self.follower.mode, FollowMode.COAST)

    def test_search_sweeps_a_narrow_arc_first_and_widens_when_nothing_is_found(self):
        follower = PairFollower(search_turn_direction=1.0)
        follower.update(0.0, [make_pair(0.0, 1.0)], 0.0, heading=0.0)
        time, heading = 0.0, 0.0
        extremes = []
        last_sign = 0.0
        for _ in range(4000):
            time += 0.05
            _, angular = follower.update(time, [], 0.0, heading=heading)
            if follower.mode != FollowMode.SEARCH:
                continue
            heading += angular * 0.05
            sign = math.copysign(1.0, angular) if angular else last_sign
            if last_sign and sign != last_sign:
                extremes.append(round(heading, 1))
            last_sign = sign
            if len(extremes) >= 5:
                break

        # left 0.8, right -0.8, back to center, then left 1.75, right -1.75
        self.assertAlmostEqual(extremes[0], 0.8, delta=0.15)
        self.assertAlmostEqual(extremes[1], -0.8, delta=0.15)
        self.assertGreater(max(extremes), 1.6)
        self.assertLess(min(extremes), -1.6)

    def test_guided_search_arcs_instead_of_pivoting_unless_the_target_is_behind(self):
        follower = PairFollower()
        straight, _ = follower.update(1.0, [], 1.0, guide=(0.0, 6.0))
        linear, angular = follower.update(1.05, [], 1.05, guide=(1.0, 6.0))
        self.assertGreater(linear, 0.0)  # target 57 deg to the left: moves while turning
        self.assertLess(linear, straight)  # but slower
        self.assertGreater(angular, 0.0)

        linear, angular = follower.update(1.1, [], 1.1, guide=(-0.4, 6.0))
        self.assertGreater(linear, 0.0)
        self.assertLess(angular, 0.0)

        linear, angular = follower.update(1.15, [], 1.15, guide=(2.0, 6.0))
        self.assertEqual(linear, 0.0)  # target behind the robot: turn on the spot
        self.assertGreater(angular, 0.0)

    def test_visible_lone_ball_takes_priority_over_route_guidance(self):
        follower = PairFollower()
        linear, angular = follower.update(
            1.0, [], 1.0, unmatched_color="red", guide=(1.0, 6.0)
        )
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_search_without_guide_is_unchanged(self):
        follower = PairFollower()
        linear, angular = follower.update(1.0, [], 1.0)
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_pair_with_an_implausible_width_is_not_a_gate(self):
        ghost = make_pair(0.3, 2.0, width=0.1)  # phantom ball next to a real one
        wide = make_pair(0.0, 3.0, width=4.5)  # two unrelated balls
        gate = make_pair(0.0, 3.5)

        self.assertIsNone(self.follower.select_pair([ghost]))
        self.assertIsNone(self.follower.select_pair([wide]))
        self.assertIs(self.follower.select_pair([ghost, wide, gate]), gate)

    def test_gate_center_and_pre_approach_follow_the_travel_direction(self):
        gate = {"red": (-0.9, 10.0), "green": (0.9, 10.2), "direction": (0.0, 1.0)}
        self.assertEqual(gate_center(gate), (0.0, 10.1))
        self.assertEqual(gate_pre_approach(gate, 4.0), (0.0, 6.1))
        west = {"red": (-12.0, 7.0), "green": (-12.0, 8.8), "direction": (-1.0, 0.0)}
        self.assertEqual(gate_pre_approach(west, 4.0), (-8.0, 7.9))

    def test_polyline_carrot_walks_the_lookahead_along_the_corners(self):
        path = [(0.0, 0.0), (0.0, 1.0), (2.0, 1.0)]
        self.assertEqual(polyline_carrot(path, 0.5), (0.0, 0.5))
        carrot = polyline_carrot(path, 2.0)  # 1 m up, then 1 m along the second leg
        self.assertAlmostEqual(carrot[0], 1.0)
        self.assertAlmostEqual(carrot[1], 1.0)
        self.assertEqual(polyline_carrot(path, 10.0), (2.0, 1.0))  # end of the path

    def test_gate_path_arrives_square_and_never_turns_back(self):
        gate = {"red": (-0.9, 10.0), "green": (0.9, 10.0), "direction": (0.0, 1.0)}
        from_the_side = gate_path(gate, (8.0, 2.0))
        self.assertEqual(from_the_side[0], (8.0, 2.0))
        self.assertEqual(from_the_side[-1], (0.0, 10.0))
        entry, pre_approach = from_the_side[1], from_the_side[2]
        self.assertEqual(pre_approach, (0.0, 6.0))  # 4 m before the center
        self.assertEqual(entry, (0.0, 4.0))  # 2 m further back on the same line

        past_the_entry = gate_path(gate, (1.0, 5.0))
        self.assertEqual(past_the_entry[1], (0.0, 6.0))
        on_the_line = gate_path(gate, (0.3, 7.0))
        self.assertEqual(on_the_line, [(0.3, 7.0), (0.0, 10.0)])

    def test_gate_guidance_rounds_the_corner_for_a_target_to_the_side(self):
        gate = {"red": (-0.9, 10.0), "green": (0.9, 10.0), "direction": (0.0, 1.0)}
        # robot far to the east and south of the line start, heading west; the line runs north
        error, distance = gate_guidance(gate, (8.0, 2.0), math.pi)
        self.assertLess(abs(error), 1.2)  # no turn on the spot needed
        self.assertAlmostEqual(distance, 1.8)
        # lined up with the line: aim straight at the center
        error, _ = gate_guidance(gate, (0.0, 6.0), math.pi / 2)
        self.assertAlmostEqual(error, 0.0)

class UnmatchedBallPivotTests(unittest.TestCase):
    """A lone far ball must not stop a robot that has a route hint; a near one still does."""

    def update(self, follower, **kwargs):
        return follower.update(1.0, [], 1.0, **kwargs)

    def test_without_a_route_hint_a_lone_ball_always_pivots(self):
        for distance in (1.5, 4.8):
            follower = PairFollower()
            linear, angular = self.update(follower, unmatched_color="green", unmatched_range=distance)
            self.assertEqual(linear, 0.0)
            self.assertGreater(angular, 0.0)

    def test_with_a_route_hint_a_far_lone_ball_keeps_driving_along_the_route(self):
        follower = PairFollower()
        linear, angular = self.update(follower, unmatched_color="green", unmatched_range=4.8, guide=(0.2, 8.0))
        self.assertGreater(linear, 0.3)
        self.assertAlmostEqual(angular, 0.32, places=2)  # steering toward the route, not a pivot at 0.7

    def test_with_a_route_hint_a_near_lone_ball_still_pivots(self):
        follower = PairFollower()
        linear, angular = self.update(follower, unmatched_color="green", unmatched_range=2.0, guide=(0.2, 8.0))
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_the_distance_limit_is_adjustable_and_a_missing_range_keeps_the_old_behavior(self):
        far_but_limit_wide = PairFollower(unmatched_turn_range=99.0)
        self.assertEqual(self.update(far_but_limit_wide, unmatched_color="red", unmatched_range=4.8, guide=(0.0, 8.0))[0], 0.0)
        no_range = PairFollower()
        self.assertEqual(self.update(no_range, unmatched_color="red", guide=(0.0, 8.0))[0], 0.0)



if __name__ == "__main__":
    unittest.main()

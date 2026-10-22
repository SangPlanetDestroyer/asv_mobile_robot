import math
import unittest

from asv_gate_checkpoint import GateCheckpointTracker, GateState


TEST_GATE = {
    "id": "TEST",
    "red": (-0.9, 5.68),
    "green": (0.68, 5.61),
    "direction": (0.0, 1.0),
}


def gate_detections(position, heading):
    colors = {"red": [], "green": []}
    for color_name in ("red", "green"):
        target_x, target_y = TEST_GATE[color_name]
        delta_x = target_x - position[0]
        delta_y = target_y - position[1]
        distance = math.hypot(delta_x, delta_y)
        bearing = heading - math.atan2(delta_y, delta_x)
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        normalized_x = math.tan(bearing) / math.tan(1.047 / 2.0)
        colors[color_name].append(
            {
                "x": normalized_x,
                "y": 0.0,
                "estimated_range_m": distance,
                "bearing_rad": bearing,
                "diameter_px": 100.0 / distance,
                "center_px": [320.0 + bearing * 100.0, 240.0],
            }
        )
    return colors


class GateCheckpointTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = GateCheckpointTracker(
            expected_gate_count=1,
            expected_gates=(TEST_GATE,),
            pass_confirm_frames=2,
        )
        self.heading = math.pi / 2.0
        self.position = (0.0, 0.0)

    def align_and_approach(self):
        for _ in range(3):
            self.tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.DRIVE)
        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        self.position = (center_x, center_y - 1.5)
        self.tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        self.assertTrue(self.tracker.pass_tracking)
        self.assertEqual(self.tracker.state, GateState.DRIVE)

    def test_checkpoint_requires_crossing_expected_gate_plane(self):
        self.align_and_approach()
        self.assertEqual(self.tracker.gate_index, 0)

        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        self.position = (center_x, center_y + 0.8)
        self.tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        event = self.tracker.update(
            gate_detections(self.position, self.heading), self.position, self.heading
        )

        self.assertEqual(event, "all_gate_checkpoints_complete")
        self.assertEqual(self.tracker.gate_index, 1)
        self.assertIsNone(self.tracker.current_gate)
        self.assertEqual(self.tracker.state, GateState.DRIVE)

    def test_checkpoint_advances_to_next_gate_and_returns_to_search(self):
        second_gate = {
            **TEST_GATE,
            "id": "TEST-2",
            "red": (TEST_GATE["red"][0], TEST_GATE["red"][1] + 10.0),
            "green": (TEST_GATE["green"][0], TEST_GATE["green"][1] + 10.0),
        }
        tracker = GateCheckpointTracker(
            expected_gate_count=2,
            expected_gates=(TEST_GATE, second_gate),
            pass_confirm_frames=2,
        )
        for _ in range(3):
            tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        center_x, center_y = tracker.gate_center(TEST_GATE)
        tracker.update({}, (center_x, center_y - 1.5), self.heading)
        tracker.update({}, (center_x, center_y + 0.8), self.heading)
        event = tracker.update({}, (center_x, center_y + 0.8), self.heading)

        self.assertEqual(event, "TEST_passed")
        self.assertEqual(tracker.gate_index, 1)
        self.assertEqual(tracker.current_gate["id"], "TEST-2")
        self.assertEqual(tracker.state, GateState.SEARCH)

    def test_snapshot_reports_checkpoint_without_classification_metrics(self):
        self.tracker.update(
            gate_detections(self.position, self.heading), self.position, self.heading
        )
        snapshot = self.tracker.snapshot(self.position, self.heading)

        self.assertEqual(snapshot["state"], GateState.DRIVE.value)
        self.assertEqual(snapshot["gate"]["id"], "TEST")
        self.assertNotIn("verdict", snapshot)
        self.assertNotIn("ground_truth_visible", snapshot)
        self.assertNotIn("classification_counts", snapshot)

    def test_off_center_pair_on_wrong_sides_stays_in_order_correction(self):
        off_center_heading = self.heading + 0.3
        self.tracker.update(
            gate_detections(self.position, off_center_heading),
            self.position,
            off_center_heading,
        )

        self.assertEqual(self.tracker.state, GateState.SEARCH)
        self.assertTrue(self.tracker.pair_order_correction)
        self.assertEqual(
            self.tracker.last_event,
            "pair_order_inverted_turn_opposite",
        )

        self.tracker.update(
            gate_detections(self.position, self.heading),
            self.position,
            self.heading,
        )

        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertFalse(self.tracker.pair_order_correction)
        self.assertEqual(self.tracker.last_event, "expected_pair_centered_drive")

    def test_nearest_pair_is_selected_instead_of_matching_a_farther_pair(self):
        near_pair = {
            "red": (0.0, 0.0),
            "green": (1.0, 0.0),
            "bearing": 0.0,
            "range": 2.0,
            "inferred_color": None,
        }
        farther_expected_pair = {
            "red": TEST_GATE["red"],
            "green": TEST_GATE["green"],
            "bearing": 0.0,
            "range": 5.0,
            "inferred_color": None,
        }

        self.assertIsNone(
            self.tracker._match_expected_gate(
                [farther_expected_pair, near_pair],
                TEST_GATE,
            )
        )

    def test_pair_with_incompatible_pixel_diameters_is_rejected(self):
        colors = gate_detections(self.position, self.heading)
        colors["green"][0]["diameter_px"] *= 2.0

        self.tracker.update(colors, self.position, self.heading)

        self.assertEqual(self.tracker.state, GateState.SEARCH)
        self.assertIsNone(self.tracker.last_observed_pair)
        self.assertTrue(self.tracker.partial_pair_blocked)

    def test_pair_range_difference_of_one_meter_is_allowed(self):
        colors = gate_detections(self.position, self.heading)
        colors["green"][0]["estimated_range_m"] = (
            colors["red"][0]["estimated_range_m"] + 1.0
        )

        candidates = self.tracker.candidate_pairs(
            colors, self.position, self.heading
        )

        self.assertEqual(len(candidates), 1)

    def test_pair_range_difference_over_one_meter_is_rejected(self):
        colors = gate_detections(self.position, self.heading)
        colors["green"][0]["estimated_range_m"] = (
            colors["red"][0]["estimated_range_m"] + 1.001
        )

        candidates = self.tracker.candidate_pairs(
            colors, self.position, self.heading
        )

        self.assertEqual(candidates, [])

    def test_visual_pair_candidates_are_independent_of_checkpoint_progress(self):
        colors = gate_detections(self.position, self.heading)
        self.tracker.gate_index = self.tracker.expected_gate_count

        candidates = self.tracker.candidate_pairs(
            colors, self.position, self.heading
        )

        self.assertEqual(len(candidates), 1)

    def test_missing_ball_rejects_pair_until_both_colors_are_visible(self):
        colors = gate_detections(self.position, self.heading)
        colors["red"] = []

        self.tracker.update(colors, self.position, self.heading)

        self.assertEqual(self.tracker.state, GateState.SEARCH)
        self.assertIsNone(self.tracker.last_observed_pair)
        self.assertTrue(self.tracker.partial_pair_blocked)
        self.assertFalse(self.tracker.red_detected)
        self.assertTrue(self.tracker.green_detected)
        self.assertEqual(self.tracker.unmatched_nearest_color, "green")

    def test_unmatched_nearest_color_turns_toward_its_missing_partner(self):
        colors = gate_detections(self.position, self.heading)
        colors["red"][0]["estimated_range_m"] = 4.0
        colors["green"][0]["estimated_range_m"] = 1.0
        colors["green"].append(
            {
                **colors["green"][0],
                "estimated_range_m": 4.5,
            }
        )

        self.tracker.update(colors, self.position, self.heading)

        self.assertEqual(self.tracker.unmatched_nearest_color, "green")
        self.assertTrue(self.tracker.partial_pair_blocked)

    def test_closest_red_without_green_in_matching_range_is_selected(self):
        colors = gate_detections(self.position, self.heading)
        colors["red"][0]["estimated_range_m"] = 1.0
        colors["green"][0]["estimated_range_m"] = 4.0

        self.tracker.update(colors, self.position, self.heading)

        self.assertEqual(self.tracker.unmatched_nearest_color, "red")
        self.assertTrue(self.tracker.partial_pair_blocked)

    def test_lost_color_in_drive_stops_pair_tracking(self):
        self.tracker.update(
            gate_detections(self.position, self.heading), self.position, self.heading
        )
        self.assertEqual(self.tracker.state, GateState.DRIVE)

        colors = gate_detections(self.position, self.heading)
        colors["green"] = []
        self.tracker.update(colors, self.position, self.heading)

        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertIsNone(self.tracker.last_observed_pair)
        self.assertEqual(self.tracker.pass_confirm_count, 0)
        self.assertEqual(self.tracker.last_event, "expected_pair_lost_stop")
        self.assertTrue(self.tracker.partial_pair_blocked)

    def test_selected_nearest_pair_retains_camera_centers_for_gui_labels(self):
        self.tracker.update(
            gate_detections(self.position, self.heading),
            self.position,
            self.heading,
        )

        observed = self.tracker.last_observed_pair
        self.assertIsNotNone(observed["red_center_px"])
        self.assertIsNotNone(observed["green_center_px"])
        self.assertEqual(len(observed["red_center_px"]), 2)

    def test_inverted_detected_pair_keeps_searching_until_both_are_ordered(self):
        detections = gate_detections(self.position, self.heading)
        detections["red"][0]["x"] = abs(detections["red"][0]["x"])
        detections["green"][0]["x"] = -abs(detections["green"][0]["x"])

        self.tracker.update(detections, self.position, self.heading)

        self.assertTrue(self.tracker.pair_order_correction)
        self.assertEqual(self.tracker.state, GateState.SEARCH)
        self.assertEqual(self.tracker.last_event, "pair_order_inverted_turn_opposite")

        self.tracker.update(
            {"red": detections["red"], "green": []},
            self.position,
            self.heading,
        )
        self.assertTrue(self.tracker.pair_order_correction)
        self.assertEqual(self.tracker.state, GateState.SEARCH)

        self.tracker.update(
            gate_detections(self.position, self.heading),
            self.position,
            self.heading,
        )
        self.assertFalse(self.tracker.pair_order_correction)
        self.assertEqual(self.tracker.state, GateState.DRIVE)

    def test_gate_crossed_outside_passage_is_marked_missed(self):
        self.align_and_approach()
        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        position = (center_x + 1.0, center_y + 0.8)
        self.tracker.pass_tracking = True
        self.tracker._update_checkpoint(TEST_GATE, position)

        self.assertTrue(self.tracker.checkpoint_missed)
        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertEqual(self.tracker.gate_index, 0)

    def test_only_search_and_drive_are_gate_control_states(self):
        self.assertEqual(set(GateState), {GateState.SEARCH, GateState.DRIVE})

    def test_no_visible_balls_during_drive_keeps_world_pose_tracking(self):
        for _ in range(2):
            self.tracker.update(
                gate_detections(self.position, self.heading), self.position, self.heading
            )
        self.tracker.update({}, self.position, self.heading)

        self.assertEqual(self.tracker.gate_index, 0)
        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertEqual(
            self.tracker.last_event,
            "expected_pair_lost_continue_drive",
        )

    def test_no_visible_balls_in_drive_keeps_checkpoint_progress(self):
        for _ in range(3):
            self.tracker.update(
                gate_detections(self.position, self.heading), self.position, self.heading
            )
        self.assertEqual(self.tracker.state, GateState.DRIVE)

        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        self.position = (center_x, center_y - 3.0)
        self.tracker.update({}, self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertEqual(
            self.tracker.last_event,
            "expected_pair_lost_continue_drive",
        )

        self.position = (center_x, center_y - 1.5)
        self.tracker.update({}, self.position, self.heading)
        self.assertTrue(self.tracker.pass_tracking)
        self.assertEqual(self.tracker.state, GateState.DRIVE)
        self.assertEqual(
            self.tracker.last_event,
            "expected_pair_lost_continue_drive",
        )

    def test_nearest_unmatched_also_gives_the_range_of_that_ball(self):
        tracker = GateCheckpointTracker()

        def ball(distance):
            return {"x": 0.0, "y": 0.0, "estimated_range_m": distance, "bearing_rad": 0.0}

        self.assertIsNone(tracker.nearest_unmatched({"red": [], "green": []}))
        self.assertEqual(tracker.nearest_unmatched({"red": [ball(4.8), ball(6.1)], "green": []}), ("red", 4.8))
        self.assertEqual(tracker.nearest_unmatched({"red": [], "green": [ball(2.0)]}), ("green", 2.0))
        self.assertEqual(tracker.nearest_unmatched({"red": [ball(4.2)], "green": [ball(2.0)]}), ("green", 2.0))
        self.assertIsNone(tracker.nearest_unmatched({"red": [ball(2.0)], "green": [ball(2.8)]}))

    def test_nearest_unmatched_color_points_to_the_ball_missing_its_partner(self):
        def ball(distance):
            return {"x": 0.0, "y": 0.0, "estimated_range_m": distance, "bearing_rad": 0.0}

        tracker = GateCheckpointTracker
        self.assertIsNone(tracker.nearest_unmatched_color({"red": [], "green": []}))
        self.assertEqual(tracker.nearest_unmatched_color({"red": [ball(2.0)], "green": []}), "red")
        self.assertEqual(tracker.nearest_unmatched_color({"red": [], "green": [ball(2.0)]}), "green")
        self.assertIsNone(
            tracker.nearest_unmatched_color({"red": [ball(2.0)], "green": [ball(2.8)]})
        )
        self.assertEqual(
            tracker.nearest_unmatched_color({"red": [ball(2.0)], "green": [ball(4.2)]}),
            "red",
        )
        self.assertEqual(
            tracker.nearest_unmatched_color({"red": [ball(4.2)], "green": [ball(2.0)]}),
            "green",
        )


if __name__ == "__main__":
    unittest.main()

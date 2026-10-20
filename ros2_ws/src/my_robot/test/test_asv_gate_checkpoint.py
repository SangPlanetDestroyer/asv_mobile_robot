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
            }
        )
    return colors


class GateCheckpointTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = GateCheckpointTracker(
            expected_gate_count=1,
            expected_gates=(TEST_GATE,),
            stable_frames=3,
            pass_confirm_frames=2,
        )
        self.heading = math.pi / 2.0
        self.position = (0.0, 0.0)

    def align_and_approach(self):
        for _ in range(3):
            self.tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.APPROACH)
        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        self.position = (center_x, center_y - 1.5)
        self.tracker.update(gate_detections(self.position, self.heading), self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.VERIFY_PASS)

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
        self.assertEqual(self.tracker.state, GateState.COMPLETE)

    def test_visible_expected_pair_is_true_positive(self):
        self.tracker.update(
            gate_detections(self.position, self.heading), self.position, self.heading
        )
        snapshot = self.tracker.snapshot(self.position, self.heading)

        self.assertEqual(snapshot["verdict"], "TP")
        self.assertTrue(snapshot["ground_truth_visible"])
        self.assertTrue(snapshot["pair_detected"])
        self.assertEqual(snapshot["gate"]["id"], "TEST")

    def test_visible_expected_pair_missing_is_false_negative(self):
        self.tracker.update({}, self.position, self.heading)

        self.assertEqual(self.tracker.last_verdict, "FN")
        self.assertTrue(self.tracker.last_ground_truth_visible)

    def test_gate_out_of_view_without_pair_is_true_negative(self):
        position = (0.0, 0.0)
        heading = -math.pi / 2.0
        self.tracker.update({}, position, heading)

        self.assertEqual(self.tracker.last_verdict, "TN")
        self.assertFalse(self.tracker.last_ground_truth_visible)

    def test_gate_crossed_outside_passage_is_marked_missed(self):
        self.align_and_approach()
        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        position = (center_x + 1.0, center_y + 0.8)
        for _ in range(2):
            self.tracker.update(gate_detections(position, self.heading), position, self.heading)

        self.assertEqual(self.tracker.state, GateState.MISSED)
        self.assertEqual(self.tracker.gate_index, 0)

    def test_lost_pair_during_alignment_keeps_gate_target(self):
        for _ in range(2):
            self.tracker.update(
                gate_detections(self.position, self.heading), self.position, self.heading
            )
        self.tracker.update({}, self.position, self.heading)

        self.assertEqual(self.tracker.gate_index, 0)
        self.assertEqual(self.tracker.state, GateState.ALIGN)
        self.assertEqual(self.tracker.last_verdict, "FN")
        self.assertEqual(
            self.tracker.last_event,
            "expected_pair_lost_continue_alignment",
        )

    def test_lost_pair_during_approach_continues_from_world_pose(self):
        for _ in range(3):
            self.tracker.update(
                gate_detections(self.position, self.heading), self.position, self.heading
            )
        self.assertEqual(self.tracker.state, GateState.APPROACH)

        center_x, center_y = self.tracker.gate_center(TEST_GATE)
        self.position = (center_x, center_y - 3.0)
        self.tracker.update({}, self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.APPROACH)
        self.assertEqual(
            self.tracker.last_event,
            "approaching_expected_gate_without_pair",
        )

        self.position = (center_x, center_y - 1.5)
        self.tracker.update({}, self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.VERIFY_PASS)
        self.assertEqual(
            self.tracker.last_event,
            "close_approach_confirmed_without_pair",
        )


if __name__ == "__main__":
    unittest.main()

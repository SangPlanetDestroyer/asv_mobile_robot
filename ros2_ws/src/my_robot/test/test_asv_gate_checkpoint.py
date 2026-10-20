import unittest

from asv_gate_checkpoint import GateCheckpointTracker, GateState


def gate_detections(distance):
    return {
        "red": [
            {
                "x": -0.16,
                "y": 0.0,
                "estimated_range_m": distance,
                "bearing_rad": -0.16,
            }
        ],
        "green": [
            {
                "x": 0.16,
                "y": 0.0,
                "estimated_range_m": distance,
                "bearing_rad": 0.16,
            }
        ],
    }


class GateCheckpointTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = GateCheckpointTracker(
            expected_gate_count=1,
            stable_frames=3,
            pass_confirm_frames=2,
        )
        self.position = (0.0, 0.0)
        self.heading = 1.5707963267948966

    def align_and_approach(self):
        for _ in range(3):
            self.tracker.update(gate_detections(5.0), self.position, self.heading)
        self.assertEqual(self.tracker.state, GateState.APPROACH)
        self.tracker.update(gate_detections(1.8), (0.0, 3.2), self.heading)
        self.assertEqual(self.tracker.state, GateState.VERIFY_PASS)

    def test_visible_gate_does_not_count_until_pass_is_verified(self):
        self.align_and_approach()
        self.assertEqual(self.tracker.gate_index, 0)

        self.tracker.update(gate_detections(2.7), (0.0, 5.9), self.heading)
        self.assertEqual(self.tracker.gate_index, 0)
        event = self.tracker.update(gate_detections(2.8), (0.0, 6.0), self.heading)

        self.assertEqual(event, "mission_gate_checkpoints_complete")
        self.assertEqual(self.tracker.gate_index, 1)
        self.assertEqual(self.tracker.state, GateState.COMPLETE)

    def test_disappearance_after_close_approach_confirms_once(self):
        self.align_and_approach()
        self.tracker.update({}, (0.0, 3.8), self.heading)
        self.assertEqual(self.tracker.gate_index, 0)
        event = self.tracker.update({}, (0.0, 3.9), self.heading)

        self.assertEqual(event, "mission_gate_checkpoints_complete")
        self.assertEqual(self.tracker.gate_index, 1)
        self.assertIsNone(self.tracker.update({}, (0.0, 3.5), self.heading))
        self.assertEqual(self.tracker.gate_index, 1)

    def test_lost_pair_before_close_approach_is_not_counted(self):
        for _ in range(2):
            self.tracker.update(gate_detections(5.0), self.position, self.heading)
        event = self.tracker.update({}, self.position, self.heading)

        self.assertIsNone(event)
        self.assertEqual(self.tracker.gate_index, 0)
        self.assertEqual(self.tracker.state, GateState.SEARCH)

    def test_unpaired_buoys_do_not_start_gate_tracking(self):
        detections = gate_detections(5.0)
        detections["green"][0]["estimated_range_m"] = 8.0
        self.tracker.update(detections, self.position, self.heading)

        self.assertEqual(self.tracker.state, GateState.SEARCH)
        self.assertEqual(self.tracker.gate_index, 0)

    def test_missing_pose_does_not_count_a_gate_as_lost(self):
        self.align_and_approach()
        for _ in range(5):
            self.tracker.update({}, None, self.heading)

        self.assertEqual(self.tracker.state, GateState.VERIFY_PASS)
        self.assertEqual(self.tracker.gate_index, 0)

    def test_committed_gate_is_not_counted_again(self):
        tracker = GateCheckpointTracker(
            expected_gate_count=2,
            stable_frames=3,
            pass_confirm_frames=2,
        )
        for _ in range(3):
            tracker.update(gate_detections(5.0), self.position, self.heading)
        tracker.update(gate_detections(1.8), (0.0, 3.2), self.heading)
        tracker.update({}, (0.0, 3.8), self.heading)
        event = tracker.update({}, (0.0, 3.9), self.heading)

        self.assertEqual(event, "gate_passed")
        self.assertEqual(tracker.gate_index, 1)
        for _ in range(5):
            tracker.update(gate_detections(1.8), (0.0, 3.2), self.heading)
        self.assertEqual(tracker.gate_index, 1)
        self.assertEqual(tracker.state, GateState.SEARCH)

    def test_stationary_disappearance_after_approach_does_not_count(self):
        self.align_and_approach()
        for _ in range(5):
            self.tracker.update({}, (0.0, 3.2), self.heading)

        self.assertEqual(self.tracker.state, GateState.VERIFY_PASS)
        self.assertEqual(self.tracker.gate_index, 0)


if __name__ == "__main__":
    unittest.main()

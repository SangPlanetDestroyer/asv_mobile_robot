import unittest

from asv_motion_test import MOTION_STEPS, motion_step_at


class MotionTestSequenceTests(unittest.TestCase):
    def test_motion_steps_have_expected_order_and_commands(self):
        motions = [step for step in MOTION_STEPS if step[0] != "BERHENTI"]

        self.assertEqual(
            [step[0] for step in motions],
            ["MAJU", "MUNDUR", "PUTAR_KIRI", "PUTAR_KANAN"],
        )
        self.assertEqual(motions[0][1:3], (0.15, 0.0))
        self.assertEqual(motions[1][1:3], (-0.15, 0.0))
        self.assertEqual(motions[2][1:3], (0.0, 0.3))
        self.assertEqual(motions[3][1:3], (0.0, -0.3))

    def test_motion_sequence_repeats_with_stop_gaps(self):
        self.assertEqual(motion_step_at(0.0)[0], "MAJU")
        self.assertEqual(motion_step_at(1.0)[0], "BERHENTI")
        self.assertEqual(motion_step_at(1.25)[0], "MUNDUR")
        self.assertEqual(motion_step_at(2.5)[0], "PUTAR_KIRI")
        self.assertEqual(motion_step_at(3.75)[0], "PUTAR_KANAN")
        self.assertEqual(motion_step_at(5.0)[0], "MAJU")


if __name__ == "__main__":
    unittest.main()

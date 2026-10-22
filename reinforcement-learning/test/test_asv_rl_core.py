import math
import threading
import unittest

import cv2
import numpy as np

from asv_rl.asv_ros_backend import AsvRosGazeboBackend
from asv_rl.gym_env import AsvApproachEnv
from asv_vision import detect_ball_circles
from asv_rl_core import (
    OBSERVATION_FIELDS,
    AsvObservationBuilder,
    calculate_reward,
)


class AsvObservationBuilderTest(unittest.TestCase):
    def test_builds_mirror_invariant_gate_observation_and_size_progress(self):
        builder = AsvObservationBuilder()
        first = builder.build(
            {
                "red": [{"x": -0.1, "y": 0.2, "area": 0.10}],
                "green": [{"x": 0.5, "y": 0.22, "area": 0.12}],
            },
            forward_velocity=0.5,
            yaw_rate=-1.0,
            gate_index=1,
        )
        second = builder.build(
            {
                "red": [{"x": 0.5, "y": 0.22, "area": 0.20}],
                "green": [{"x": -0.1, "y": 0.2, "area": 0.12}],
            },
            forward_velocity=2.0,
            yaw_rate=-3.0,
            gate_index=2,
        )

        self.assertEqual(len(first), len(OBSERVATION_FIELDS))
        self.assertEqual(first[:2], (1.0, 0.2))
        self.assertAlmostEqual(first[2], 0.21)
        self.assertAlmostEqual(first[3], 0.11)
        self.assertAlmostEqual(first[4], 0.11)
        self.assertEqual(first[5:8], (0.3, 0.5, -0.5))
        self.assertAlmostEqual(first[8], 1 / 3)
        self.assertAlmostEqual(second[1], first[1])
        self.assertAlmostEqual(second[4], 0.05)
        self.assertEqual(second[5], first[5])
        self.assertEqual(second[6:8], (1.0, -1.0))
        self.assertAlmostEqual(second[8], 2 / 3)

    def test_missing_or_stale_gate_is_not_reported_visible(self):
        builder = AsvObservationBuilder()
        observation = builder.build(
            {
                "red": [{"x": -0.2, "y": 0.1, "area": 0.3}],
                "green": [{"x": 0.2, "y": 0.1, "area": 0.3}],
            },
            forward_velocity=0.0,
            yaw_rate=0.0,
            detection_age=0.6,
        )
        self.assertEqual(observation, (0.0,) * len(OBSERVATION_FIELDS))

    def test_selects_nearest_pair_before_a_farther_centered_pair(self):
        builder = AsvObservationBuilder()
        observation = builder.build(
            {
                "red": [
                    {"x": 0.2, "y": -0.2, "area": 0.03, "estimated_range_m": 4.0},
                    {"x": -0.35, "y": 0.55, "area": 0.04, "estimated_range_m": 9.0},
                ],
                "green": [
                    {"x": 0.4, "y": -0.22, "area": 0.03, "estimated_range_m": 4.1},
                    {"x": -0.05, "y": 0.56, "area": 0.04, "estimated_range_m": 9.1},
                ],
            },
            forward_velocity=0.0,
            yaw_rate=0.0,
        )
        self.assertAlmostEqual(observation[1], 0.3)
        self.assertAlmostEqual(observation[2], -0.21)

    def test_reward_prefers_gate_progress_and_checkpoint_completion(self):
        previous = (1.0, 0.2, 0.1, 0.08, 0.0, 0.3, 0.0, 0.0, 0.0)
        observation = (1.0, 0.0, 0.2, 0.12, 0.04, 0.3, 0.0, 0.0, 0.0)
        reward = calculate_reward(previous, observation, (0.2, 0.0))
        self.assertGreater(reward, 0.0)
        self.assertAlmostEqual(
            calculate_reward(
                previous,
                observation,
                (0.2, 0.0),
                checkpoint_reward=2.0,
                terminal_reward=10.0,
            ),
            reward + 12.0,
        )

    def test_reward_prefers_yaw_that_centers_the_gate_gap(self):
        previous = (1.0, 0.5, 0.2, 0.1, 0.0, 0.3, 0.0, 0.0, 0.0)
        observation = (1.0, 0.5, 0.2, 0.1, 0.0, 0.3, 0.0, 0.0, 0.0)
        turn_to_center = calculate_reward(previous, observation, (0.0, -0.5))
        turn_away = calculate_reward(previous, observation, (0.0, 0.5))
        self.assertGreater(turn_to_center, turn_away)

    def test_reward_only_encourages_forward_motion_with_a_visible_gate(self):
        visible_gate = (1.0, 0.0, 0.1, 0.1, 0.0, 0.3, 0.0, 0.0, 0.0)
        missing_gate = (0.0,) * len(OBSERVATION_FIELDS)
        forward = calculate_reward(visible_gate, visible_gate, (1.0, 0.0))
        visible_stop = calculate_reward(visible_gate, visible_gate, (0.0, 0.0))
        missing_forward = calculate_reward(missing_gate, missing_gate, (1.0, 0.0))
        missing_stop = calculate_reward(missing_gate, missing_gate, (0.0, 0.0))
        self.assertGreater(forward, visible_stop)
        self.assertLess(missing_forward, missing_stop)


class AsvApproachEnvTerminationTest(unittest.TestCase):
    def test_terminates_on_geofence_violation_and_sensor_timeout(self):
        class FakeBackend:
            def reset(self, pose, frame_skip):
                return {
                    "colors": {"green": [{"x": 0.1, "area": 0.25}]},
                    "detection_age": 0.05,
                    "forward_velocity": 0.0,
                    "yaw_rate": 0.0,
                    "position": (35.0, 0.0),
                    "heading": 0.0,
                }

            def step(self, linear_velocity, angular_velocity, frame_skip):
                return {
                    "colors": {"green": [{"x": 0.1, "area": 0.25}]},
                    "detection_age": 0.05,
                    "forward_velocity": 0.0,
                    "yaw_rate": 0.0,
                    "position": (35.0, 0.0),
                    "heading": 0.0,
                }

            def close(self):
                pass

        env = AsvApproachEnv(backend=FakeBackend(), frame_skip=1, max_episode_steps=5)
        env.reset()
        _, _, terminated, truncated, info = env.step((0.0, 0.0))
        self.assertTrue(terminated)
        self.assertFalse(truncated)
        self.assertEqual(info["termination_reason"], "collision")
        self.assertTrue(info["geofence_violation"])

        class StaleSensorBackend(FakeBackend):
            def step(self, linear_velocity, angular_velocity, frame_skip):
                return {
                    "colors": {"green": [{"x": 0.1, "area": 0.25}]},
                    "detection_age": 2.0,
                    "forward_velocity": 0.0,
                    "yaw_rate": 0.0,
                    "position": (0.0, 0.0),
                    "heading": 0.0,
                }

        env = AsvApproachEnv(backend=StaleSensorBackend(), frame_skip=1, max_episode_steps=5)
        env.reset()
        _, _, terminated, truncated, info = env.step((0.0, 0.0))
        self.assertTrue(terminated)
        self.assertEqual(info["termination_reason"], "sensor_timeout")
        self.assertFalse(truncated)


class AsvApproachEnvResetTest(unittest.TestCase):
    def test_default_start_matches_gazebo_launch_pose(self):
        class PoseCaptureBackend:
            def reset(self, pose, frame_skip):
                self.pose = pose
                return {
                    "colors": {
                        "red": [{"x": -0.1, "y": 0.2, "area": 0.05}],
                        "green": [{"x": 0.1, "y": 0.2, "area": 0.05}],
                    },
                    "detection_age": 0.0,
                    "forward_velocity": 0.0,
                    "yaw_rate": 0.0,
                    "position": (pose["x"], pose["y"]),
                    "heading": pose["yaw"],
                }

            def close(self):
                pass

        backend = PoseCaptureBackend()
        env = AsvApproachEnv(backend=backend)
        observation, _ = env.reset(seed=7)
        self.assertEqual(backend.pose["x"], -4.47)
        self.assertEqual(backend.pose["y"], -11.0)
        self.assertEqual(backend.pose["yaw"], 1.5708)
        self.assertEqual(observation[0], 1.0)
        self.assertAlmostEqual(observation[1], 0.0)


class AsvGateCheckpointTest(unittest.TestCase):
    def test_episode_requires_three_centered_gates_in_order(self):
        def gate_measurement(vertical):
            return {
                "colors": {
                    "red": [{"x": -0.1, "y": vertical, "area": 0.05}],
                    "green": [{"x": 0.1, "y": vertical, "area": 0.05}],
                },
                "detection_age": 0.0,
                "forward_velocity": 0.2,
                "yaw_rate": 0.0,
                "position": (0.0, 0.0),
                "heading": 0.0,
            }

        missing_gate = {
            "colors": {"red": [], "green": []},
            "detection_age": 0.0,
            "forward_velocity": 0.2,
            "yaw_rate": 0.0,
            "position": (0.0, 0.0),
            "heading": 0.0,
        }

        class GateSequenceBackend:
            def __init__(self):
                self.steps = iter(
                    [
                        gate_measurement(0.8),
                        missing_gate,
                        missing_gate,
                        gate_measurement(0.8),
                        missing_gate,
                        missing_gate,
                        gate_measurement(0.8),
                    ]
                )

            def reset(self, pose, frame_skip):
                return gate_measurement(0.2)

            def step(self, linear_velocity, angular_velocity, frame_skip):
                return next(self.steps)

            def close(self):
                pass

        env = AsvApproachEnv(backend=GateSequenceBackend(), frame_skip=1, max_episode_steps=10)
        env.reset()
        for expected_gates in (1, 1, 1, 2, 2, 2):
            _, _, terminated, _, info = env.step((0.5, 0.0))
            self.assertFalse(terminated)
            self.assertEqual(info["gates_completed"], expected_gates)
        _, _, terminated, truncated, info = env.step((0.5, 0.0))
        self.assertTrue(terminated)
        self.assertFalse(truncated)
        self.assertTrue(info["success"])
        self.assertEqual(info["termination_reason"], "success")
        self.assertEqual(info["gates_completed"], 3)


class AsvBallCircleDetectionTest(unittest.TestCase):
    def test_single_ball_does_not_create_internal_circle_hypotheses(self):
        mask = np.zeros((240, 360), dtype=np.uint8)
        cv2.circle(mask, (180, 120), 42, 255, -1)

        detections = detect_ball_circles(mask, 360, 240, diameter_m=0.7)

        self.assertEqual(len(detections), 1)
        self.assertAlmostEqual(detections[0]["center_px"][0], 180, delta=5)
        self.assertAlmostEqual(detections[0]["radius_px"], 42, delta=5)

    def test_recovers_two_overlapping_same_color_balls_and_ranges(self):
        mask = np.zeros((240, 360), dtype=np.uint8)
        cv2.circle(mask, (145, 120), 42, 255, -1)
        cv2.circle(mask, (210, 120), 42, 255, -1)

        detections = detect_ball_circles(mask, 360, 240, diameter_m=0.7)

        self.assertEqual(len(detections), 2)
        detections.sort(key=lambda item: item["center_px"][0])
        self.assertAlmostEqual(detections[0]["center_px"][0], 145, delta=5)
        self.assertAlmostEqual(detections[1]["center_px"][0], 210, delta=5)
        for detection in detections:
            self.assertAlmostEqual(detection["radius_px"], 42, delta=5)
            self.assertAlmostEqual(detection["estimated_range_m"], 2.6, delta=0.4)
            self.assertGreater(detection["visible_fraction"], 0.65)

    def test_estimates_circle_from_a_partially_visible_arc(self):
        mask = np.zeros((240, 360), dtype=np.uint8)
        cv2.circle(mask, (180, 120), 42, 255, -1)
        cv2.rectangle(mask, (170, 70), (359, 170), 0, -1)

        detections = detect_ball_circles(mask, 360, 240, diameter_m=0.7)

        self.assertTrue(detections)
        detection = max(detections, key=lambda item: item["visible_fraction"])
        self.assertAlmostEqual(detection["center_px"][0], 180, delta=6)
        self.assertAlmostEqual(detection["center_px"][1], 120, delta=6)
        self.assertAlmostEqual(detection["radius_px"], 42, delta=6)
        self.assertGreater(detection["visible_fraction"], 0.3)
        self.assertGreater(detection["estimated_range_m"], 0.0)


class AsvRosGazeboBackendPoseTest(unittest.TestCase):
    def test_reset_pose_wait_rejects_a_matching_cached_sample(self):
        backend = AsvRosGazeboBackend.__new__(AsvRosGazeboBackend)
        backend._condition = threading.Condition()
        backend._model_pose_sequence = 4
        backend._model_pose = {
            "position": (2.0, 3.0, 0.06),
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }

        with self.assertRaisesRegex(TimeoutError, r"actual=\(2.0, 3.0\)"):
            backend._wait_for_world_pose(
                2.0,
                3.0,
                0.0,
                timeout=0.01,
                after_sequence=4,
            )


if __name__ == "__main__":
    unittest.main()

import math
import threading
import unittest

from asv_rl.asv_ros_backend import AsvRosGazeboBackend
from asv_rl.gym_env import AsvApproachEnv
from asv_rl_core import (
    OBSERVATION_FIELDS,
    AsvObservationBuilder,
    calculate_reward,
)


class AsvObservationBuilderTest(unittest.TestCase):
    def test_builds_normalized_observation_and_size_progress(self):
        builder = AsvObservationBuilder()
        first = builder.build(
            {"green": [{"x": 0.25, "area": 0.10}]},
            forward_velocity=0.5,
            yaw_rate=-1.0,
        )
        second = builder.build(
            {"green": [{"x": 1.5, "area": 0.20}]},
            forward_velocity=2.0,
            yaw_rate=-3.0,
        )

        self.assertEqual(len(first), len(OBSERVATION_FIELDS))
        self.assertEqual(first, (1.0, 0.25, 0.10, 0.10, 0.5, -0.5))
        self.assertEqual(second, (1.0, 1.0, 0.20, 0.10, 1.0, -1.0))

    def test_missing_or_stale_target_is_not_reported_visible(self):
        builder = AsvObservationBuilder()
        observation = builder.build(
            {"green": [{"x": 0.2, "area": 0.3}]},
            forward_velocity=0.0,
            yaw_rate=0.0,
            detection_age=0.6,
        )
        self.assertEqual(observation, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    def test_reward_prefers_increasing_target_size_with_low_effort(self):
        observation = (1.0, 0.0, 0.2, 0.1, 0.0, 0.0)
        reward = calculate_reward(0.1, observation, (0.2, 0.0))
        self.assertGreater(reward, 0.0)
        self.assertEqual(
            calculate_reward(0.1, observation, (0.2, 0.0), terminal_reward=10.0),
            reward + 10.0,
        )

    def test_reward_prefers_yaw_that_centers_a_visible_target(self):
        observation = (1.0, 0.5, 0.1, 0.0, 0.0, 0.0)
        center_target = calculate_reward(0.1, observation, (0.0, -0.5))
        turn_away = calculate_reward(0.1, observation, (0.0, 0.5))
        self.assertGreater(center_target, turn_away)

    def test_reward_prefers_forward_motion_only_when_target_is_visible(self):
        visible_target = (1.0, 0.0, 0.1, 0.0, 0.0, 0.0)
        missing_target = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        forward = calculate_reward(0.1, visible_target, (1.0, 0.0))
        visible_stop = calculate_reward(0.1, visible_target, (0.0, 0.0))
        missing_forward = calculate_reward(0.0, missing_target, (1.0, 0.0))
        missing_stop = calculate_reward(0.0, missing_target, (0.0, 0.0))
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
                    "colors": {"blue": [{"x": 0.0, "area": 0.08}]},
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
        self.assertEqual(env.observation_builder.target_color, "blue")
        self.assertEqual(observation[0], 1.0)
        self.assertAlmostEqual(observation[2], 0.08)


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

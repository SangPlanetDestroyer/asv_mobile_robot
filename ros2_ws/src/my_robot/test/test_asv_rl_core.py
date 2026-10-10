import unittest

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


if __name__ == "__main__":
    unittest.main()

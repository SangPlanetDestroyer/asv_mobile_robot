"""Gymnasium environment for approaching a colored target ball."""

import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from asv_rl_core import AsvObservationBuilder, calculate_reward
from asv_rl.asv_ros_backend import AsvRosGazeboBackend


class AsvApproachEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(
        self,
        backend=None,
        frame_skip=100,
        max_episode_steps=300,
        success_area=0.12,
        max_linear_velocity=0.5,
        max_angular_velocity=1.2,
    ):
        super().__init__()
        self.backend = backend or AsvRosGazeboBackend()
        self.frame_skip = frame_skip
        self.max_episode_steps = max_episode_steps
        self.success_area = success_area
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.observation_builder = AsvObservationBuilder(target_color="green")
        self.elapsed_steps = 0

        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0], dtype=np.float32),
            dtype=np.float32,
        )
        self.observation_space = spaces.Box(
            low=np.array([0.0, -1.0, 0.0, -1.0, -1.0, -1.0], dtype=np.float32),
            high=np.ones(6, dtype=np.float32),
            dtype=np.float32,
        )

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        x = float(options.get("x", -17.35 + self.np_random.uniform(-0.4, 0.4)))
        y = float(options.get("y", 5.8 + self.np_random.uniform(-0.3, 0.3)))
        yaw = float(
            options.get("yaw", math.pi / 2.0 + self.np_random.uniform(-0.15, 0.15))
        )
        self.elapsed_steps = 0
        self.observation_builder.reset()
        measurements = self.backend.reset(
            {"x": x, "y": y, "yaw": yaw}, self.frame_skip
        )
        observation = self._build_observation(measurements)
        return observation, self._info(measurements, observation)

    def step(self, action):
        action = np.asarray(action, dtype=np.float32).reshape(2)
        action = np.clip(action, self.action_space.low, self.action_space.high)
        linear_velocity = float(action[0]) * self.max_linear_velocity
        angular_velocity = float(action[1]) * self.max_angular_velocity
        previous_area = self.observation_builder.previous_target_area
        measurements = self.backend.step(
            linear_velocity, angular_velocity, self.frame_skip
        )
        observation = self._build_observation(measurements)
        succeeded = observation[0] > 0.5 and observation[2] >= self.success_area
        reward = calculate_reward(
            previous_area,
            observation,
            action,
            terminal_reward=10.0 if succeeded else 0.0,
        )
        self.elapsed_steps += 1
        truncated = self.elapsed_steps >= self.max_episode_steps
        return (
            observation,
            reward,
            succeeded,
            truncated,
            self._info(measurements, observation),
        )

    def close(self):
        self.backend.close()

    def _build_observation(self, measurements):
        values = self.observation_builder.build(
            measurements["colors"],
            measurements["forward_velocity"],
            measurements["yaw_rate"],
            measurements["detection_age"],
        )
        return np.asarray(values, dtype=np.float32)

    @staticmethod
    def _info(measurements, observation):
        return {
            "target_visible": bool(observation[0]),
            "target_area": float(observation[2]),
            "position": measurements["position"],
            "heading": measurements["heading"],
        }
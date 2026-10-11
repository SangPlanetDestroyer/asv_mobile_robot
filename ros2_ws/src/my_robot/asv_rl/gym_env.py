"""Gymnasium environment for approaching a colored target ball."""

import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from asv_rl_core import AsvObservationBuilder, calculate_reward
from asv_rl.asv_ros_backend import AsvRosGazeboBackend

TARGET_CENTERING_YAW_OFFSET = -0.5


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
        geofence=(-28.5, 28.5, -13.5, 13.5),
        sensor_timeout=0.5,
    ):
        super().__init__()
        self.backend = backend or AsvRosGazeboBackend()
        self.frame_skip = frame_skip
        self.max_episode_steps = max_episode_steps
        self.success_area = success_area
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.geofence = geofence
        self.sensor_timeout = sensor_timeout
        self.observation_builder = AsvObservationBuilder(target_color="green")
        self.elapsed_steps = 0
        self.termination_reason = None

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
            options.get(
                "yaw",
                math.pi / 2.0
                + TARGET_CENTERING_YAW_OFFSET
                + self.np_random.uniform(-0.15, 0.15),
            )
        )
        self.elapsed_steps = 0
        self.termination_reason = None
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
        self.elapsed_steps += 1
        terminated, termination_reason = self._evaluate_termination(measurements)
        succeeded = observation[0] > 0.5 and observation[2] >= self.success_area
        if not terminated and succeeded:
            terminated = True
            termination_reason = "success"
        truncated = self.elapsed_steps >= self.max_episode_steps and not terminated
        reward = calculate_reward(
            previous_area,
            observation,
            action,
            terminal_reward=10.0 if succeeded else 0.0,
        )
        info = self._info(measurements, observation)
        info["termination_reason"] = termination_reason
        info["terminated"] = terminated
        info["truncated"] = truncated
        info["success"] = succeeded
        info["collision"] = info["geofence_violation"]
        self.termination_reason = termination_reason
        return observation, reward, terminated, truncated, info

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

    def _inside_geofence(self, position):
        minimum_x, maximum_x, minimum_y, maximum_y = self.geofence
        return (
            minimum_x <= position[0] <= maximum_x
            and minimum_y <= position[1] <= maximum_y
        )

    def _evaluate_termination(self, measurements):
        position = tuple(measurements.get("position", (0.0, 0.0)))
        detection_age = float(measurements.get("detection_age", 0.0))
        geofence_violation = not self._inside_geofence(position)
        sensor_timeout = detection_age > self.sensor_timeout
        if geofence_violation:
            return True, "collision"
        if sensor_timeout:
            return True, "sensor_timeout"
        return False, None

    def _info(self, measurements, observation):
        position = tuple(measurements.get("position", (0.0, 0.0)))
        geofence_violation = not self._inside_geofence(position)
        sensor_timeout = float(measurements.get("detection_age", 0.0)) > self.sensor_timeout
        return {
            "target_visible": bool(observation[0]),
            "target_area": float(observation[2]),
            "position": position,
            "heading": measurements["heading"],
            "collision": geofence_violation,
            "geofence_violation": geofence_violation,
            "sensor_timeout": sensor_timeout,
        }

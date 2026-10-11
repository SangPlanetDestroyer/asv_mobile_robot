"""Gymnasium environment for traversing camera-detected buoy gates."""

import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from asv_rl_core import AsvObservationBuilder, calculate_reward
from asv_rl.asv_ros_backend import AsvRosGazeboBackend

DEFAULT_START_XY = (-4.47, -11.0)
DEFAULT_START_YAW = 1.5708
DEFAULT_GATE_COUNT = 3
GATE_PASS_VERTICAL = 0.75
GATE_PASS_CENTER_TOLERANCE = 0.25
GATE_CLEAR_VERTICAL = 0.35
GATE_CLEAR_FRAMES = 2


class AsvApproachEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(
        self,
        backend=None,
        frame_skip=100,
        max_episode_steps=300,
        gate_count=DEFAULT_GATE_COUNT,
        max_linear_velocity=0.5,
        max_angular_velocity=1.2,
        geofence=(-28.5, 28.5, -13.5, 13.5),
        sensor_timeout=0.5,
        gate_pass_vertical=GATE_PASS_VERTICAL,
        gate_pass_center_tolerance=GATE_PASS_CENTER_TOLERANCE,
    ):
        super().__init__()
        self.backend = backend or AsvRosGazeboBackend()
        self.frame_skip = frame_skip
        self.max_episode_steps = max_episode_steps
        self.gate_count = gate_count
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.geofence = geofence
        self.sensor_timeout = sensor_timeout
        self.gate_pass_vertical = gate_pass_vertical
        self.gate_pass_center_tolerance = gate_pass_center_tolerance
        self.observation_builder = AsvObservationBuilder()
        self.elapsed_steps = 0
        self.termination_reason = None
        self.gates_completed = 0
        self._awaiting_gate_clear = False
        self._gate_clear_frames = 0
        self._previous_observation = None

        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0], dtype=np.float32),
            dtype=np.float32,
        )
        self.observation_space = spaces.Box(
            low=np.array(
                [0.0, -1.0, -1.0, 0.0, -1.0, 0.0, -1.0, -1.0, 0.0],
                dtype=np.float32,
            ),
            high=np.ones(9, dtype=np.float32),
            dtype=np.float32,
        )

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        x = float(options.get("x", DEFAULT_START_XY[0]))
        y = float(options.get("y", DEFAULT_START_XY[1]))
        yaw = float(options.get("yaw", DEFAULT_START_YAW))
        self.elapsed_steps = 0
        self.termination_reason = None
        self.gates_completed = 0
        self._awaiting_gate_clear = False
        self._gate_clear_frames = 0
        self._previous_observation = None
        self.observation_builder.reset()
        measurements = self.backend.reset(
            {"x": x, "y": y, "yaw": yaw}, self.frame_skip
        )
        observation = self._build_observation(measurements)
        self._previous_observation = observation.copy()
        return observation, self._info(measurements, observation)

    def step(self, action):
        action = np.asarray(action, dtype=np.float32).reshape(2)
        action = np.clip(action, self.action_space.low, self.action_space.high)
        linear_velocity = float(action[0]) * self.max_linear_velocity
        angular_velocity = float(action[1]) * self.max_angular_velocity
        previous_observation = self._previous_observation
        measurements = self.backend.step(
            linear_velocity, angular_velocity, self.frame_skip
        )
        observation = self._build_observation(measurements)
        self.elapsed_steps += 1
        terminated, termination_reason = self._evaluate_termination(measurements)
        checkpoint_passed = False
        if not terminated:
            checkpoint_passed = self._update_gate_progress(observation)
        succeeded = self.gates_completed >= self.gate_count
        if not terminated and succeeded:
            terminated = True
            termination_reason = "success"
        truncated = self.elapsed_steps >= self.max_episode_steps and not terminated
        reward = calculate_reward(
            previous_observation,
            observation,
            action,
            checkpoint_reward=2.0 if checkpoint_passed else 0.0,
            terminal_reward=10.0 if succeeded else 0.0,
        )
        info = self._info(measurements, observation)
        info["termination_reason"] = termination_reason
        info["terminated"] = terminated
        info["truncated"] = truncated
        info["success"] = succeeded
        info["checkpoint_passed"] = checkpoint_passed
        info["gates_completed"] = self.gates_completed
        info["collision"] = info["geofence_violation"]
        self.termination_reason = termination_reason
        self._previous_observation = observation.copy()
        return observation, reward, terminated, truncated, info

    def close(self):
        self.backend.close()

    def _build_observation(self, measurements):
        values = self.observation_builder.build(
            measurements["colors"],
            measurements["forward_velocity"],
            measurements["yaw_rate"],
            measurements["detection_age"],
            gate_index=self.gates_completed,
            total_gates=self.gate_count,
        )
        return np.asarray(values, dtype=np.float32)

    def _update_gate_progress(self, observation):
        gate_visible = observation[0] > 0.5
        gate_bearing = float(observation[1])
        gate_vertical = float(observation[2])

        if self._awaiting_gate_clear:
            if not gate_visible or gate_vertical < GATE_CLEAR_VERTICAL:
                self._gate_clear_frames += 1
                if self._gate_clear_frames >= GATE_CLEAR_FRAMES:
                    self._awaiting_gate_clear = False
                    self._gate_clear_frames = 0
            else:
                self._gate_clear_frames = 0
            return False

        passed = (
            gate_visible
            and gate_vertical >= self.gate_pass_vertical
            and abs(gate_bearing) <= self.gate_pass_center_tolerance
        )
        if passed:
            self.gates_completed += 1
            self._awaiting_gate_clear = self.gates_completed < self.gate_count
            self._gate_clear_frames = 0
        return passed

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
            "gate_visible": bool(observation[0]),
            "gate_bearing": float(observation[1]),
            "gate_vertical": float(observation[2]),
            "gate_area": float(observation[3]),
            "position": position,
            "heading": measurements["heading"],
            "collision": geofence_violation,
            "geofence_violation": geofence_violation,
            "sensor_timeout": sensor_timeout,
        }

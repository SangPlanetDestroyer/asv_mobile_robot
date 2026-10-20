#!/usr/bin/env python3

import math
from enum import Enum


class GateState(Enum):
    SEARCH = "SEARCH"
    ALIGN = "ALIGN"
    APPROACH = "APPROACH"
    VERIFY_PASS = "VERIFY_PASS"
    COMPLETE = "COMPLETE"


class GateCheckpointTracker:
    def __init__(
        self,
        expected_gate_count=10,
        stable_frames=3,
        centered_bearing=0.2,
        maximum_pair_vertical_delta=0.25,
        minimum_pair_width=0.04,
        maximum_pair_range_delta=1.0,
        near_range=2.0,
        minimum_pass_distance=0.5,
        pass_range_increase=0.7,
        pass_confirm_frames=3,
        duplicate_gate_radius=1.5,
    ):
        if expected_gate_count <= 0:
            raise ValueError("expected_gate_count must be positive")
        if stable_frames <= 0 or pass_confirm_frames <= 0:
            raise ValueError("frame thresholds must be positive")

        self.expected_gate_count = expected_gate_count
        self.stable_frames = stable_frames
        self.centered_bearing = centered_bearing
        self.maximum_pair_vertical_delta = maximum_pair_vertical_delta
        self.minimum_pair_width = minimum_pair_width
        self.maximum_pair_range_delta = maximum_pair_range_delta
        self.near_range = near_range
        self.minimum_pass_distance = minimum_pass_distance
        self.pass_range_increase = pass_range_increase
        self.pass_confirm_frames = pass_confirm_frames
        self.duplicate_gate_radius = duplicate_gate_radius

        self.gate_index = 0
        self.state = GateState.SEARCH
        self.active_gate_position = None
        self.stable_frame_count = 0
        self.centered_frame_count = 0
        self.minimum_observed_range = None
        self.close_approach_position = None
        self.range_increase_count = 0
        self.missing_frame_count = 0
        self.passed_gate_positions = []
        self.last_event = "waiting_for_gate"

    def update(self, colors, position, heading):
        if self.state == GateState.COMPLETE:
            return None
        if (
            position is None
            or len(position) != 2
            or not all(math.isfinite(float(value)) for value in (*position, heading))
        ):
            return None

        candidate = self._select_gate(colors, position, heading)
        if candidate is None:
            return self._handle_missing_candidate(position)

        if self.state == GateState.SEARCH:
            self.active_gate_position = candidate["position"]
            self.stable_frame_count = 1
            self.centered_frame_count = 0
            self.state = GateState.ALIGN
            self.last_event = "valid_pair_found"
            return None

        if not self._same_gate(candidate["position"]):
            if self.state == GateState.VERIFY_PASS:
                return self._handle_missing_candidate(position)
            self._start_tracking(candidate)
            self.last_event = "tracking_new_pair"
            return None

        self.missing_frame_count = 0
        self.stable_frame_count += 1

        if self.state == GateState.ALIGN:
            if abs(candidate["bearing"]) <= self.centered_bearing:
                self.centered_frame_count += 1
            else:
                self.centered_frame_count = 0
            if (
                self.stable_frame_count >= self.stable_frames
                and self.centered_frame_count >= 2
            ):
                self.state = GateState.APPROACH
                self.last_event = "pair_aligned"
            return None

        if self.state == GateState.APPROACH:
            if candidate["range"] <= self.near_range:
                self.state = GateState.VERIFY_PASS
                self.minimum_observed_range = candidate["range"]
                self.close_approach_position = position
                self.range_increase_count = 0
                self.last_event = "close_approach_confirmed"
            else:
                self.last_event = "approaching_pair"
            return None

        if self.state == GateState.VERIFY_PASS:
            if self.minimum_observed_range is None:
                self.minimum_observed_range = candidate["range"]
            if candidate["range"] <= self.minimum_observed_range:
                self.minimum_observed_range = candidate["range"]
                self.range_increase_count = 0
            elif (
                candidate["range"] - self.minimum_observed_range
                >= self.pass_range_increase
            ):
                self.range_increase_count += 1
            else:
                self.range_increase_count = 0

            if self.range_increase_count >= self.pass_confirm_frames:
                return self._commit_checkpoint()
            self.last_event = "verifying_pass"
        return None

    def _handle_missing_candidate(self, position=None):
        if self.state == GateState.VERIFY_PASS:
            if (
                position is None
                or self.close_approach_position is None
                or math.dist(position, self.close_approach_position)
                < self.minimum_pass_distance
            ):
                self.missing_frame_count = 0
                self.last_event = "waiting_for_motion_after_close_approach"
                return None
            self.missing_frame_count += 1
            self.last_event = "confirming_gate_disappearance"
            if self.missing_frame_count >= self.pass_confirm_frames:
                return self._commit_checkpoint()
            return None

        if self.state != GateState.SEARCH:
            self._reset_active_gate()
            self.state = GateState.SEARCH
            self.last_event = "pair_lost_before_close_approach"
        else:
            self.last_event = "searching_for_gate"
        return None

    def _commit_checkpoint(self):
        self.gate_index += 1
        if self.active_gate_position is not None:
            self.passed_gate_positions.append(self.active_gate_position)
        self._reset_active_gate()
        if self.gate_index >= self.expected_gate_count:
            self.state = GateState.COMPLETE
            self.last_event = "mission_gate_checkpoints_complete"
        else:
            self.state = GateState.SEARCH
            self.last_event = "gate_passed"
        return self.last_event

    def _start_tracking(self, candidate):
        self._reset_active_gate()
        self.active_gate_position = candidate["position"]
        self.stable_frame_count = 1
        self.state = GateState.ALIGN

    def _reset_active_gate(self):
        self.active_gate_position = None
        self.stable_frame_count = 0
        self.centered_frame_count = 0
        self.minimum_observed_range = None
        self.close_approach_position = None
        self.range_increase_count = 0
        self.missing_frame_count = 0

    def _same_gate(self, candidate_position):
        if self.active_gate_position is None:
            return False
        return math.dist(self.active_gate_position, candidate_position) <= self.duplicate_gate_radius

    def _select_gate(self, colors, position, heading):
        if not isinstance(colors, dict) or position is None:
            return None
        reds = self._valid_detections(colors.get("red", []))
        greens = self._valid_detections(colors.get("green", []))
        candidates = []
        for red in reds:
            for green in greens:
                if abs(red["y"] - green["y"]) > self.maximum_pair_vertical_delta:
                    continue
                if abs(red["x"] - green["x"]) < self.minimum_pair_width:
                    continue
                if abs(red["range"] - green["range"]) > self.maximum_pair_range_delta:
                    continue

                bearing = (red["bearing"] + green["bearing"]) / 2.0
                mean_range = (red["range"] + green["range"]) / 2.0
                world_position = (
                    position[0] + mean_range * math.cos(heading + bearing),
                    position[1] + mean_range * math.sin(heading + bearing),
                )
                if any(
                    math.dist(world_position, passed_position)
                    <= self.duplicate_gate_radius
                    for passed_position in self.passed_gate_positions
                ):
                    continue
                candidates.append(
                    {
                        "position": world_position,
                        "bearing": bearing,
                        "range": mean_range,
                    }
                )
        if not candidates:
            return None
        return min(candidates, key=lambda item: item["range"])

    @staticmethod
    def _valid_detections(detections):
        if not isinstance(detections, list):
            return []
        valid = []
        for item in detections:
            if not isinstance(item, dict):
                continue
            try:
                x = float(item["x"])
                y = float(item["y"])
                distance = float(item["estimated_range_m"])
                bearing = float(item.get("bearing_rad", x * (1.047 / 2.0)))
            except (KeyError, TypeError, ValueError):
                continue
            if not all(math.isfinite(value) for value in (x, y, distance, bearing)):
                continue
            if not -1.0 <= x <= 1.0 or not -1.0 <= y <= 1.0 or distance <= 0.0:
                continue
            valid.append(
                {
                    "x": x,
                    "y": y,
                    "range": distance,
                    "bearing": bearing,
                }
            )
        return valid

#!/usr/bin/env python3

import math
from enum import Enum


LEFT_LANE_GATES = (
    {
        "id": "G01",
        "red": (-5.60, -5.32),
        "green": (-3.79, -5.39),
        "direction": (0.0, 1.0),
    },
    {
        "id": "G02",
        "red": (-6.61, -2.04),
        "green": (-4.85, -2.11),
        "direction": (0.0, 1.0),
    },
    {
        "id": "G03",
        "red": (-5.34, 0.97),
        "green": (-3.59, 0.64),
        "direction": (0.0, 1.0),
    },
    {
        "id": "G04",
        "red": (-11.91, 7.13),
        "green": (-11.91, 8.87),
        "direction": (-1.0, 0.0),
    },
    {
        "id": "G05",
        "red": (-13.72, 7.06),
        "green": (-13.66, 8.87),
        "direction": (-1.0, 0.0),
    },
    {
        "id": "G06",
        "red": (-15.60, 7.06),
        "green": (-15.54, 8.87),
        "direction": (-1.0, 0.0),
    },
    {
        "id": "G07",
        "red": (-17.42, 7.06),
        "green": (-17.35, 8.87),
        "direction": (-1.0, 0.0),
    },
    {
        "id": "G08",
        "red": (-24.53, 3.05),
        "green": (-26.28, 3.31),
        "direction": (0.0, -1.0),
    },
    {
        "id": "G09",
        "red": (-26.01, -0.10),
        "green": (-27.82, -0.03),
        "direction": (0.0, -1.0),
    },
    {
        "id": "G10",
        "red": (-26.21, -2.98),
        "green": (-27.95, -3.31),
        "direction": (0.0, -1.0),
    },
)


class GateState(Enum):
    SEARCH = "SEARCH"
    ALIGN = "ALIGN"
    APPROACH = "APPROACH"
    VERIFY_PASS = "VERIFY_PASS"
    COMPLETE = "COMPLETE"
    MISSED = "MISSED"


class GateCheckpointTracker:
    def __init__(
        self,
        expected_gate_count=10,
        expected_gates=LEFT_LANE_GATES,
        stable_frames=3,
        centered_bearing=0.2,
        maximum_pair_vertical_delta=0.25,
        minimum_pair_width=0.04,
        maximum_pair_range_delta=1.0,
        ball_match_tolerance=1.5,
        near_range=2.0,
        pass_line_clearance=0.6,
        maximum_cross_track=0.65,
        pass_confirm_frames=3,
        camera_horizontal_fov=1.047,
        maximum_visible_range=12.0,
    ):
        if expected_gate_count <= 0 or expected_gate_count > len(expected_gates):
            raise ValueError("expected_gate_count must fit the expected gate list")
        if stable_frames <= 0 or pass_confirm_frames <= 0:
            raise ValueError("frame thresholds must be positive")

        self.expected_gates = tuple(expected_gates[:expected_gate_count])
        self.expected_gate_count = expected_gate_count
        self.stable_frames = stable_frames
        self.centered_bearing = centered_bearing
        self.maximum_pair_vertical_delta = maximum_pair_vertical_delta
        self.minimum_pair_width = minimum_pair_width
        self.maximum_pair_range_delta = maximum_pair_range_delta
        self.ball_match_tolerance = ball_match_tolerance
        self.near_range = near_range
        self.pass_line_clearance = pass_line_clearance
        self.maximum_cross_track = maximum_cross_track
        self.pass_confirm_frames = pass_confirm_frames
        self.camera_horizontal_fov = camera_horizontal_fov
        self.maximum_visible_range = maximum_visible_range

        self.gate_index = 0
        self.state = GateState.SEARCH
        self.stable_frame_count = 0
        self.centered_frame_count = 0
        self.pass_confirm_count = 0
        self.last_event = "waiting_for_gate"
        self.last_verdict = "TN"
        self.last_ground_truth_visible = False
        self.last_pair_detected = False
        self.last_observed_pair = None
        self.classification_counts = {"TP": 0, "FP": 0, "FN": 0, "TN": 0}

    @property
    def current_gate(self):
        if self.gate_index >= self.expected_gate_count:
            return None
        return self.expected_gates[self.gate_index]

    @staticmethod
    def gate_center(gate):
        return (
            (gate["red"][0] + gate["green"][0]) / 2.0,
            (gate["red"][1] + gate["green"][1]) / 2.0,
        )

    def update(self, colors, position, heading):
        if self.state in (GateState.COMPLETE, GateState.MISSED):
            return None
        if (
            position is None
            or len(position) != 2
            or not all(math.isfinite(float(value)) for value in (*position, heading))
        ):
            return None

        gate = self.current_gate
        candidates = self._candidate_pairs(colors, position, heading)
        observed_pair = self._match_expected_gate(candidates, gate)
        ground_truth_visible = self._is_gate_visible(gate, position, heading)
        pair_detected = observed_pair is not None
        if ground_truth_visible:
            verdict = "TP" if pair_detected else "FN"
        else:
            verdict = "FP" if pair_detected else "TN"

        self.last_verdict = verdict
        self.last_ground_truth_visible = ground_truth_visible
        self.last_pair_detected = pair_detected
        self.last_observed_pair = observed_pair
        self.classification_counts[verdict] += 1

        if observed_pair is None:
            self.stable_frame_count = 0
            self.centered_frame_count = 0
            if self.state == GateState.SEARCH:
                self.last_event = "expected_gate_not_detected"
            elif self.state == GateState.VERIFY_PASS:
                return self._verify_robot_crossed_gate(gate, position)
            elif self.state == GateState.ALIGN:
                self.last_event = "expected_pair_lost_continue_alignment"
            elif self.state == GateState.APPROACH:
                if math.dist(position, self.gate_center(gate)) <= self.near_range:
                    self.state = GateState.VERIFY_PASS
                    self.pass_confirm_count = 0
                    self.last_event = "close_approach_confirmed_without_pair"
                else:
                    self.last_event = "approaching_expected_gate_without_pair"
            else:
                self.last_event = "expected_pair_lost"
            return None

        if self.state == GateState.SEARCH:
            self.state = GateState.ALIGN
            self.stable_frame_count = 1
            self.last_event = "expected_pair_found"
            return None

        self.stable_frame_count += 1
        if self.state == GateState.ALIGN:
            if abs(observed_pair["bearing"]) <= self.centered_bearing:
                self.centered_frame_count += 1
            else:
                self.centered_frame_count = 0
            if (
                self.stable_frame_count >= self.stable_frames
                and self.centered_frame_count >= 2
            ):
                self.state = GateState.APPROACH
                self.last_event = "expected_pair_aligned"
            return None

        if self.state == GateState.APPROACH:
            distance = math.dist(position, self.gate_center(gate))
            if distance <= self.near_range:
                self.state = GateState.VERIFY_PASS
                self.pass_confirm_count = 0
                self.last_event = "close_approach_confirmed"
            else:
                self.last_event = "approaching_expected_gate"
            return None

        if self.state == GateState.VERIFY_PASS:
            return self._verify_robot_crossed_gate(gate, position)
        return None

    def _verify_robot_crossed_gate(self, gate, position):
        center = self.gate_center(gate)
        direction = gate["direction"]
        delta_x = position[0] - center[0]
        delta_y = position[1] - center[1]
        progress = delta_x * direction[0] + delta_y * direction[1]
        cross_track = abs(delta_x * -direction[1] + delta_y * direction[0])

        if progress >= self.pass_line_clearance:
            if cross_track <= self.maximum_cross_track:
                self.pass_confirm_count += 1
                self.last_event = "confirming_gate_line_crossing"
                if self.pass_confirm_count >= self.pass_confirm_frames:
                    return self._commit_checkpoint()
            else:
                self.state = GateState.MISSED
                self.last_event = "gate_line_crossed_outside_passage"
        else:
            self.pass_confirm_count = 0
            self.last_event = "waiting_for_expected_gate_line_crossing"
        return None

    def _commit_checkpoint(self):
        passed_gate = self.current_gate
        self.gate_index += 1
        self.stable_frame_count = 0
        self.centered_frame_count = 0
        self.pass_confirm_count = 0
        if self.gate_index >= self.expected_gate_count:
            self.state = GateState.COMPLETE
            self.last_event = "all_gate_checkpoints_complete"
        else:
            self.state = GateState.SEARCH
            self.last_event = f"{passed_gate['id']}_passed"
        return self.last_event

    def _candidate_pairs(self, colors, position, heading):
        if not isinstance(colors, dict):
            return []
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
                red_world = self._project_detection(red, position, heading)
                green_world = self._project_detection(green, position, heading)
                candidates.append(
                    {
                        "red": red_world,
                        "green": green_world,
                        "bearing": (red["bearing"] + green["bearing"]) / 2.0,
                        "range": (red["range"] + green["range"]) / 2.0,
                    }
                )
        return candidates

    def _match_expected_gate(self, candidates, gate):
        if not candidates or gate is None:
            return None
        expected_red = gate["red"]
        expected_green = gate["green"]
        ranked = []
        for candidate in candidates:
            red_error = math.dist(candidate["red"], expected_red)
            green_error = math.dist(candidate["green"], expected_green)
            if (
                red_error <= self.ball_match_tolerance
                and green_error <= self.ball_match_tolerance
            ):
                ranked.append(
                    (
                        red_error + green_error,
                        {
                            **candidate,
                            "red_error": red_error,
                            "green_error": green_error,
                        },
                    )
                )
        if not ranked:
            return None
        return min(ranked, key=lambda item: item[0])[1]

    def _is_gate_visible(self, gate, position, heading):
        if gate is None:
            return False
        center = self.gate_center(gate)
        delta_x = center[0] - position[0]
        delta_y = center[1] - position[1]
        distance = math.hypot(delta_x, delta_y)
        bearing = self._camera_bearing(delta_x, delta_y, heading)
        return (
            distance <= self.maximum_visible_range
            and abs(bearing) <= self.camera_horizontal_fov / 2.0
        )

    @staticmethod
    def _camera_bearing(delta_x, delta_y, heading):
        world_bearing = math.atan2(delta_y, delta_x)
        return math.atan2(
            math.sin(heading - world_bearing),
            math.cos(heading - world_bearing),
        )

    @staticmethod
    def _project_detection(detection, position, heading):
        world_heading = heading - detection["bearing"]
        return (
            position[0] + detection["range"] * math.cos(world_heading),
            position[1] + detection["range"] * math.sin(world_heading),
        )

    def snapshot(self, position=None, heading=None):
        gate = self.current_gate
        center = None if gate is None else self.gate_center(gate)
        return {
            "gate_index": self.gate_index,
            "gate_count": self.expected_gate_count,
            "state": self.state.value,
            "event": self.last_event,
            "verdict": self.last_verdict,
            "ground_truth_visible": self.last_ground_truth_visible,
            "pair_detected": self.last_pair_detected,
            "classification_counts": dict(self.classification_counts),
            "gate": None
            if gate is None
            else {
                "id": gate["id"],
                "red": list(gate["red"]),
                "green": list(gate["green"]),
                "center": list(center),
                "direction": list(gate["direction"]),
            },
            "robot_position": None if position is None else list(position),
            "robot_heading": heading,
            "observed_pair": self.last_observed_pair,
        }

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

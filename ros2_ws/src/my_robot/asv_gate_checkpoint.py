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


# G13, the dock, in the same form as G01-G10: the outer two of the three blue balls take the
# "red" (left) and "green" (right) slot for a robot travelling east, direction is the travel
# direction. The center is the line the robot drives along; it stops short of the plane.
DOCK_GATE = {
    "id": "G13",
    "red": (-5.34, -11.95),
    "green": (-5.34, -13.70),
    "direction": (1.0, 0.0),
}


class GateState(Enum):
    SEARCH = "SEARCH"
    DRIVE = "DRIVE"


class GateCheckpointTracker:
    def __init__(
        self,
        expected_gate_count=10,
        expected_gates=LEFT_LANE_GATES,
        centered_bearing=0.2,
        maximum_pair_vertical_delta=0.25,
        minimum_pair_width=0.04,
        maximum_pair_range_delta=1.0,
        maximum_pair_diameter_ratio=1.5,
        ball_match_tolerance=1.5,
        near_range=2.0,
        pass_line_clearance=0.6,
        maximum_cross_track=0.65,
        pass_confirm_frames=3,
        left_color="red",
    ):
        if expected_gate_count <= 0 or expected_gate_count > len(expected_gates):
            raise ValueError("expected_gate_count must fit the expected gate list")
        if pass_confirm_frames <= 0:
            raise ValueError("pass confirmation frame threshold must be positive")

        self.expected_gates = tuple(expected_gates[:expected_gate_count])
        self.expected_gate_count = expected_gate_count
        self.left_color = left_color
        self.centered_bearing = centered_bearing
        self.maximum_pair_vertical_delta = maximum_pair_vertical_delta
        self.minimum_pair_width = minimum_pair_width
        self.maximum_pair_range_delta = maximum_pair_range_delta
        self.maximum_pair_diameter_ratio = maximum_pair_diameter_ratio
        self.ball_match_tolerance = ball_match_tolerance
        self.near_range = near_range
        self.pass_line_clearance = pass_line_clearance
        self.maximum_cross_track = maximum_cross_track
        self.pass_confirm_frames = pass_confirm_frames

        self.gate_index = 0
        self.state = GateState.SEARCH
        self.pass_confirm_count = 0
        self.pass_tracking = False
        self.checkpoint_missed = False
        self.last_event = "waiting_for_gate"
        self.last_observed_pair = None
        self.pair_order_correction = False
        self.partial_pair_blocked = False
        self.red_detected = False
        self.green_detected = False
        self.unmatched_nearest_color = None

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
        if self.current_gate is None or self.checkpoint_missed:
            return None
        if (
            position is None
            or len(position) != 2
            or not all(math.isfinite(float(value)) for value in (*position, heading))
        ):
            return None

        gate = self.current_gate
        red_detections = self._valid_detections(
            colors.get("red", []) if isinstance(colors, dict) else []
        )
        green_detections = self._valid_detections(
            colors.get("green", []) if isinstance(colors, dict) else []
        )
        self.red_detected = bool(red_detections)
        self.green_detected = bool(green_detections)
        self.unmatched_nearest_color = self._unmatched_nearest_color(
            red_detections,
            green_detections,
        )
        candidates = self.candidate_pairs(colors, position, heading)
        observed_pair = self._match_expected_gate(candidates, gate)
        self.last_observed_pair = observed_pair
        self.partial_pair_blocked = (
            observed_pair is None and self._has_visible_ball(colors)
        )

        if self.state == GateState.DRIVE:
            if self.partial_pair_blocked:
                self.pass_confirm_count = 0
                self.last_event = "expected_pair_lost_stop"
                return None
            previous_gate_index = self.gate_index
            if math.dist(position, self.gate_center(gate)) <= self.near_range:
                self.pass_tracking = True
            checkpoint_event = None
            if self.pass_tracking:
                checkpoint_event = self._update_checkpoint(gate, position)
            if self.gate_index != previous_gate_index or self.checkpoint_missed:
                return checkpoint_event

        if self.state == GateState.SEARCH:
            if observed_pair is not None and self._pair_order_is_inverted(observed_pair):
                self.pair_order_correction = True
                self.last_event = "pair_order_inverted_turn_opposite"
                return None
            if self.pair_order_correction:
                if not self._pair_order_is_correct(observed_pair):
                    self.last_event = "correcting_pair_order_waiting_for_two_balls"
                    return None
                self.pair_order_correction = False

        if observed_pair is None:
            if self.state == GateState.SEARCH:
                self.last_event = "expected_gate_not_detected"
            else:
                self.last_event = "expected_pair_lost_continue_drive"
            return None

        if self.state == GateState.SEARCH:
            if abs(observed_pair["bearing"]) > self.centered_bearing:
                self.last_event = "expected_pair_found_off_center_continue_scan"
                return None
            self.state = GateState.DRIVE
            self.last_event = "expected_pair_centered_drive"
            return None

        if self.pass_tracking:
            self.last_event = "confirming_gate_line_crossing"
        return None

    def _left_right_x(self, pair):
        """Camera x of the ball that belongs on the left and of the one that belongs on the right."""
        red_x = pair.get("red_x")
        green_x = pair.get("green_x")
        return (red_x, green_x) if self.left_color == "red" else (green_x, red_x)

    def _pair_order_is_inverted(self, pair):
        left_x, right_x = self._left_right_x(pair)
        return (
            left_x is not None
            and right_x is not None
            and (left_x > 0.0 or right_x < 0.0)
        )

    def _pair_order_is_correct(self, pair):
        if pair is None:
            return False
        left_x, right_x = self._left_right_x(pair)
        return (
            pair.get("inferred_color") is None
            and left_x is not None
            and right_x is not None
            and left_x < 0.0
            and right_x > 0.0
        )

    @classmethod
    def nearest_unmatched(cls, colors, maximum_pair_range_delta=1.0):
        """(color, range) of the nearest ball whose partner is not in view, or None.

        None when there is no ball, or the nearest red and green are close enough in range
        to belong together. Independent of gate progress, unlike unmatched_nearest_color.
        """
        if not isinstance(colors, dict):
            return None
        reds = cls._valid_detections(colors.get("red", []))
        greens = cls._valid_detections(colors.get("green", []))
        if not reds and not greens:
            return None
        if not reds:
            return "green", min(detection["range"] for detection in greens)
        if not greens:
            return "red", min(detection["range"] for detection in reds)
        nearest_red = min(detection["range"] for detection in reds)
        nearest_green = min(detection["range"] for detection in greens)
        if abs(nearest_red - nearest_green) <= maximum_pair_range_delta:
            return None
        if nearest_red < nearest_green:
            return "red", nearest_red
        return "green", nearest_green

    @classmethod
    def nearest_unmatched_color(cls, colors, maximum_pair_range_delta=1.0):
        """Color of the nearest ball whose partner is not in view, or None."""
        unmatched = cls.nearest_unmatched(colors, maximum_pair_range_delta)
        return None if unmatched is None else unmatched[0]

    @classmethod
    def _has_visible_ball(cls, colors):
        return isinstance(colors, dict) and bool(
            cls._valid_detections(colors.get("red", []))
            or cls._valid_detections(colors.get("green", []))
        )

    def _unmatched_nearest_color(self, reds, greens):
        if not reds:
            return "green" if greens else None
        if not greens:
            return "red"

        nearest_red = min(reds, key=lambda detection: detection["range"])
        nearest_green = min(greens, key=lambda detection: detection["range"])
        if (
            abs(nearest_red["range"] - nearest_green["range"])
            <= self.maximum_pair_range_delta
        ):
            return None
        nearest_color, nearest_detection = min(
            (
                ("red", nearest_red),
                ("green", nearest_green),
            ),
            key=lambda item: item[1]["range"],
        )
        return nearest_color if nearest_detection else None

    def _update_checkpoint(self, gate, position):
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
                self.checkpoint_missed = True
                self.last_event = "gate_line_crossed_outside_passage"
        else:
            self.pass_confirm_count = 0
            if self.pass_tracking:
                self.last_event = "waiting_for_expected_gate_line_crossing"
        return None

    def _commit_checkpoint(self):
        passed_gate = self.current_gate
        self.gate_index += 1
        self.pass_confirm_count = 0
        self.pass_tracking = False
        if self.gate_index >= self.expected_gate_count:
            self.last_event = "all_gate_checkpoints_complete"
        else:
            self.state = GateState.SEARCH
            self.last_event = f"{passed_gate['id']}_passed"
        return self.last_event

    def candidate_pairs(self, colors, position, heading):
        if not isinstance(colors, dict):
            return []
        reds = self._valid_detections(colors.get("red", []))
        greens = self._valid_detections(colors.get("green", []))
        if not reds or not greens:
            return []

        candidates = []
        for red in reds:
            for green in greens:
                if abs(red["y"] - green["y"]) > self.maximum_pair_vertical_delta:
                    continue
                if abs(red["x"] - green["x"]) < self.minimum_pair_width:
                    continue
                if abs(red["range"] - green["range"]) > self.maximum_pair_range_delta:
                    continue
                if red["diameter_px"] is not None and green["diameter_px"] is not None:
                    diameter_ratio = max(
                        red["diameter_px"], green["diameter_px"]
                    ) / min(red["diameter_px"], green["diameter_px"])
                    if diameter_ratio > self.maximum_pair_diameter_ratio:
                        continue
                red_world = self._project_detection(red, position, heading)
                green_world = self._project_detection(green, position, heading)
                candidates.append(
                    {
                        "red": red_world,
                        "green": green_world,
                        "bearing": (red["bearing"] + green["bearing"]) / 2.0,
                        "red_bearing": red["bearing"],
                        "green_bearing": green["bearing"],
                        "range": (red["range"] + green["range"]) / 2.0,
                        "red_range": red["range"],
                        "green_range": green["range"],
                        "inferred_color": None,
                        "red_x": red["x"],
                        "green_x": green["x"],
                        "red_center_px": red.get("center_px"),
                        "green_center_px": green.get("center_px"),
                    }
                )
        return candidates

    def _match_expected_gate(self, candidates, gate):
        if not candidates or gate is None:
            return None
        nearest = min(candidates, key=lambda candidate: candidate["range"])
        expected_red = gate["red"]
        expected_green = gate["green"]
        red_error = math.dist(nearest["red"], expected_red)
        green_error = math.dist(nearest["green"], expected_green)
        if (
            red_error > self.ball_match_tolerance
            or green_error > self.ball_match_tolerance
        ):
            return None
        return {
            **nearest,
            "red_error": red_error,
            "green_error": green_error,
        }

    @staticmethod
    def _bearing_to_target(target, position, heading):
        world_bearing = math.atan2(target[1] - position[1], target[0] - position[0])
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
            "pair_order_correction": self.pair_order_correction,
            "partial_pair_blocked": self.partial_pair_blocked,
            "red_detected": self.red_detected,
            "green_detected": self.green_detected,
            "unmatched_nearest_color": self.unmatched_nearest_color,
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
                diameter = item.get("diameter_px")
                diameter = None if diameter is None else float(diameter)
                center_px = item.get("center_px")
                if (
                    not isinstance(center_px, (list, tuple))
                    or len(center_px) != 2
                ):
                    center_px = None
                else:
                    center_px = [float(value) for value in center_px]
            except (KeyError, TypeError, ValueError):
                continue
            values = (x, y, distance, bearing)
            if not all(math.isfinite(value) for value in values):
                continue
            if diameter is not None and (
                not math.isfinite(diameter) or diameter <= 0.0
            ):
                continue
            if center_px is not None and not all(
                math.isfinite(value) for value in center_px
            ):
                continue
            if not -1.0 <= x <= 1.0 or not -1.0 <= y <= 1.0 or distance <= 0.0:
                continue
            valid.append(
                {
                    "x": x,
                    "y": y,
                    "range": distance,
                    "bearing": bearing,
                    "diameter_px": diameter,
                    "center_px": center_px,
                }
            )
        return valid

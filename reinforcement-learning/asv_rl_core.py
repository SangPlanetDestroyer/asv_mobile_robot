"""Observation and reward helpers for camera-based ASV navigation training."""

OBSERVATION_FIELDS = (
    "gate_visible",
    "gate_bearing",
    "gate_vertical",
    "gate_area",
    "gate_area_delta",
    "gate_width",
    "forward_velocity",
    "yaw_rate",
    "gate_progress",
)


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


class AsvObservationBuilder:
    """Build a camera observation for the nearest red-green buoy gate."""

    def __init__(
        self,
        max_detection_age=0.5,
        max_linear_velocity=1.0,
        max_angular_velocity=2.0,
        max_pair_vertical_delta=0.25,
        min_pair_width=0.04,
        max_pair_range_delta_m=1.0,
    ):
        self.max_detection_age = max_detection_age
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.max_pair_vertical_delta = max_pair_vertical_delta
        self.min_pair_width = min_pair_width
        self.max_pair_range_delta_m = max_pair_range_delta_m
        self.previous_gate_area = 0.0

    def reset(self):
        self.previous_gate_area = 0.0

    def build(
        self,
        colors,
        forward_velocity,
        yaw_rate,
        detection_age=0.0,
        gate_index=0,
        total_gates=3,
    ):
        gate = self._select_gate(colors, detection_age)
        gate_progress = clamp(float(gate_index) / max(total_gates, 1), 0.0, 1.0)
        normalized_velocity = self._normalize(forward_velocity, self.max_linear_velocity)
        normalized_yaw_rate = self._normalize(yaw_rate, self.max_angular_velocity)
        if gate is None:
            self.previous_gate_area = 0.0
            return (
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                normalized_velocity,
                normalized_yaw_rate,
                gate_progress,
            )

        red, green = gate
        bearing = clamp((red["x"] + green["x"]) / 2.0, -1.0, 1.0)
        vertical = clamp((red["y"] + green["y"]) / 2.0, -1.0, 1.0)
        area = clamp((red["area"] + green["area"]) / 2.0, 0.0, 1.0)
        area_delta = clamp(area - self.previous_gate_area, -1.0, 1.0)
        width = clamp(abs(red["x"] - green["x"]) / 2.0, 0.0, 1.0)
        self.previous_gate_area = area
        return (
            1.0,
            bearing,
            vertical,
            area,
            area_delta,
            width,
            normalized_velocity,
            normalized_yaw_rate,
            gate_progress,
        )

    def _select_gate(self, colors, detection_age):
        if detection_age < 0.0 or detection_age > self.max_detection_age:
            return None
        if not isinstance(colors, dict):
            return None
        red_detections = colors.get("red", [])
        green_detections = colors.get("green", [])
        if not isinstance(red_detections, list) or not isinstance(green_detections, list):
            return None
        reds = [self._valid_detection(item) for item in red_detections]
        greens = [self._valid_detection(item) for item in green_detections]
        reds = [item for item in reds if item is not None]
        greens = [item for item in greens if item is not None]
        if not reds or not greens:
            return None

        candidates = []
        for red in reds:
            for green in greens:
                vertical_delta = abs(red["y"] - green["y"])
                width = abs(red["x"] - green["x"])
                if vertical_delta > self.max_pair_vertical_delta or width < self.min_pair_width:
                    continue
                both_ranges_known = (
                    red["estimated_range_m"] is not None
                    and green["estimated_range_m"] is not None
                )
                if both_ranges_known:
                    range_delta = abs(red["estimated_range_m"] - green["estimated_range_m"])
                    if range_delta > self.max_pair_range_delta_m:
                        continue
                    mean_range = (red["estimated_range_m"] + green["estimated_range_m"]) / 2.0
                else:
                    range_delta = float("inf")
                    mean_range = float("inf")
                midpoint_x = (red["x"] + green["x"]) / 2.0
                midpoint_y = (red["y"] + green["y"]) / 2.0
                confidence = (red["confidence"] + green["confidence"]) / 2.0
                candidates.append(
                    (
                        not both_ranges_known,
                        mean_range,
                        -(red["area"] + green["area"]),
                        vertical_delta,
                        abs(midpoint_x),
                        -confidence,
                        red,
                        green,
                        midpoint_y,
                    )
                )
        if not candidates:
            return None
        candidates.sort(key=lambda candidate: candidate[:6])
        _, _, _, _, _, _, red, green, _ = candidates[0]
        return red, green

    @staticmethod
    def _valid_detection(item):
        if not isinstance(item, dict):
            return None
        try:
            detection = {
                "x": float(item["x"]),
                "y": float(item["y"]),
                "area": float(item["area"]),
                "confidence": float(item.get("confidence", 1.0)),
                "estimated_range_m": (
                    None
                    if item.get("estimated_range_m") is None
                    else float(item["estimated_range_m"])
                ),
            }
        except (KeyError, TypeError, ValueError):
            return None
        if not all(-1.0 <= detection[key] <= 1.0 for key in ("x", "y")):
            return None
        if not 0.0 <= detection["area"] <= 1.0:
            return None
        if not 0.0 <= detection["confidence"] <= 1.0:
            return None
        if detection["estimated_range_m"] is not None and detection["estimated_range_m"] <= 0.0:
            return None
        return detection

    @staticmethod
    def _normalize(value, limit):
        if limit <= 0.0:
            raise ValueError("velocity limits must be positive")
        return clamp(float(value) / limit, -1.0, 1.0)


def calculate_reward(
    previous_observation,
    observation,
    action,
    checkpoint_reward=0.0,
    terminal_reward=0.0,
):
    """Reward centering and passing the current buoy gate."""
    if len(observation) != len(OBSERVATION_FIELDS):
        raise ValueError(f"observation must have {len(OBSERVATION_FIELDS)} values")
    if len(previous_observation) != len(OBSERVATION_FIELDS):
        raise ValueError(f"previous_observation must have {len(OBSERVATION_FIELDS)} values")
    if len(action) != 2:
        raise ValueError("action must contain linear and angular velocity")

    visible, bearing, vertical, area, _area_delta, _width = observation[:6]
    previous_visible, previous_bearing, previous_vertical, previous_area = previous_observation[:4]
    area_progress = area - previous_area if visible and previous_visible else 0.0
    alignment = 0.08 * (1.0 - abs(bearing)) if visible else 0.0
    steering = -0.04 * bearing * action[1] if visible else 0.0
    forward_progress = 0.03 * max(action[0], 0.0) * (1.0 - abs(bearing)) if visible else 0.0
    vertical_progress = (
        0.02 * max(vertical - previous_vertical, 0.0)
        if visible and previous_visible
        else 0.0
    )
    effort = 0.005 * (abs(action[0]) + abs(action[1]) / 2.0)
    return (
        4.0 * area_progress
        + alignment
        + steering
        + forward_progress
        + vertical_progress
        - effort
        - 0.01
        + checkpoint_reward
        + terminal_reward
    )
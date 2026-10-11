"""Observation and reward helpers for camera-based ASV navigation training."""

OBSERVATION_FIELDS = (
    "target_visible",
    "target_bearing",
    "target_area",
    "target_area_delta",
    "forward_velocity",
    "yaw_rate",
)


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


class AsvObservationBuilder:
    """Build a fixed-size observation from existing vision and motion data."""

    def __init__(
        self,
        target_color="green",
        max_detection_age=0.5,
        max_linear_velocity=1.0,
        max_angular_velocity=2.0,
    ):
        self.target_color = target_color
        self.max_detection_age = max_detection_age
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.previous_target_area = 0.0

    def reset(self):
        self.previous_target_area = 0.0

    def build(self, colors, forward_velocity, yaw_rate, detection_age=0.0):
        target = self._select_target(colors, detection_age)
        if target is None:
            self.previous_target_area = 0.0
            return (
                0.0,
                0.0,
                0.0,
                0.0,
                self._normalize(forward_velocity, self.max_linear_velocity),
                self._normalize(yaw_rate, self.max_angular_velocity),
            )

        bearing = clamp(float(target.get("x", 0.0)), -1.0, 1.0)
        area = clamp(float(target.get("area", 0.0)), 0.0, 1.0)
        area_delta = clamp(area - self.previous_target_area, -1.0, 1.0)
        self.previous_target_area = area
        return (
            1.0,
            bearing,
            area,
            area_delta,
            self._normalize(forward_velocity, self.max_linear_velocity),
            self._normalize(yaw_rate, self.max_angular_velocity),
        )

    def _select_target(self, colors, detection_age):
        if detection_age < 0.0 or detection_age > self.max_detection_age:
            return None
        if not isinstance(colors, dict):
            return None
        detections = colors.get(self.target_color, [])
        if not isinstance(detections, list) or not detections:
            return None
        valid = [item for item in detections if isinstance(item, dict)]
        if not valid:
            return None
        return max(valid, key=lambda item: item.get("area", 0.0))

    @staticmethod
    def _normalize(value, limit):
        if limit <= 0.0:
            raise ValueError("velocity limits must be positive")
        return clamp(float(value) / limit, -1.0, 1.0)


def calculate_reward(previous_area, observation, action, terminal_reward=0.0):
    """Reward progress toward a visible target while discouraging effort."""
    if len(observation) != len(OBSERVATION_FIELDS):
        raise ValueError(f"observation must have {len(OBSERVATION_FIELDS)} values")
    if len(action) != 2:
        raise ValueError("action must contain linear and angular velocity")

    visible, bearing, area = observation[:3]
    area_progress = area - previous_area if visible else 0.0
    alignment = 0.02 * (1.0 - abs(bearing)) if visible else 0.0
    steering = -0.02 * bearing * action[1] if visible else 0.0
    forward_progress = 0.02 * max(action[0], 0.0) * (1.0 - abs(bearing)) if visible else 0.0
    effort = 0.005 * (abs(action[0]) + abs(action[1]) / 2.0)
    return (
        8.0 * area_progress
        + alignment
        + steering
        + forward_progress
        - effort
        - 0.01
        + terminal_reward
    )
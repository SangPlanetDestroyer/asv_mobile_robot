#!/usr/bin/env python3
"""Vision-only controller that drives between a red (left) and green (right) ball."""

import math
from enum import Enum


class FollowMode(Enum):
    TRACK = "TRACK"
    COAST = "COAST"
    SEARCH = "SEARCH"


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


def pair_geometry(pair):
    """Midpoint and gate-plane normal in the camera frame (right, forward).

    Range is the depth estimated from the ball diameter, so the lateral offset
    of each ball is depth * tan(bearing). Bearings are positive to the right.
    """
    red_depth = pair["red_range"]
    green_depth = pair["green_range"]
    red_right = red_depth * math.tan(pair["red_bearing"])
    green_right = green_depth * math.tan(pair["green_bearing"])
    mid_right = (red_right + green_right) / 2.0
    mid_forward = (red_depth + green_depth) / 2.0
    base_right = green_right - red_right
    base_forward = green_depth - red_depth
    width = math.hypot(base_right, base_forward)
    if width <= 1e-6:
        normal = (0.0, 1.0)
    else:
        normal = (-base_forward / width, base_right / width)
    return (mid_right, mid_forward), normal, width


def pair_aim_error(pair, normal_weight=1.0, carrot_fraction=0.2, max_carrot=1.0):
    """Heading error toward a carrot point on the gate centerline.

    Positive means the aim point is to the right of the camera axis. The carrot
    sits before the midpoint along the gate normal, so the robot lines up with
    the centerline instead of cutting straight at the midpoint at a slant.
    """
    (mid_right, mid_forward), normal, _ = pair_geometry(pair)
    carrot = clamp(
        carrot_fraction * math.hypot(mid_right, mid_forward), 0.0, max_carrot
    ) * normal_weight
    aim_right = mid_right - carrot * normal[0]
    aim_forward = mid_forward - carrot * normal[1]
    return math.atan2(aim_right, max(aim_forward, 0.05))


def pair_is_ordered(pair):
    """Red must be left of green; an inverted pair is never driven through."""
    return pair["red_bearing"] < pair["green_bearing"]


class PairFollower:
    def __init__(
        self,
        cruise_speed=0.55,
        max_angular_speed=1.2,
        steering_gain=1.6,
        error_deadband=0.02,
        slow_error=0.9,
        min_speed_scale=0.35,
        measurement_smoothing=0.4,
        stale_after=0.6,
        pass_range=2.4,
        exit_clearance=0.6,
        dropout_grace=0.6,
        coast_speed_scale=0.8,
        search_speed=0.3,
        search_turn_speed=0.5,
        search_sweep=1.75,
        search_step=1.5,
        search_turn_direction=1.0,
        track_continuity_bearing=0.3,
        track_continuity_range=0.8,
    ):
        self.cruise_speed = cruise_speed
        self.max_angular_speed = max_angular_speed
        self.steering_gain = steering_gain
        self.error_deadband = error_deadband
        self.slow_error = slow_error
        self.min_speed_scale = min_speed_scale
        self.measurement_smoothing = measurement_smoothing
        self.stale_after = stale_after
        self.pass_range = pass_range
        self.exit_clearance = exit_clearance
        self.dropout_grace = dropout_grace
        self.coast_speed_scale = coast_speed_scale
        self.search_speed = search_speed
        self.search_turn_speed = search_turn_speed
        self.search_sweep = search_sweep
        self.search_step = search_step
        self.search_turn_direction = 1.0 if search_turn_direction >= 0.0 else -1.0
        self.track_continuity_bearing = track_continuity_bearing
        self.track_continuity_range = track_continuity_range
        self.reset()

    def reset(self):
        self.mode = FollowMode.SEARCH
        self.last_time = None
        self.last_measurement_time = None
        self.tracked_pair = None
        self.error = 0.0
        self.filtered_error = None
        self.last_range = None
        self.ever_tracked = False
        self.lost_travel = 0.0
        self.lost_time = 0.0
        self.coast_distance = 0.0
        self.search_turn = 0.0
        self.search_direction = self.search_turn_direction
        self.search_sweeping = False
        self.search_phase = 0
        self.search_advance = 0.0

    def select_pair(self, pairs):
        ordered = [pair for pair in pairs if pair_is_ordered(pair)]
        if not ordered:
            return None
        if self.tracked_pair is not None:
            reference = self.tracked_pair

            def distance(pair):
                return (
                    abs(pair["bearing"] - reference["bearing"])
                    / self.track_continuity_bearing
                    + abs(pair["range"] - reference["range"])
                    / self.track_continuity_range
                )

            closest = min(ordered, key=distance)
            if distance(closest) <= 2.0:
                return closest
        return min(ordered, key=lambda pair: pair["range"])

    def update(self, now, pairs, measurement_time=None):
        dt = 0.0 if self.last_time is None else clamp(now - self.last_time, 0.0, 0.2)
        self.last_time = now

        fresh = measurement_time is None or now - measurement_time <= self.stale_after
        pair = self.select_pair(pairs) if fresh else None
        new_measurement = measurement_time is None or (
            measurement_time != self.last_measurement_time
        )
        if fresh and measurement_time is not None:
            self.last_measurement_time = measurement_time

        if pair is not None:
            return self._track(pair, new_measurement, dt)
        return self._lost(dt)

    def _track(self, pair, new_measurement, dt):
        self.mode = FollowMode.TRACK
        self.ever_tracked = True
        self.tracked_pair = pair
        self.lost_travel = 0.0
        self.lost_time = 0.0
        self.search_turn = 0.0
        self.search_sweeping = True
        self.search_phase = 0
        self.search_direction = self.search_turn_direction
        self.search_advance = 0.0

        if new_measurement or self.filtered_error is None:
            raw = pair_aim_error(pair)
            if self.filtered_error is None:
                self.filtered_error = raw
            else:
                alpha = self.measurement_smoothing
                self.filtered_error += alpha * (raw - self.filtered_error)
        self.error = self.filtered_error
        (_, mid_forward), _, _ = pair_geometry(pair)
        self.last_range = mid_forward

        shaped = math.copysign(
            max(abs(self.error) - self.error_deadband, 0.0), self.error
        )
        angular = clamp(
            -self.steering_gain * shaped,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        scale = clamp(
            1.0 - abs(self.error) / self.slow_error, self.min_speed_scale, 1.0
        )
        return self.cruise_speed * scale, angular

    def _lost(self, dt):
        previous_mode = self.mode
        if previous_mode == FollowMode.TRACK:
            passing = self.last_range is not None and self.last_range <= self.pass_range
            self.coast_distance = (
                self.last_range + self.exit_clearance if passing else 0.0
            )
            self.lost_travel = 0.0
            self.lost_time = 0.0
            self.mode = FollowMode.COAST
            self.tracked_pair = None
            self.filtered_error = None

        if self.mode == FollowMode.COAST:
            speed = self.cruise_speed * self.coast_speed_scale
            self.lost_time += dt
            self.lost_travel += speed * dt
            if self.coast_distance > 0.0:
                finished = self.lost_travel >= self.coast_distance
            else:
                finished = self.lost_time >= self.dropout_grace
            if not finished:
                return speed, 0.0
            self.mode = FollowMode.SEARCH
            self.search_turn = 0.0
            self.search_phase = 0
            self.search_advance = 0.0
            self.search_sweeping = self.ever_tracked
            self.search_direction = self.search_turn_direction

        return self._search(dt)

    def _search(self, dt):
        if self.search_sweeping:
            target = self.search_direction * self.search_sweep * (
                (1.0, -1.0, 0.0)[self.search_phase]
            )
            remaining = target - self.search_turn
            if abs(remaining) <= 0.05:
                self.search_phase += 1
                if self.search_phase >= 3:
                    self.search_sweeping = False
                    self.search_phase = 0
                    self.search_advance = 0.0
                return 0.0, 0.0
            angular = math.copysign(self.search_turn_speed, remaining)
            self.search_turn += angular * dt
            return 0.0, angular

        self.search_advance += self.search_speed * dt
        if self.search_advance >= self.search_step:
            self.search_sweeping = True
            self.search_phase = 0
            self.search_turn = 0.0
        return self.search_speed, 0.0

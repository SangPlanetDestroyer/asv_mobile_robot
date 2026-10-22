#!/usr/bin/env python3
"""Vision-only controller that drives between a red and a green ball.

On the left field red is on the robot's left and green on its right; on the right field the
colors are the other way around (`left_color`).
"""

import math
from enum import Enum


class FollowMode(Enum):
    TRACK = "TRACK"
    COAST = "COAST"
    SEARCH = "SEARCH"


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


def pair_midpoint(pair):
    """Midpoint of the pair in the camera frame as (right, forward).

    Range is the depth estimated from the ball diameter, so the lateral offset
    of each ball is depth * tan(bearing). Bearings are positive to the right.
    """
    red_depth = pair["red_range"]
    green_depth = pair["green_range"]
    red_right = red_depth * math.tan(pair["red_bearing"])
    green_right = green_depth * math.tan(pair["green_bearing"])
    return (red_right + green_right) / 2.0, (red_depth + green_depth) / 2.0


def pair_aim_error(pair):
    """Heading error toward the midpoint of the pair; positive means it is to the right.

    Aiming straight at the midpoint is deliberate. Offsetting the aim point along the gate
    normal ("carrot") needs the normal, which comes from the difference of the two range
    estimates and is too noisy: in simulation every carrot size made centering worse
    (see sim_lab/README.md).
    """
    mid_right, mid_forward = pair_midpoint(pair)
    return math.atan2(mid_right, max(mid_forward, 0.05))


def gate_center(gate):
    return (
        (gate["red"][0] + gate["green"][0]) / 2.0,
        (gate["red"][1] + gate["green"][1]) / 2.0,
    )


def gate_pre_approach(gate, distance):
    """The point `distance` before the gate center along its travel direction."""
    center = gate_center(gate)
    return (
        center[0] - gate["direction"][0] * distance,
        center[1] - gate["direction"][1] * distance,
    )


def polyline_carrot(points, lookahead):
    """The point `lookahead` meters ahead along a polyline whose first point is the robot.

    Chasing it (pure pursuit) rounds every corner of the polyline with a radius of roughly the
    lookahead instead of driving to the corner and turning on the spot.
    """
    remaining = lookahead
    for start, end in zip(points, points[1:]):
        length = math.dist(start, end)
        if length > 0.0 and length >= remaining:
            ratio = remaining / length
            return (
                start[0] + ratio * (end[0] - start[0]),
                start[1] + ratio * (end[1] - start[1]),
            )
        remaining -= length
    return points[-1]


def gate_path(gate, position, approach_distance=4.0, entry_extension=2.0):
    """Polyline from the robot to a gate's center that arrives square to the gate.

    Normally robot -> entry -> pre-approach -> center, where the entry point lies
    `entry_extension` before the pre-approach point on the gate's own center line. Coming from the
    side, the corner at the entry gets rounded and the robot reaches the pre-approach point already
    heading along the gate. When the robot is already on the line (before the center but past the
    entry or the pre-approach point) the earlier points are skipped so it never turns back.
    """
    center = gate_center(gate)
    direction = gate["direction"]
    pre_approach = gate_pre_approach(gate, approach_distance)
    entry = gate_pre_approach(gate, approach_distance + entry_extension)
    along = (position[0] - center[0]) * direction[0] + (position[1] - center[1]) * direction[1]
    if along >= -approach_distance - 0.3:
        return [position, center]
    if along >= -approach_distance - entry_extension:
        return [position, pre_approach, center]
    return [position, entry, pre_approach, center]


def gate_guidance(
    gate, position, heading, approach_distance=4.0, entry_extension=2.0, lookahead=1.8
):
    """(heading error, distance to the carrot) toward a gate along a smooth path.

    Used for search when no pair is in view. Positive error = carrot to the left.
    """
    path = gate_path(gate, position, approach_distance, entry_extension)
    carrot = polyline_carrot(path, lookahead)
    bearing = math.atan2(carrot[1] - position[1], carrot[0] - position[0])
    error = math.atan2(math.sin(bearing - heading), math.cos(bearing - heading))
    return error, math.dist(position, carrot)


def fresh_colors(measurement_time, now, stale_after):
    return measurement_time is None or now - measurement_time <= stale_after


def pair_lateral_width(pair):
    """Distance between the two balls across the camera axis, in meters."""
    red_right = pair["red_range"] * math.tan(pair["red_bearing"])
    green_right = pair["green_range"] * math.tan(pair["green_bearing"])
    return abs(green_right - red_right)


def pair_is_ordered(pair, left_color="red"):
    """The `left_color` ball must be left of the other one; an inverted pair is never driven through."""
    if left_color == "red":
        return pair["red_bearing"] < pair["green_bearing"]
    return pair["green_bearing"] < pair["red_bearing"]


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
        exit_clearance=-0.1,
        pass_clearance=0.5,
        reacquire_tolerance=0.8,
        dropout_grace=0.8,
        coast_speed_scale=0.8,
        search_speed=0.3,
        search_turn_speed=0.7,
        search_sweeps=(0.8, 1.75),
        search_step=1.5,
        search_turn_direction=1.0,
        track_continuity_bearing=0.3,
        track_continuity_range=0.8,
        min_pair_width=0.9,
        max_pair_width=3.2,
        left_color="red",
        unmatched_turn_range=3.0,
    ):
        self.left_color = left_color
        self.unmatched_turn_range = unmatched_turn_range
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
        self.pass_clearance = pass_clearance
        self.reacquire_tolerance = reacquire_tolerance
        self.dropout_grace = dropout_grace
        self.coast_speed_scale = coast_speed_scale
        self.search_speed = search_speed
        self.search_turn_speed = search_turn_speed
        self.search_sweeps = tuple(search_sweeps)
        self.search_step = search_step
        self.search_turn_direction = 1.0 if search_turn_direction >= 0.0 else -1.0
        self.track_continuity_bearing = track_continuity_bearing
        self.track_continuity_range = track_continuity_range
        self.min_pair_width = min_pair_width
        self.max_pair_width = max_pair_width
        self.reset()

    def reset(self):
        self.mode = FollowMode.SEARCH
        self.last_time = None
        self.last_measurement_time = None
        self.tracked_pair = None
        self.error = 0.0
        self.filtered_error = None
        self.last_range = None
        self.last_angular = 0.0
        self.ever_tracked = False
        self.lost_travel = 0.0
        self.lost_time = 0.0
        self.coast_distance = 0.0
        self.coast_end = 0.0
        self.search_turn = 0.0
        self.search_direction = self.search_turn_direction
        self.search_sweeping = False
        self.search_phase = 0
        self.search_stage = 0
        self.search_advance = 0.0
        self.search_origin_heading = None
        self.heading = None
        self.unmatched_color = None
        self.unmatched_range = None
        self.guide = None

    def select_pair(self, pairs):
        # Gates are 1.8 m wide: a ghost ball next to a real one (zero width) or two unrelated
        # balls (very wide) is not a gate.
        ordered = [
            pair
            for pair in pairs
            if pair_is_ordered(pair, self.left_color)
            and self.min_pair_width <= pair_lateral_width(pair) <= self.max_pair_width
        ]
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

    def update(
        self, now, pairs, measurement_time=None, heading=None, unmatched_color=None, guide=None,
        unmatched_range=None,
    ):
        dt = 0.0 if self.last_time is None else clamp(now - self.last_time, 0.0, 0.2)
        self.last_time = now
        self.heading = heading
        self.unmatched_color = (
            unmatched_color
            if fresh_colors(measurement_time, now, self.stale_after)
            else None
        )
        self.guide = guide
        self.unmatched_range = unmatched_range

        fresh = measurement_time is None or now - measurement_time <= self.stale_after
        pair = self.select_pair(pairs) if fresh else None
        if pair is not None and self._is_next_gate_while_passing(pair):
            pair = None
        new_measurement = measurement_time is None or (
            measurement_time != self.last_measurement_time
        )
        if fresh and measurement_time is not None:
            self.last_measurement_time = measurement_time

        if pair is not None:
            return self._track(pair, new_measurement, dt)
        return self._lost(dt)

    def _is_next_gate_while_passing(self, pair):
        """While driving through a gate, a farther pair is the next gate, not the one being passed.

        Both balls leave the FOV ~1.5 m before the gate, exactly when the next gate (1-2 m
        behind it) becomes visible. Steering to it early cuts the corner of the current gate.
        """
        if self.last_range is None:
            return False
        if self.mode == FollowMode.TRACK:
            if self.last_range > self.pass_range:
                return False
            remaining = self.last_range
        elif (
            self.mode == FollowMode.COAST
            and self.coast_distance > 0.0
            and self.lost_travel < self.coast_distance
        ):
            remaining = max(self.last_range - self.lost_travel, 0.0)
        else:
            return False
        return pair["range"] > remaining + self.reacquire_tolerance

    def _track(self, pair, new_measurement, dt):
        self.mode = FollowMode.TRACK
        self.ever_tracked = True
        self.tracked_pair = pair
        self.lost_travel = 0.0
        self.lost_time = 0.0
        self.search_turn = 0.0
        self.search_sweeping = True
        self.search_phase = 0
        self.search_stage = 0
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
        _, mid_forward = pair_midpoint(pair)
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
        self.last_angular = angular
        return self.cruise_speed * scale, angular

    def _lost(self, dt):
        previous_mode = self.mode
        if previous_mode == FollowMode.TRACK:
            passing = self.last_range is not None and self.last_range <= self.pass_range
            self.coast_distance = (
                max(self.last_range + self.exit_clearance, 0.0) if passing else 0.0
            )
            self.coast_end = self.last_range + self.pass_clearance if passing else 0.0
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
                # Straight through the gate; farther pairs are accepted once past coast_distance,
                # but keep going until the gate plane is really behind the robot.
                finished = self.lost_travel >= self.coast_end
                angular = 0.0
            else:
                # Detection dropout far from the gate: keep steering the way we were, fading out.
                finished = self.lost_time >= self.dropout_grace
                angular = self.last_angular * (1.0 - self.lost_time / self.dropout_grace)
            if not finished:
                return speed, angular
            self.mode = FollowMode.SEARCH
            self.search_turn = 0.0
            self.search_phase = 0
            self.search_stage = 0
            self.search_advance = 0.0
            self.search_origin_heading = None
            self.search_sweeping = self.ever_tracked
            self.search_direction = self.search_turn_direction

        return self._search(dt)

    def _search(self, dt):
        # The nearest ball has no partner in view: the gate center lies toward the missing ball,
        # so turn in place that way (the left-color ball alone -> the missing one is on the right,
        # the right-color ball alone -> it is on the left). Never creep forward blindly toward a
        # ball already in view.
        # With a route hint (the next gate is known) a lone ball farther than unmatched_turn_range is no
        # reason to stop: it is usually the near ball of the next gate seen from far away, and turning on
        # the spot for it only makes the robot pivot left and right until the pair shows up.
        pivot_for_unmatched = self.unmatched_color is not None and not (
            self.guide is not None
            and self.unmatched_range is not None
            and self.unmatched_range > self.unmatched_turn_range
        )
        if pivot_for_unmatched:
            turn = (
                -self.search_turn_speed
                if self.unmatched_color == self.left_color
                else self.search_turn_speed
            )
            return 0.0, turn

        if self.guide is not None:
            # Opt-in route hint: follow the smooth path toward the next gate until its pair is in
            # view. Slow down and arc in the turns; only a target behind the robot is a pivot.
            error, distance = self.guide
            if abs(error) > 1.5:
                return 0.0, clamp(1.2 * error, -self.search_turn_speed, self.search_turn_speed)
            speed = self.cruise_speed * 0.8 * clamp(1.0 - abs(error) / 1.6, 0.35, 1.0)
            return speed, clamp(1.6 * error, -self.search_turn_speed, self.search_turn_speed)

        if self.search_sweeping:
            target = self.search_direction * self.search_sweeps[self.search_stage] * (
                (1.0, -1.0, 0.0)[self.search_phase]
            )
            if self.heading is not None:
                if self.search_origin_heading is None:
                    self.search_origin_heading = self.heading
                self.search_turn = math.atan2(
                    math.sin(self.heading - self.search_origin_heading),
                    math.cos(self.heading - self.search_origin_heading),
                )
            remaining = target - self.search_turn
            if abs(remaining) <= 0.05:
                self.search_phase += 1
                if self.search_phase >= 3:
                    self.search_phase = 0
                    if self.search_stage + 1 < len(self.search_sweeps):
                        # Nothing found: repeat the sweep, wider this time (back at the center).
                        self.search_stage += 1
                    else:
                        self.search_sweeping = False
                        self.search_stage = 0
                        self.search_advance = 0.0
                return 0.0, 0.0
            angular = math.copysign(self.search_turn_speed, remaining)
            if self.heading is None:
                self.search_turn += angular * dt
            return 0.0, angular

        self.search_advance += self.search_speed * dt
        if self.search_advance >= self.search_step:
            self.search_sweeping = True
            self.search_phase = 0
            self.search_stage = 0
            self.search_turn = 0.0
            self.search_origin_heading = None
        return self.search_speed, 0.0

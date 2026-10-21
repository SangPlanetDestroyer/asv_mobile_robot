#!/usr/bin/env python3
"""After the last gate: photograph the blue and green boxes, then dock at the blue balls.

The coordinates come from the field world and the picture images/gambar_lapangan.png. The robot
drives to a viewpoint near each box with its pose estimate, faces the box, and then refines the
aim with vision (the box blob) before taking the photo. Docking ends with a straight vision run
at the three blue balls beside the dock.
"""

import math

# Order along the track: the blue box comes first, then the green box (see the picture). The
# path follows the red line drawn on the stream screenshot: down the west side, under the blue
# box (photo facing north), then above the green box (photo facing south), then along the bottom.
IMAGING_TARGETS = (
    {
        "id": "G11",
        "label": "underwater_blue",
        "color": "blue",
        "box": (-24.85, -8.78),
        "waypoints": ((-27.50, -7.50), (-26.80, -10.40), (-24.85, -11.00)),
    },
    {
        "id": "G12",
        "label": "surface_green",
        "color": "green",
        "box": (-22.05, -12.08),
        "waypoints": ((-22.05, -10.00),),
    },
)

DOCK = {
    "id": "G13",
    # Entry point on the dock line, 4 m before the balls, facing the dock (east).
    "waypoints": ((-9.50, -12.75),),
    "heading": 0.0,
    "line_y": -12.75,  # the middle ball
    "balls": ((-5.34, -11.95), (-5.34, -12.75), (-5.34, -13.70)),
    "ball_radius": 0.30,
    # The robot stops this far (m) in front of the balls: from the widest point of the ball to
    # the front of the robot (the camera is at the front). The balls are spheres centered 0.31 m
    # up, so touching them at robot height happens at base_link x of about -5.57.
    "stop_gap": 0.20,
    "front_offset": 0.08,  # base_link origin to the front of the robot
}


def mission_points():
    """G11-G13 as checkpoints, in the order the robot visits them.

    G11 and G12 are the stop-and-turn points in front of the blue and green box: the robot stops
    there, turns to face the box and photographs it. G13 is the final position, pushed into the
    middle blue ball at the dock.
    """
    points = []
    for target in IMAGING_TARGETS:
        stop = target["waypoints"][-1]
        points.append(
            {
                "id": target["id"],
                "kind": "stop_and_turn",
                "label": target["label"],
                "position": stop,
                "heading": math.atan2(target["box"][1] - stop[1], target["box"][0] - stop[0]),
            }
        )
    points.append(
        {
            "id": DOCK["id"],
            "kind": "final",
            "label": "dock",
            "position": (dock_stop_x(), DOCK["line_y"]),
            "heading": DOCK["heading"],
        }
    )
    return points


def dock_stop_x(stop_gap=None):
    """base_link x of G13: `stop_gap` meters before the widest point of the middle ball."""
    gap = DOCK["stop_gap"] if stop_gap is None else stop_gap
    ball_x = DOCK["balls"][1][0]
    return ball_x - DOCK["ball_radius"] - DOCK["front_offset"] - gap


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))


def bearing_to(position, point):
    """World heading from position to point."""
    return math.atan2(point[1] - position[1], point[0] - position[0])


def face_command(heading_error, gain=1.5, max_turn=0.6, tolerance=0.08):
    """(angular, done) for turning in place; positive error = target to the left."""
    if abs(heading_error) <= tolerance:
        return 0.0, True
    return clamp(gain * heading_error, -max_turn, max_turn), False


def box_centering_command(box, gain=1.4, max_turn=0.5, tolerance=0.04):
    """(angular, centered) that puts the box blob on the camera axis (bearing positive = right)."""
    bearing = box["bearing_rad"]
    if abs(bearing) <= tolerance:
        return 0.0, True
    return clamp(-gain * bearing, -max_turn, max_turn), False


def pick_box(boxes, minimum_width_px=60):
    """The biggest box blob that is wide enough to be the box rather than a sliver."""
    for box in boxes or []:
        if box.get("width_px", 0) >= minimum_width_px:
            return box
    return None


def docking_aim(blue_balls, window=1.0, minimum_balls=3):
    """(bearing, nearest_range) toward the middle of the blue ball cluster, or None.

    Averages the bearings of the balls within `window` meters of the nearest one. Only trusted
    when the whole cluster is seen: with one or two of the three balls the mean is biased toward
    the visible ones and the robot swings toward the edge of the cluster.
    """
    if not blue_balls:
        return None
    nearest = min(ball["estimated_range_m"] for ball in blue_balls)
    cluster = [ball for ball in blue_balls if ball["estimated_range_m"] <= nearest + window]
    if len(cluster) < minimum_balls:
        return None
    bearing = sum(ball["bearing_rad"] for ball in cluster) / len(cluster)
    return bearing, nearest


def dock_line_command(y, heading, line_y, look_ahead=1.5, gain=1.6, max_turn=0.5):
    """Angular command that holds the robot on the dock line using the pose estimate."""
    error = wrap(math.atan2(line_y - y, look_ahead) - heading)
    return clamp(gain * error, -max_turn, max_turn)


class StallDetector:
    """True when the robot is commanded forward but its position has not advanced."""

    def __init__(self, window=1.5, movement=0.03):
        self.window = window
        self.movement = movement
        self.reference = None

    def reset(self):
        self.reference = None

    def update(self, now, position, commanded_forward):
        if not commanded_forward or self.reference is None:
            self.reference = (now, position)
            return False
        reference_time, reference_position = self.reference
        if math.dist(position, reference_position) > self.movement:
            self.reference = (now, position)
            return False
        return now - reference_time >= self.window


def docking_command(bearing, cruise=0.30, gain=1.6, max_turn=0.5):
    """(linear, angular) for the straight run at the balls (bearing positive = right)."""
    return cruise, clamp(-gain * bearing, -max_turn, max_turn)

#!/usr/bin/env python3
"""After the last gate: photograph the blue and green boxes, then dock at the blue balls.

The coordinates come from the field world and the picture images/gambar_lapangan.png. The robot
drives to a viewpoint near each box with its pose estimate, faces the box, and then refines the
aim with vision (the box blob) before taking the photo. Docking ends with a straight vision run
at the three blue balls beside the dock.
"""

import math

# Order along the track: the blue box comes first, then the green box (see the picture).
IMAGING_TARGETS = (
    {
        "label": "underwater_blue",
        "color": "blue",
        "box": (-24.85, -8.78),
        "waypoints": ((-24.85, -6.40),),
    },
    {
        "label": "surface_green",
        "color": "green",
        "box": (-22.05, -12.08),
        "waypoints": ((-22.05, -7.60), (-22.05, -9.60)),
    },
)

DOCK = {
    # Entry point on the dock line, 4 m before the balls, facing the dock (east).
    "waypoints": ((-9.50, -12.75),),
    "heading": 0.0,
    "balls": ((-5.34, -11.95), (-5.34, -12.75), (-5.34, -13.70)),
    "ball_radius": 0.30,
}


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


def docking_aim(blue_balls, window=1.0):
    """(bearing, nearest_range) toward the blue ball cluster, or None.

    Averages the bearings of the balls within `window` meters of the nearest one so the robot
    aims at the middle of the three balls instead of at whichever it sees first.
    """
    if not blue_balls:
        return None
    nearest = min(ball["estimated_range_m"] for ball in blue_balls)
    cluster = [ball for ball in blue_balls if ball["estimated_range_m"] <= nearest + window]
    bearing = sum(ball["bearing_rad"] for ball in cluster) / len(cluster)
    return bearing, nearest


def docking_command(bearing, cruise=0.30, gain=1.6, max_turn=0.5):
    """(linear, angular) for the straight run at the balls (bearing positive = right)."""
    return cruise, clamp(-gain * bearing, -max_turn, max_turn)


def docking_coast_distance(last_range, ball_radius=0.30, margin=0.03):
    """How far to keep driving after the balls are too close to detect, to touch them."""
    return max(last_range - ball_radius + margin, 0.0)

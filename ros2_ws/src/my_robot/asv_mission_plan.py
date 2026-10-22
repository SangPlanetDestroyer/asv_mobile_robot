#!/usr/bin/env python3
"""After the last gate: photograph the blue and green boxes, then dock at the blue balls.

The coordinates come from the field world and the picture images/gambar_lapangan.png. The robot
drives to a viewpoint near each box with its pose estimate, faces the box, and then refines the
aim with vision (the box blob) before taking the photo. Docking ends with a straight vision run
at the three blue balls beside the dock.
"""

import math

from asv_gate_checkpoint import DOCK_GATE
from asv_pair_follower import gate_center, gate_pre_approach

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

DOCK_APPROACH_DISTANCE = 4.0  # same pre-approach distance as the route guidance between gates

def build_dock(gate, balls):
    """The dock (G13) for one field: the gate-form waypoint plus the geometry of the final run."""
    center = gate_center(gate)
    return {
        "id": gate["id"],
        "gate": gate,
        "center": center,
        # Entry point on the dock line, before the gate center along its direction, facing the dock.
        "entry": gate_pre_approach(gate, DOCK_APPROACH_DISTANCE),
        "heading": math.atan2(gate["direction"][1], gate["direction"][0]),
        "line_y": center[1],
        "balls": balls,
        "ball_radius": 0.30,
        # The robot stops this far (m) in front of the balls: from the widest point of the ball to
        # the front of the robot (the camera is at the front). The balls are spheres centered 0.31 m
        # up, so touching them at robot height happens at base_link x of about -5.57.
        "stop_gap": 0.20,
        "front_offset": 0.08,  # base_link origin to the front of the robot
        # Vision steers the run only while the whole cluster is inside the field of view: at 2.5 m
        # the outer edges are at +-25 deg of the 30 deg half FOV. Closer, the outer balls are cut by
        # the image border, Hough centers them too far inward and the mean bearing is biased.
        "vision_min_range": 2.5,
    }


# G13 is a gate-form waypoint (DOCK_GATE: pair + direction), like G01-G10.
DOCK = build_dock(DOCK_GATE, ((-5.34, -11.95), (-5.34, -12.75), (-5.34, -13.70)))


# Boxes on the left field (center x, y, size x, y, z), from the world file, for the RViz markers.
COURSE_BOXES = (
    {"name": "box_blue", "color": "blue", "center": (-24.85, -8.78), "size": (1.55, 0.80, 0.60)},
    {"name": "box_green", "color": "green", "center": (-22.05, -12.08), "size": (1.35, 0.75, 0.60)},
    {"name": "dock", "color": "brown", "center": (-4.47, -12.82), "size": (1.35, 2.40, 0.60)},
)


def yaw_to_quaternion(yaw):
    """(x, y, z, w) of a rotation about the vertical axis."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


PHOTO_TOPIC_PREFIX = "/asv/imaging"


def photo_topic(label):
    """ROS topic carrying the annotated photo of an imaging target (sensor_msgs/Image)."""
    return f"{PHOTO_TOPIC_PREFIX}/{label}"


def photo_info_topic(label):
    """ROS topic with the JSON record of that photo (std_msgs/String), latched like the photo."""
    return f"{photo_topic(label)}/info"


def mission_points(targets=IMAGING_TARGETS):
    """G11 and G12: the stop-and-turn points in front of the blue and green box.

    The robot stops there, turns to face the box and photographs it, so they are not gates
    with a left and right ball. G13 (the dock) is a gate-form waypoint, see DOCK_GATE.
    """
    points = []
    for target in targets:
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
    return points


def dock_stop_point(stop_gap=None, dock=DOCK):
    """base_link (x, y) of the G13 stop: `stop_gap` meters before the widest point of the balls."""
    gap = dock["stop_gap"] if stop_gap is None else stop_gap
    back = dock["ball_radius"] + dock["front_offset"] + gap
    direction = dock["gate"]["direction"]
    return dock["center"][0] - direction[0] * back, dock["center"][1] - direction[1] * back


def dock_stop_x(stop_gap=None, dock=DOCK):
    """base_link x of the G13 stop."""
    return dock_stop_point(stop_gap, dock)[0]


def dock_progress(position, dock, stop_gap=None):
    """Meters the robot is past the G13 stop along the dock direction (negative = still short)."""
    stop = dock_stop_point(stop_gap, dock)
    direction = dock["gate"]["direction"]
    return (position[0] - stop[0]) * direction[0] + (position[1] - stop[1]) * direction[1]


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


def dock_line_command(y, heading, line_y, look_ahead=1.5, gain=1.6, max_turn=0.5, direction_heading=0.0):
    """Angular command that holds the robot on the dock line using the pose estimate.

    The line is horizontal; `direction_heading` is 0 for a dock approached toward +x and pi for
    one approached toward -x.
    """
    side = 1.0 if math.cos(direction_heading) >= 0.0 else -1.0
    error = wrap(direction_heading + side * math.atan2(line_y - y, look_ahead) - heading)
    return clamp(gain * error, -max_turn, max_turn)


def heading_hold_command(reference, heading, gain=1.6, max_turn=0.5):
    """Angular command that keeps the heading at `reference` (world yaw)."""
    return clamp(gain * wrap(reference - heading), -max_turn, max_turn)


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

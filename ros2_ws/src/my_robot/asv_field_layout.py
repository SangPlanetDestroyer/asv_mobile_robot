#!/usr/bin/env python3
"""The two fields of the arena (images/gambar_lapangan.png) as tables the controller can pick from.

The world holds both: the left field (x < 0) and its mirror image (x > 0). The right field is
not an exact mirror (balls and boxes differ by 0.1-0.3 m) and the colors keep their meaning along
the course: on the left field red is on the robot's left, on the right field it is on its right.
All coordinates below are read from the world file, in the world frame.
"""

from asv_gate_checkpoint import DOCK_GATE, LEFT_LANE_GATES
from asv_mission_plan import (
    COURSE_BOXES,
    DOCK,
    IMAGING_TARGETS,
    build_dock,
    dock_stop_point,
    mission_points,
)

RIGHT_LANE_GATES = (
    {"id": "G01", "red": (5.47, -5.32), "green": (3.66, -5.39), "direction": (0.0, 1.0)},
    {"id": "G02", "red": (6.48, -2.04), "green": (4.66, -2.11), "direction": (0.0, 1.0)},
    {"id": "G03", "red": (5.20, 0.97), "green": (3.46, 0.64), "direction": (0.0, 1.0)},
    {"id": "G04", "red": (11.78, 7.13), "green": (11.71, 8.87), "direction": (1.0, 0.0)},
    {"id": "G05", "red": (13.52, 7.13), "green": (13.52, 8.87), "direction": (1.0, 0.0)},
    {"id": "G06", "red": (15.47, 7.06), "green": (15.40, 8.87), "direction": (1.0, 0.0)},
    {"id": "G07", "red": (17.28, 7.06), "green": (17.21, 8.87), "direction": (1.0, 0.0)},
    {"id": "G08", "red": (24.40, 3.05), "green": (26.14, 3.31), "direction": (0.0, -1.0)},
    {"id": "G09", "red": (25.87, -0.10), "green": (27.68, -0.03), "direction": (0.0, -1.0)},
    {"id": "G10", "red": (26.07, -2.98), "green": (27.82, -3.31), "direction": (0.0, -1.0)},
)

# The dock is approached toward -x. As on the other gates "red" is the slot on the robot's side
# of that color (here the right), "green" the left; the three balls are blue either way.
RIGHT_DOCK_GATE = {
    "id": "G13",
    "red": (5.20, -11.95),
    "green": (5.20, -13.70),
    "direction": (-1.0, 0.0),
}

RIGHT_IMAGING_TARGETS = (
    {
        "id": "G11",
        "label": "underwater_blue",
        "color": "blue",
        "box": (24.85, -8.78),
        "waypoints": ((27.50, -7.50), (26.80, -10.40), (24.85, -11.00)),
    },
    {
        "id": "G12",
        "label": "surface_green",
        "color": "green",
        "box": (22.05, -12.08),
        "waypoints": ((22.05, -10.00),),
    },
)

RIGHT_COURSE_BOXES = (
    {"name": "box_blue", "color": "blue", "center": (24.85, -8.78), "size": (1.55, 0.80, 0.60)},
    {"name": "box_green", "color": "green", "center": (22.05, -12.08), "size": (1.35, 0.75, 0.60)},
    {"name": "dock", "color": "brown", "center": (4.29, -12.82), "size": (1.35, 2.40, 0.60)},
)

RIGHT_DOCK = build_dock(RIGHT_DOCK_GATE, ((5.20, -11.95), (5.20, -12.75), (5.20, -13.70)))


def _field(name, side, left_color, gates, dock_gate, dock, imaging_targets, boxes, spawn):
    return {
        "name": name,
        "side": side,
        # Color of the ball on the robot's left as it drives a gate (the other one is on the right).
        "left_color": left_color,
        "gates": gates,
        "dock_gate": dock_gate,
        "dock": dock,
        "imaging_targets": imaging_targets,
        "boxes": boxes,
        "spawn": spawn,
    }


FIELDS = {
    "left": _field(
        "left", "left", "red", LEFT_LANE_GATES, DOCK_GATE, DOCK, IMAGING_TARGETS, COURSE_BOXES,
        (-4.47, -11.0, 1.5708),
    ),
    "right": _field(
        "right", "right", "green", RIGHT_LANE_GATES, RIGHT_DOCK_GATE, RIGHT_DOCK,
        RIGHT_IMAGING_TARGETS, RIGHT_COURSE_BOXES, (4.47, -11.0, 1.5708),
    ),
}


def get_field(name):
    try:
        return FIELDS[str(name).lower()]
    except KeyError:
        raise ValueError(f"unknown field {name!r}, use one of {sorted(FIELDS)}") from None


def field_mission_points(field):
    return mission_points(field["imaging_targets"])


def field_dock_stop(field, stop_gap=None):
    return dock_stop_point(stop_gap, field["dock"])

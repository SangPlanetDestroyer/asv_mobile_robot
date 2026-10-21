#!/usr/bin/env python3
"""The course as drawable shapes for RViz (field frame, meters).

Pure data (no ROS) so it can be tested: asv_rviz_publisher turns each spec into a Marker.
Everything comes from the same tables the controller uses (the field layout: gates, dock, the
mission plan), so what RViz shows is where the robot believes the gates, boxes and dock are.
"""

import math

from asv_field_layout import field_dock_stop, field_mission_points, get_field

RED = (0.90, 0.10, 0.08, 1.0)
GREEN = (0.10, 0.80, 0.20, 1.0)
BLUE = (0.05, 0.25, 0.95, 1.0)
BROWN = (0.45, 0.28, 0.12, 1.0)
DARK = (0.12, 0.12, 0.14, 1.0)  # labels and arrows: readable on RViz's light background
MAGENTA = (1.0, 0.2, 0.9, 1.0)
YELLOW = (1.0, 0.9, 0.1, 1.0)
BOX_COLORS = {"blue": BLUE, "green": GREEN, "brown": BROWN}
BALL_RADIUS = 0.35
BALL_Z = 0.36


def _sphere(ns, number, xy, radius, color, z):
    return {
        "ns": ns, "id": number, "type": "sphere", "position": (xy[0], xy[1], z),
        "scale": (2 * radius, 2 * radius, 2 * radius), "color": color,
    }


def _arrow(ns, number, xy, heading, length, color, z=0.05):
    end = (xy[0] + length * math.cos(heading), xy[1] + length * math.sin(heading), z)
    return {
        "ns": ns, "id": number, "type": "arrow", "points": ((xy[0], xy[1], z), end),
        "scale": (0.08, 0.2, 0.2), "color": color,
    }


def _text(ns, number, xy, text, z=1.1, color=DARK, size=0.6):
    return {
        "ns": ns, "id": number, "type": "text", "position": (xy[0], xy[1], z),
        "scale": (0.0, 0.0, size), "color": color, "text": text,
    }


def _gate_specs(gate, number, ball_colors, radius=BALL_RADIUS):
    center = ((gate["red"][0] + gate["green"][0]) / 2.0, (gate["red"][1] + gate["green"][1]) / 2.0)
    heading = math.atan2(gate["direction"][1], gate["direction"][0])
    return [
        _sphere("gate_balls", number * 10 + 1, gate["red"], radius, ball_colors[0], BALL_Z),
        _sphere("gate_balls", number * 10 + 2, gate["green"], radius, ball_colors[1], BALL_Z),
        _sphere("gate_centers", number, center, 0.12, MAGENTA, 0.12),
        _arrow("gate_directions", number, center, heading, 1.0, DARK),
        _text("gate_labels", number, center, gate["id"]),
    ]


def course_marker_specs(field="left"):
    field = get_field(field) if isinstance(field, str) else field
    dock = field["dock"]
    specs = []
    for number, gate in enumerate(field["gates"], start=1):
        specs += _gate_specs(gate, number, (RED, GREEN))

    for index, point in enumerate(field_mission_points(field)):
        number = 20 + index
        heading = point["heading"]
        specs += [
            {
                "ns": "photo_stops", "id": number, "type": "cylinder",
                "position": (point["position"][0], point["position"][1], 0.03),
                "scale": (0.5, 0.5, 0.06), "color": YELLOW,
            },
            _arrow("photo_stops", number + 10, point["position"], heading, 0.9, YELLOW),
            _text("photo_stops", number + 20, point["position"], f"{point['id']} foto {point['label']}"),
        ]

    specs += _gate_specs(field["dock_gate"], 13, (BLUE, BLUE))
    specs.append(_sphere("dock_balls", 1, dock["balls"][1], dock["ball_radius"], BLUE, 0.31))
    stop = field_dock_stop(field)
    specs += [
        {
            "ns": "dock_stop", "id": 1, "type": "cylinder", "position": (stop[0], stop[1], 0.03),
            "scale": (0.3, 0.3, 0.06), "color": MAGENTA,
        },
        _text("dock_stop", 2, stop, "G13 berhenti", z=0.7),
    ]

    for number, box in enumerate(field["boxes"]):
        specs.append(
            {
                "ns": "boxes", "id": number, "type": "cube",
                "position": (box["center"][0], box["center"][1], box["size"][2] / 2.0),
                "scale": box["size"], "color": BOX_COLORS[box["color"]],
            }
        )
    return specs

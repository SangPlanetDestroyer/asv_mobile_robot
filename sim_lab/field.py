"""World geometry for the lab, read from the Gazebo world file (single source of truth)."""

import math
import os
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "ros2_ws" / "src" / "my_robot"))
WORLD_FILE = REPO / "worlds" / "asv_field.world"

BALL_RADIUS = 0.35
ROBOT_RADIUS = 0.09
GATE_IDS = [f"G{i:02d}" for i in range(1, 11)]

# Which field the run is on: "left" (x < 0) or "right" (its mirror image, x > 0). ASV_FIELD sets it
# for a run, set_side() switches it when analyzing a recorded one.
SIDE = os.environ.get("ASV_FIELD", "left")

# Overhead camera, must match the top_camera model in the world file (the launch file moves it over
# the right field).
TOP_CAMERA = {"x": -15.0 if SIDE == "left" else 15.0, "y": 0.0, "z": 22.0, "fov": 1.2, "width": 1000, "height": 1000}


def set_side(side):
    global SIDE
    SIDE = side
    TOP_CAMERA["x"] = -15.0 if side == "left" else 15.0


def layout():
    from asv_field_layout import get_field

    return get_field(SIDE)


def box_name(kind):
    """World name of the blue ("outer") or green ("inner") box of the current field."""
    return f"box_{kind}_{SIDE}_{'outer' if kind == 'blue' else 'inner'}"

_BALL = re.compile(
    r'<visual name="ball_[a-z_0-9]+"><pose>([-\d.]+) ([-\d.]+) ([-\d.]+)[^<]*</pose>'
    r"<geometry><sphere>.*?<diffuse>([-\d.]+) ([-\d.]+) ([-\d.]+)"
)


def load_balls(world_file=WORLD_FILE, side=None):
    """Red/green sphere positions on one side of the field, classified by material color."""
    side = side or SIDE
    balls = {"red": [], "green": []}
    for x, y, _z, r, g, b in _BALL.findall(Path(world_file).read_text()):
        x, y, r, g, b = float(x), float(y), float(r), float(g), float(b)
        if (x < 0.0) != (side == "left"):
            continue
        if r > 0.6 and g < 0.3:
            balls["red"].append((x, y))
        elif g > 0.6 and r < 0.3:
            balls["green"].append((x, y))
    return balls


def load_gates(world_file=WORLD_FILE, side=None):
    """Pair every red ball with its nearest green ball and order them along the course.

    Order follows the reference course (dock -> G01 ... G10): the nearest gate to the
    previous one, starting from the gate closest to the dock.
    """
    side = side or SIDE
    balls = load_balls(world_file, side)
    greens = list(balls["green"])
    gates = []
    for red in balls["red"]:
        green = min(greens, key=lambda g: math.dist(g, red))
        greens.remove(green)
        center = ((red[0] + green[0]) / 2.0, (red[1] + green[1]) / 2.0)
        gates.append({"red": red, "green": green, "center": center})
    position = layout()["spawn"][:2]
    ordered = []
    while gates:
        nearest = min(gates, key=lambda g: math.dist(g["center"], position))
        gates.remove(nearest)
        ordered.append(nearest)
        position = nearest["center"]
    for index, gate in enumerate(ordered):
        gate["id"] = GATE_IDS[index] if index < len(GATE_IDS) else f"G{index + 1:02d}"
    return ordered


def top_camera_pixel(x, y, z=0.2, camera=TOP_CAMERA):
    """World (x, y, z) -> pixel in the overhead image (right = +x, up = +y)."""
    focal = camera["width"] / (2.0 * math.tan(camera["fov"] / 2.0))
    depth = camera["z"] - z
    u = camera["width"] / 2.0 + focal * (x - camera["x"]) / depth
    v = camera["height"] / 2.0 - focal * (y - camera["y"]) / depth
    return u, v


_BOX = re.compile(
    r'<visual name="(box_[a-z_]+)">\s*<pose>([-\d.]+) ([-\d.]+) ([-\d.]+)[^<]*</pose>\s*'
    r"<geometry><box><size>([-\d.]+) ([-\d.]+) ([-\d.]+)</size>"
)


def load_boxes(world_file=WORLD_FILE):
    """Box footprints by name: {name: (center_x, center_y, size_x, size_y)}."""
    boxes = {}
    for name, x, y, _z, sx, sy, _sz in _BOX.findall(Path(world_file).read_text()):
        boxes[name] = (float(x), float(y), float(sx), float(sy))
    return boxes


_BLUE_BALL = re.compile(r'<visual name="ball_blue_[a-z]+_box_\d+"><pose>([-\d.]+) ([-\d.]+)')


def load_blue_balls(world_file=WORLD_FILE, side=None):
    side = side or SIDE
    balls = []
    for x, y in _BLUE_BALL.findall(Path(world_file).read_text()):
        if (float(x) < 0.0) == (side == "left"):
            balls.append((float(x), float(y)))
    return balls


def distance_to_rectangle(point, rectangle):
    """Distance from a point to an axis-aligned box footprint (0 when inside)."""
    cx, cy, sx, sy = rectangle
    dx = max(abs(point[0] - cx) - sx / 2.0, 0.0)
    dy = max(abs(point[1] - cy) - sy / 2.0, 0.0)
    return math.hypot(dx, dy)


def dock_gate():
    """G13 in the same form as G01-G10 (id, red, green, direction) plus its center."""
    gate = dict(layout()["dock_gate"])
    gate["center"] = (
        (gate["red"][0] + gate["green"][0]) / 2.0,
        (gate["red"][1] + gate["green"][1]) / 2.0,
    )
    return gate


def gate_offset(point, gate):
    """Offset of a point from the gate center along the red->green line (+ toward green)."""
    dx = gate["green"][0] - gate["red"][0]
    dy = gate["green"][1] - gate["red"][1]
    width = math.hypot(dx, dy)
    u = ((point[0] - gate["red"][0]) * dx + (point[1] - gate["red"][1]) * dy) / (width * width)
    return (u - 0.5) * width


def mission_points():
    """G11 and G12 (stop-and-turn and photo at the blue and green box)."""
    from asv_field_layout import field_mission_points

    return field_mission_points(layout())

"""World geometry for the lab, read from the Gazebo world file (single source of truth)."""

import math
import re
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
WORLD_FILE = REPO / "worlds" / "asv_field.world"

BALL_RADIUS = 0.35
ROBOT_RADIUS = 0.09
GATE_IDS = [f"G{i:02d}" for i in range(1, 11)]

# Overhead camera, must match the top_camera model in the world file.
TOP_CAMERA = {"x": -15.0, "y": 0.0, "z": 22.0, "fov": 1.2, "width": 1000, "height": 1000}

_BALL = re.compile(
    r'<visual name="ball_[a-z_0-9]+"><pose>([-\d.]+) ([-\d.]+) ([-\d.]+)[^<]*</pose>'
    r"<geometry><sphere>.*?<diffuse>([-\d.]+) ([-\d.]+) ([-\d.]+)"
)


def load_balls(world_file=WORLD_FILE, side="left"):
    """Red/green sphere positions on one side of the field, classified by material color."""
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


def load_gates(world_file=WORLD_FILE, side="left"):
    """Pair every red ball with its nearest green ball and order them along the course.

    Order follows the reference course (dock -> G01 ... G10): the nearest gate to the
    previous one, starting from the gate closest to the dock.
    """
    balls = load_balls(world_file, side)
    greens = list(balls["green"])
    gates = []
    for red in balls["red"]:
        green = min(greens, key=lambda g: math.dist(g, red))
        greens.remove(green)
        center = ((red[0] + green[0]) / 2.0, (red[1] + green[1]) / 2.0)
        gates.append({"red": red, "green": green, "center": center})
    position = (-4.47, -11.0)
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

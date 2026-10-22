#!/usr/bin/env python3
"""RViz configuration for a field and a starting view (pure text transform, no ROS).

rviz/asv.rviz is written for the left field with the top-down view. For the right field the
grid and every view move to x=+15; `view` picks which saved view RViz starts in.
"""

import yaml

VIEWS = {
    "top": "Atas (2D)",
    "orbit": "3D miring (seluruh lapangan)",
    "follow": "3D ikut robot",
}
LEFT_CENTER = -15


def _mirror_x(node):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "X" and value == LEFT_CENTER:
                node[key] = -LEFT_CENTER
            else:
                _mirror_x(value)
    elif isinstance(node, list):
        for item in node:
            _mirror_x(item)


def prepare_config(text, field="left", view="top"):
    if view not in VIEWS:
        raise ValueError(f"unknown view {view!r}, use one of {sorted(VIEWS)}")
    config = yaml.safe_load(text)
    manager = config["Visualization Manager"]
    if field == "right":
        _mirror_x(manager)
    views = manager["Views"]
    saved = {item["Name"]: item for item in views.get("Saved") or []}
    if view != "top":
        current = dict(saved[VIEWS[view]])
        current["Name"] = "Current View"
        views["Current"] = current
    return yaml.safe_dump(config, sort_keys=False, default_flow_style=False)

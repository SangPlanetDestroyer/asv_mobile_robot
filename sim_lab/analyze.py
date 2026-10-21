#!/usr/bin/env python3
"""Offline analysis of a recorded run: did the robot pass between every red/green pair?

Usage: analyze.py [--gates G04-G07] [--mission] RUN_DIR [RUN_DIR ...]
--gates limits the required gates to a range (for runs that start in the middle of the course).
--mission also requires the photos of the blue and green boxes and docking at the blue balls.
Writes summary.json and report.md in each run directory; exits non-zero if any check fails.
"""

import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import field  # noqa: E402

MAX_CENTER_OFFSET = 0.30      # m, robot path vs gate midpoint when passing
CONTACT_DISTANCE = field.BALL_RADIUS + field.ROBOT_RADIUS
MAX_STALL_SECONDS = 5.0       # standing still while not deliberately searching
MAX_TRACK_FLIPS_PER_MIN = 20  # angular command sign changes while tracking
MIN_STEP = 1e-4
SHARP_TURN_ANGLE = 1.0        # rad of heading change ...
SHARP_TURN_PATH = 1.0         # ... within this much path length counts as a sharp turn
# steps where turning in place is the point (stop, face the box, photo, line up for the dock)
PIVOT_OK_STEPS = ("G11:face", "G11:center", "G11:capture", "G12:face", "G12:center",
                  "G12:capture", "G13:align")
POINT_RADIUS = 0.6            # m, G11/G12: how close to the stop-and-turn point the photo is taken
DOCK_STOP_BEFORE_PLANE = (0.35, 1.0)  # m, G13: base_link distance before the gate plane at the end
PHOTO_MAX_BEARING = 0.35      # rad, box center vs the camera axis at the moment of the photo
PHOTO_DISTANCE = (1.0, 3.5)   # m, camera to box center
CAMERA_OFFSET = 0.075         # camera is ahead of the base_link origin
DOCK_CLEARANCE = 0.35         # m, robot center to the nearest blue ball center: closer is contact (~0.23-0.30)
BOX_CLEARANCE = field.ROBOT_RADIUS
MISSION_PHOTOS = (
    ("underwater_blue", "blue"),
    ("surface_green", "green"),
)


def load_rows(path):
    rows = []
    with open(path) as handle:
        for raw in csv.DictReader(handle):
            rows.append({
                "t": float(raw["t"]), "x": float(raw["x"]), "y": float(raw["y"]),
                "yaw": float(raw["yaw"]), "v": float(raw["cmd_v"]), "w": float(raw["cmd_w"]),
                "mode": raw["mode"], "state": raw["mission_state"], "event": raw["gate_event"],
                "n_red": int(raw["n_red"]), "n_green": int(raw["n_green"]),
                "step": raw.get("mission_step", ""),
            })
    return rows


def segment_intersection(p1, p2, q1, q2):
    """Return parameter u along q1->q2 if segments p1p2 and q1q2 cross, else None."""
    r = (p2[0] - p1[0], p2[1] - p1[1])
    s = (q2[0] - q1[0], q2[1] - q1[1])
    denominator = r[0] * s[1] - r[1] * s[0]
    if abs(denominator) < 1e-12:
        return None
    qp = (q1[0] - p1[0], q1[1] - p1[1])
    t = (qp[0] * s[1] - qp[1] * s[0]) / denominator
    u = (qp[0] * r[1] - qp[1] * r[0]) / denominator
    if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
        return u
    return None


def gate_passes(rows, gates):
    """First crossing of each gate's red-green segment; also notes wide bypasses."""
    results = []
    for gate in gates:
        red, green = gate["red"], gate["green"]
        crossing = None
        for first, second in zip(rows, rows[1:]):
            u = segment_intersection((first["x"], first["y"]), (second["x"], second["y"]), red, green)
            if u is not None:
                width = math.dist(red, green)
                crossing = {"t": second["t"], "offset": (u - 0.5) * width}
                break
        results.append({"id": gate["id"], "passed": crossing is not None, **(crossing or {})})
    return results


def closest_approach(rows, gates):
    balls = [b for gate in gates for b in (gate["red"], gate["green"])]
    minimum = float("inf")
    contacts = 0
    inside = False
    for row in rows:
        distance = min(math.dist((row["x"], row["y"]), ball) for ball in balls)
        minimum = min(minimum, distance)
        if distance < CONTACT_DISTANCE:
            if not inside:
                contacts += 1
            inside = True
        else:
            inside = False
    return minimum, contacts


def stall_periods(rows):
    """Intervals where the robot barely moves although it is not turning in place to search."""
    periods = []
    start = None
    for first, second in zip(rows, rows[1:]):
        moved = math.dist((first["x"], first["y"]), (second["x"], second["y"]))
        dt = max(second["t"] - first["t"], 1e-3)
        turned = abs(math.atan2(math.sin(second["yaw"] - first["yaw"]), math.cos(second["yaw"] - first["yaw"])))
        standing = moved / dt < 0.02 and turned / dt < 0.05
        if standing and start is None:
            start = first["t"]
        elif not standing and start is not None:
            periods.append((start, first["t"]))
            start = None
    if start is not None:
        periods.append((start, rows[-1]["t"]))
    return [(a, b) for a, b in periods if b - a >= 1.0]


def track_oscillation(rows):
    track = [r for r in rows if r["mode"] == "TRACK"]
    if len(track) < 2:
        return 0.0, 0.0, 0.0
    flips = sum(
        1 for a, b in zip(track, track[1:])
        if abs(a["w"]) > 0.03 and abs(b["w"]) > 0.03 and a["w"] * b["w"] < 0
    )
    minutes = max(len(track) * 0.05 / 60.0, 1e-6)
    rms = math.sqrt(sum(r["w"] ** 2 for r in track) / len(track))
    return flips / minutes, rms, len(track) * 0.05


def mode_times(rows):
    totals = {}
    for first, second in zip(rows, rows[1:]):
        key = first["mode"] or first["state"] or "?"
        totals[key] = totals.get(key, 0.0) + (second["t"] - first["t"])
    return {k: round(v, 1) for k, v in sorted(totals.items())}


def select_gates(gates, spec):
    if not spec:
        return gates
    first, _, last = spec.partition("-")
    ids = [g["id"] for g in gates]
    return gates[ids.index(first): ids.index(last or first) + 1]


def sharp_turns(rows):
    """Places where the heading changes by SHARP_TURN_ANGLE within SHARP_TURN_PATH of path length.

    The photo stops (G11, G12) and the dock line-up turn in place on purpose; those rows are left
    out and the measurement never bridges across them (a jump in heading between the rows before
    and after a stop is not a corner). Returns a list of (t, x, y, turned_rad, path_m).
    """
    chunks, current = [], []
    for row in rows:
        if row.get("step") in PIVOT_OK_STEPS:
            if current:
                chunks.append(current)
            current = []
        else:
            current.append(row)
    if current:
        chunks.append(current)

    found = []
    for steps in chunks:
        start = 0
        while start < len(steps) - 1:
            total_path = 0.0
            turned = 0.0
            end = start
            best = None
            while end < len(steps) - 1 and total_path <= SHARP_TURN_PATH + 0.3:
                a, b = steps[end], steps[end + 1]
                total_path += math.dist((a["x"], a["y"]), (b["x"], b["y"]))
                turned += math.atan2(math.sin(b["yaw"] - a["yaw"]), math.cos(b["yaw"] - a["yaw"]))
                end += 1
                if total_path <= SHARP_TURN_PATH and abs(turned) >= SHARP_TURN_ANGLE:
                    best = (steps[start]["t"], steps[start]["x"], steps[start]["y"], turned, total_path)
                    break
            if best is not None:
                found.append(best)
                start = end  # do not report the same corner twice
            else:
                start += 1
    return found


def load_events(run):
    path = run / "events.jsonl"
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def mission_checks(run, rows):
    """G11/G12 (stop, turn to the box, photo), G13 (final position) and the docking contact."""
    events = load_events(run)
    boxes = field.load_boxes()
    points = {p["id"]: p for p in field.mission_points()}
    checks = {}
    details = {}
    for label, box_kind in MISSION_PHOTOS:
        box_name = field.box_name(box_kind)
        point = next(p for p in points.values() if p["label"] == label)
        event = next((e for e in events if e.get("label") == label), None)
        photo_ok = False
        reached = False
        if event and event.get("gt") and event.get("path"):
            x, y, yaw = event["gt"]
            camera = (x + CAMERA_OFFSET * math.cos(yaw), y + CAMERA_OFFSET * math.sin(yaw))
            center = boxes[box_name][:2]
            distance = math.dist(camera, center)
            to_box = math.atan2(center[1] - camera[1], center[0] - camera[0])
            bearing = math.atan2(math.sin(to_box - yaw), math.cos(to_box - yaw))
            from_point = math.dist((x, y), point["position"])
            photo_ok = (
                bool(event.get("box_visible"))
                and abs(bearing) <= PHOTO_MAX_BEARING
                and PHOTO_DISTANCE[0] <= distance <= PHOTO_DISTANCE[1]
            )
            reached = from_point <= POINT_RADIUS
            details[point["id"]] = {
                "label": label, "t": event["t"], "from_point_m": round(from_point, 2),
                "distance_m": round(distance, 2), "bearing_rad": round(bearing, 3),
                "box_visible": bool(event.get("box_visible")), "path": event["path"],
            }
        else:
            details[point["id"]] = None
        checks[f"reached_{point['id']}_stop_and_turn_(<={POINT_RADIUS}m)"] = reached
        checks[f"photo_{label}"] = photo_ok

    footprints = [boxes[field.box_name("blue")], boxes[field.box_name("green")]]
    closest_box = min(
        field.distance_to_rectangle((r["x"], r["y"]), rect) for r in rows for rect in footprints
    )
    checks[f"no_box_collision_(>={BOX_CLEARANCE}m)"] = closest_box >= BOX_CLEARANCE

    blue_balls = field.load_blue_balls()
    closest_blue = min(math.dist((r["x"], r["y"]), ball) for r in rows for ball in blue_balls)
    checks[f"stopped_short_of_blue_balls_(>={DOCK_CLEARANCE}m)"] = closest_blue >= DOCK_CLEARANCE
    dock = field.dock_gate()
    end = rows[-1]
    direction = dock["direction"]
    before_plane = -((end["x"] - dock["center"][0]) * direction[0] + (end["y"] - dock["center"][1]) * direction[1])
    offset = field.gate_offset((end["x"], end["y"]), dock)
    stopped_short = DOCK_STOP_BEFORE_PLANE[0] <= before_plane <= DOCK_STOP_BEFORE_PLANE[1]
    checks[
        f"G13_stopped_{DOCK_STOP_BEFORE_PLANE[0]}-{DOCK_STOP_BEFORE_PLANE[1]}m_before_the_plane"
    ] = stopped_short
    checks[f"G13_center_offset_<=_{MAX_CENTER_OFFSET}m"] = abs(offset) <= MAX_CENTER_OFFSET
    checks["mission_finished"] = end["state"] == "FINISHED"
    details["G13"] = {
        "t": end["t"], "before_plane_m": round(before_plane, 2), "offset": round(offset, 3),
        "passed": stopped_short and abs(offset) <= MAX_CENTER_OFFSET and end["state"] == "FINISHED",
    }
    details["closest_box_m"] = round(closest_box, 3)
    details["closest_blue_ball_m"] = round(closest_blue, 3)
    return checks, details


def analyze(run_dir, gate_spec=None, mission=False):
    run = Path(run_dir)
    rows = load_rows(run / "trajectory.csv")
    meta = json.loads((run / "meta.json").read_text()) if (run / "meta.json").exists() else {}
    if len(rows) < 2:
        raise SystemExit(f"{run}: trajectory is empty")
    field.set_side(meta.get("field", "left"))
    all_gates = field.load_gates()
    gates = select_gates(all_gates, gate_spec)
    passes = gate_passes(rows, gates)
    closest, contacts = closest_approach(rows, all_gates)
    stalls = [s for s in stall_periods(rows) if s[1] - s[0] >= MAX_STALL_SECONDS]
    flips_per_min, track_rms, track_seconds = track_oscillation(rows)
    path_length = sum(math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a, b in zip(rows, rows[1:]))
    passed = [p for p in passes if p["passed"]]
    in_order = [p["t"] for p in passed] == sorted(p["t"] for p in passed) and all(
        passes[i]["passed"] for i in range(len(passed))
    )
    max_offset = max((abs(p["offset"]) for p in passed), default=None)
    final_state = rows[-1]["state"]
    last_pass_time = max((p["t"] for p in passed), default=None)
    fail_safe_times = [r["t"] for r in rows if r["state"] == "FAIL_SAFE"]
    # A fail-safe (e.g. geofence) after every required gate was passed is not a gate failure.
    fail_safe_before_done = bool(fail_safe_times) and not (
        len(passed) == len(gates) and last_pass_time is not None and fail_safe_times[0] > last_pass_time
    )

    checks = {
        "all_gates_passed": len(passed) == len(gates),
        "gates_in_order": in_order,
        f"center_offset_<=_{MAX_CENTER_OFFSET}m": max_offset is not None and max_offset <= MAX_CENTER_OFFSET,
        "no_ball_contact": contacts == 0,
        f"no_stall_>_{MAX_STALL_SECONDS}s": not stalls,
        f"track_flips_<=_{MAX_TRACK_FLIPS_PER_MIN}/min": flips_per_min <= MAX_TRACK_FLIPS_PER_MIN,
        "no_fail_safe_before_gates_done": not fail_safe_before_done,
    }
    mission_details = None
    if mission:
        extra_checks, mission_details = mission_checks(run, rows)
        checks.update(extra_checks)
        checks[f"no_sharp_turns_(>={SHARP_TURN_ANGLE}rad_in_{SHARP_TURN_PATH}m)"] = not sharp_turns(rows)
        dock = mission_details["G13"]
        passes.append(
            {"id": "G13", "passed": dock["passed"], "t": dock["t"], "offset": dock["offset"]}
        )
    summary = {
        "run": run.name,
        "required_gates": gate_spec or "all",
        "duration_s": rows[-1]["t"],
        "gates_passed": f"{len(passed)}/{len(gates)}",
        "gate_passes": passes,
        "max_center_offset_m": None if max_offset is None else round(max_offset, 3),
        "closest_ball_m": round(closest, 3),
        "ball_contacts": contacts,
        "stalls_s": [[round(a, 1), round(b, 1)] for a, b in stalls],
        "track_flips_per_min": round(flips_per_min, 1),
        "track_rms_w": round(track_rms, 3),
        "track_seconds": round(track_seconds, 1),
        "mode_seconds": mode_times(rows),
        "path_length_m": round(path_length, 1),
        "final_state": final_state,
        "meta": meta,
        "sharp_turns": [
            {"t": round(t, 1), "x": round(x, 2), "y": round(y, 2), "turned_rad": round(a, 2),
             "path_m": round(d, 2)}
            for t, x, y, a, d in sharp_turns(rows)
        ],
        "mission": mission_details,
        "checks": checks,
        "pass": all(checks.values()),
    }
    (run / "summary.json").write_text(json.dumps(summary, indent=2))
    (run / "report.md").write_text(render_report(summary))
    return summary


def render_report(s):
    lines = [f"# Run {s['run']}: {'PASS' if s['pass'] else 'FAIL'} (required gates: {s['required_gates']})", ""]
    meta = s["meta"]
    if meta:
        lines += [
            f"Simulated {meta.get('sim_seconds')} s in {meta.get('wall_seconds')} s wall "
            f"(RTF {meta.get('real_time_factor')}), robot camera {meta.get('robot_camera_hz_sim')} Hz sim time, "
            f"stopped by `{meta.get('stop_reason')}`.", "",
        ]
    lines += ["## Checks", ""]
    lines += [f"- {'PASS' if ok else 'FAIL'}: {name}" for name, ok in s["checks"].items()]
    lines += ["", "## Gates", "", "| Gate | Passed | t (s) | Offset from center (m) |", "|---|---|---|---|"]
    for p in s["gate_passes"]:
        if p["passed"]:
            lines.append(f"| {p['id']} | yes | {p['t']:.1f} | {p['offset']:+.2f} |")
        else:
            lines.append(f"| {p['id']} | no | | |")
    if s.get("mission"):
        lines += [
            "", "## G11 and G12 (stop, turn to the box, photo)", "",
            "| Point | Reached | t (s) | Distance from the point (m) |", "|---|---|---|---|",
        ]
        for point_id in ("G11", "G12"):
            d = s["mission"].get(point_id)
            if d is None:
                lines.append(f"| {point_id} | no | | |")
            else:
                lines.append(f"| {point_id} | yes | {d['t']} | {d['from_point_m']} |")
        for point_id in ("G11", "G12"):
            d = s["mission"].get(point_id)
            lines.append(
                f"- {point_id} photo: " + ("none" if d is None else
                f"{d['distance_m']} m from the box, bearing {d['bearing_rad']} rad, "
                f"box visible {d['box_visible']}, `{d['path']}`")
            )
        lines.append(
            f"- closest approach to the boxes {s['mission']['closest_box_m']} m, "
            f"closest blue ball {s['mission']['closest_blue_ball_m']} m"
        )
    lines += [
        "", "## Motion", "",
        f"- Path length {s['path_length_m']} m, closest approach to any ball {s['closest_ball_m']} m "
        f"(contact below {CONTACT_DISTANCE:.2f} m), contacts {s['ball_contacts']}",
        f"- Time per follower mode (s): {s['mode_seconds']}",
        f"- TRACK: {s['track_seconds']} s, angular rms {s['track_rms_w']} rad/s, "
        f"command sign flips {s['track_flips_per_min']}/min",
        f"- Stalls longer than {MAX_STALL_SECONDS} s: {s['stalls_s'] or 'none'}",
        f"- Sharp turns (>= {SHARP_TURN_ANGLE} rad within {SHARP_TURN_PATH} m of path, photo stops "
        f"excluded): {len(s['sharp_turns'])}"
        + "".join(f"\n  - t={d['t']} s at ({d['x']}, {d['y']}): {d['turned_rad']} rad in {d['path_m']} m"
                  for d in s["sharp_turns"]),
        f"- Final mission state: {s['final_state']}", "",
    ]
    return "\n".join(lines)


def main(argv):
    args = argv[1:]
    gate_spec = None
    mission = False
    while args and args[0] in ("--gates", "--mission"):
        if args[0] == "--gates":
            gate_spec, args = args[1], args[2:]
        else:
            mission, args = True, args[1:]
    if not args:
        raise SystemExit(__doc__)
    summaries = [analyze(path, gate_spec, mission) for path in args]
    for s in summaries:
        print(f"{s['run']}: {'PASS' if s['pass'] else 'FAIL'}  gates {s['gates_passed']}  "
              f"max_offset {s['max_center_offset_m']}  contacts {s['ball_contacts']}  "
              f"closest {s['closest_ball_m']}  flips/min {s['track_flips_per_min']}  stalls {len(s['stalls_s'])}")
        for name, ok in s["checks"].items():
            if not ok:
                print(f"    FAIL {name}")
    return 0 if all(s["pass"] for s in summaries) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))

#!/usr/bin/env python3
"""Offline analysis of a recorded run: did the robot pass between every red/green pair?

Usage: analyze.py [--gates G04-G07] RUN_DIR [RUN_DIR ...]
--gates limits the required gates to a range (for runs that start in the middle of the course).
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


def load_rows(path):
    rows = []
    with open(path) as handle:
        for raw in csv.DictReader(handle):
            rows.append({
                "t": float(raw["t"]), "x": float(raw["x"]), "y": float(raw["y"]),
                "yaw": float(raw["yaw"]), "v": float(raw["cmd_v"]), "w": float(raw["cmd_w"]),
                "mode": raw["mode"], "state": raw["mission_state"], "event": raw["gate_event"],
                "n_red": int(raw["n_red"]), "n_green": int(raw["n_green"]),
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


def analyze(run_dir, gate_spec=None):
    run = Path(run_dir)
    rows = load_rows(run / "trajectory.csv")
    meta = json.loads((run / "meta.json").read_text()) if (run / "meta.json").exists() else {}
    if len(rows) < 2:
        raise SystemExit(f"{run}: trajectory is empty")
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
    lines += [
        "", "## Motion", "",
        f"- Path length {s['path_length_m']} m, closest approach to any ball {s['closest_ball_m']} m "
        f"(contact below {CONTACT_DISTANCE:.2f} m), contacts {s['ball_contacts']}",
        f"- Time per follower mode (s): {s['mode_seconds']}",
        f"- TRACK: {s['track_seconds']} s, angular rms {s['track_rms_w']} rad/s, "
        f"command sign flips {s['track_flips_per_min']}/min",
        f"- Stalls longer than {MAX_STALL_SECONDS} s: {s['stalls_s'] or 'none'}",
        f"- Final mission state: {s['final_state']}", "",
    ]
    return "\n".join(lines)


def main(argv):
    args = argv[1:]
    gate_spec = None
    if args and args[0] == "--gates":
        gate_spec, args = args[1], args[2:]
    if not args:
        raise SystemExit(__doc__)
    summaries = [analyze(path, gate_spec) for path in args]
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

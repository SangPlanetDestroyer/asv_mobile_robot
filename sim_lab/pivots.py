#!/usr/bin/env python3
"""How long the robot stands still (and turns left and right in place) on its way, per gate segment.

  sim_lab/pivots.py RUN [RUN...]        RUN = a folder name in sim_lab/runs/

Stopped = commanded speed under 0.05 m/s. The photo stops (G11, G12) and the dock line-up are meant to
stand still and are left out. A flip is the in-place turn changing direction (left to right or back).
Reads trajectory.csv and summary.json only.
"""

import csv
import json
import sys
from pathlib import Path

RUNS = Path(__file__).resolve().parent / "runs"
PIVOT_OK = ("G11:face", "G11:center", "G11:capture", "G12:face", "G12:center", "G12:capture", "G13:align")
TURN_RATE = 0.3  # rad/s: counts as turning in place


def run_stats(run):
    rows = list(csv.DictReader(open(RUNS / run / "trajectory.csv")))
    summary = json.load(open(RUNS / run / "summary.json"))
    passes = {p["id"]: p["t"] for p in summary["gate_passes"] if p["passed"]}
    order = [g for g in sorted(passes, key=passes.get)]
    bounds = [(0.0, "start")] + [(passes[g], g) for g in order]
    segments = {}
    last_sign = 0
    for index, row in enumerate(rows):
        if row.get("mission_step") in PIVOT_OK:
            last_sign = 0
            continue
        t = float(row["t"])
        dt = float(rows[index + 1]["t"]) - t if index + 1 < len(rows) else 0.0
        dt = min(max(dt, 0.0), 0.5)
        segment = "start"
        for time, name in bounds:
            if t >= time:
                segment = name
        entry = segments.setdefault(segment, {"stopped": 0.0, "flips": 0})
        v, w = float(row["cmd_v"]), float(row["cmd_w"])
        if abs(v) < 0.05:
            entry["stopped"] += dt
            if abs(w) > TURN_RATE:
                sign = 1 if w > 0 else -1
                if last_sign and sign != last_sign:
                    entry["flips"] += 1
                last_sign = sign
        else:
            last_sign = 0
    total = sum(e["stopped"] for e in segments.values())
    return {"run": run, "seconds": summary["meta"].get("sim_seconds"), "stopped": total,
            "flips": sum(e["flips"] for e in segments.values()), "segments": segments,
            "pass": summary["pass"], "sharp": len(summary.get("sharp_turns", [])),
            "failed": [k for k, v in summary["checks"].items() if not v]}


def main(argv):
    for run in argv[1:]:
        s = run_stats(run)
        worst = sorted(s["segments"].items(), key=lambda kv: -kv[1]["stopped"])[:3]
        text = ", ".join(f"after {name}: {e['stopped']:.1f}s/{e['flips']} flips" for name, e in worst)
        print(f"{run}: {'pass' if s['pass'] else 'FAIL'} {s['seconds']} s, stopped {s['stopped']:.1f} s, "
              f"{s['flips']} flips, sharp {s['sharp']}; most: {text}")


if __name__ == "__main__":
    main(sys.argv)

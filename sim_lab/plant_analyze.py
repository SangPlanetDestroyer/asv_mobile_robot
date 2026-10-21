#!/usr/bin/env python3
"""Compare commanded and actual motion in a plant-test run (trajectory.csv from recorder)."""

import csv
import math
import sys
from pathlib import Path


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def main(run_dir):
    rows = []
    with open(Path(run_dir) / "trajectory.csv") as handle:
        for raw in csv.DictReader(handle):
            rows.append(tuple(float(raw[k]) for k in ("t", "x", "y", "yaw", "cmd_v", "cmd_w")))
    segments = []
    start = 0
    for index in range(1, len(rows) + 1):
        if index == len(rows) or (rows[index][4], rows[index][5]) != (rows[start][4], rows[start][5]):
            segments.append(rows[start:index])
            start = index
    print(f"{'cmd v':>6} {'cmd w':>6} {'dur':>5} | {'actual v':>8} {'actual w':>8} {'w ratio':>7} {'t90(s)':>6} {'lateral drift':>13}")
    for segment in segments:
        if len(segment) < 20:
            continue
        cmd_v, cmd_w = segment[0][4], segment[0][5]
        if cmd_v == 0.0 and cmd_w == 0.0:
            continue
        duration = segment[-1][0] - segment[0][0]
        # skip the first second (ramp) for steady state numbers
        steady = [r for r in segment if r[0] - segment[0][0] >= 1.5] or segment
        dt = steady[-1][0] - steady[0][0]
        distance = sum(math.dist(p[1:3], q[1:3]) for p, q in zip(steady, steady[1:]))
        def accumulated_yaw(rows_):
            total, previous = 0.0, rows_[0][3]
            for r in rows_:
                total += wrap(r[3] - previous)
                previous = r[3]
            return total

        actual_w = accumulated_yaw(steady) / dt if dt > 0 else 0.0
        actual_v = distance / dt if dt > 0 else 0.0
        t90 = float("nan")
        if cmd_w:
            window = 5
            for i in range(window, len(segment)):
                rate = wrap(segment[i][3] - segment[i - window][3]) / (segment[i][0] - segment[i - window][0])
                if actual_w and rate / actual_w >= 0.9:
                    t90 = segment[i][0] - segment[0][0]
                    break
        # heading change straight-line drift for forward moves: sideways displacement vs initial heading
        heading0 = segment[0][3]
        dx, dy = segment[-1][1] - segment[0][1], segment[-1][2] - segment[0][2]
        lateral = -math.sin(heading0) * dx + math.cos(heading0) * dy
        ratio = actual_w / cmd_w if cmd_w else float("nan")
        print(f"{cmd_v:6.2f} {cmd_w:6.2f} {duration:5.1f} | {actual_v:8.3f} {actual_w:8.3f} {ratio:7.2f} {t90:6.2f} {lateral:13.3f}")


if __name__ == "__main__":
    main(sys.argv[1])

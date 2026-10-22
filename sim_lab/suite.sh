#!/usr/bin/env bash
# Regression suite: runs the scenarios below in parallel (GPU) and prints one table.
# Usage: [PARAMS=k=v,...] [DURATION=70] sim_lab/suite.sh [TAG]   (run names become TAG_<scenario>)
set -uo pipefail
cd "$(dirname "$0")/.."
TAG=${1:-suite}
DURATION=${DURATION:-70}

# name | spawn x y yaw | gates | description
SCENARIOS=(
  "dock_nominal|-4.47 -11.0 1.5708|G01-G03|from the dock, straight"
  "dock_offset|-4.0 -11.0 1.75|G01-G03|dock, 0.5 m and 10 deg off"
  "top_nominal|-9.5 7.96 3.14159|G04-G07|G04-G07 aligned"
  "top_left|-9.5 7.40 3.34|G04-G07|G04-G07 0.56 m left, yaw +0.2"
  "top_right|-9.5 8.50 2.94|G04-G07|G04-G07 0.54 m right, yaw -0.2"
  "bottom_nominal|-25.2 6.5 -1.5708|G08-G10|G08-G10 aligned"
  "bottom_offset|-24.8 6.5 -1.35|G08-G10|G08-G10 0.4 m off, yaw +0.2"
)

pids=()
for entry in "${SCENARIOS[@]}"; do
    IFS='|' read -r name spawn gates _ <<<"$entry"
    rm -rf "sim_lab/runs/${TAG}_${name}"
    # shellcheck disable=SC2086
    sim_lab/lab.sh run "${TAG}_${name}" --spawn $spawn --gates "$gates" --duration "$DURATION" \
        ${PARAMS:+--params "$PARAMS"} \
        >"sim_lab/runs/.${TAG}_${name}.log" 2>&1 &
    pids+=($!)
done
wait "${pids[@]}" 2>/dev/null

python3 - "$TAG" "${SCENARIOS[@]}" <<'PY'
import json, sys
from pathlib import Path
tag, entries = sys.argv[1], sys.argv[2:]
print(f"{'scenario':16} {'result':6} {'gates':6} {'max off':>8} {'contacts':>8} {'closest':>8} {'search s':>8} {'flips/min':>9} {'RTF':>5}  note")
slow = 0
failed = 0
for entry in entries:
    name, _, gates, note = entry.split("|")
    path = Path("sim_lab/runs") / f"{tag}_{name}" / "summary.json"
    if not path.exists():
        print(f"{name:16} {'ERROR':6} (no summary, see sim_lab/runs/.{tag}_{name}.log)")
        failed += 1
        continue
    s = json.loads(path.read_text())
    failed += not s["pass"]
    print(f"{name:16} {'PASS' if s['pass'] else 'FAIL':6} {s['gates_passed']:6} {str(s['max_center_offset_m']):>8} "
          f"{s['ball_contacts']:>8} {s['closest_ball_m']:>8} {s['mode_seconds'].get('SEARCH', 0):>8} "
          f"{s['track_flips_per_min']:>9} {s['meta'].get('real_time_factor', 0):>5}  {note}")
    slow += (s['meta'].get('real_time_factor') or 0) < 0.85
if slow:
    print(f'WARNING: {slow} run(s) had real-time factor < 0.85; vision timing differs from real time, do not compare with other suites.')
sys.exit(1 if failed else 0)
PY

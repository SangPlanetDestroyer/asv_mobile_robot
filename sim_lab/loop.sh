#!/usr/bin/env bash
# Back-to-back supervised runs. One ledger line per finished run in sim_lab/runs/ledger.tsv.
#
# Usage: sim_lab/loop.sh [--runs N] [--tag TAG] [--label TEXT] [lab.sh run options...]
#   e.g. sim_lab/loop.sh --runs 5 --tag best --label "range12" --duration 400 --stream 8081 \
#            --vision-params max_ball_range_m=12
# Stop early (after the current run): touch sim_lab/runs/STOP
set -uo pipefail
cd "$(dirname "$0")/.."
runs=3; tag=loop; label=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --runs) runs=$2; shift 2;;
        --tag) tag=$2; shift 2;;
        --label) label=$2; shift 2;;
        *) break;;
    esac
done
ledger=sim_lab/runs/ledger.tsv
mkdir -p sim_lab/runs
[[ -f $ledger ]] || printf 'finished\trun\tlabel\tgates\tmax_off_m\tcontacts\tclosest_m\tstall_count\tfinal_state\tsim_s\trtf\n' >"$ledger"
rm -f sim_lab/runs/STOP

for i in $(seq 1 "$runs"); do
    [[ -f sim_lab/runs/STOP ]] && { echo "STOP file found, ending loop"; break; }
    name="${tag}_$(printf '%02d' "$i")"
    rm -rf "sim_lab/runs/$name"
    sim_lab/lab.sh run "$name" "$@" >"sim_lab/runs/.$name.log" 2>&1
    python3 - "$name" "$label" "$ledger" <<'PY'
import json, sys, time
from pathlib import Path
name, label, ledger = sys.argv[1:4]
path = Path("sim_lab/runs") / name / "summary.json"
if path.exists():
    s = json.loads(path.read_text())
    row = [time.strftime("%H:%M:%S"), name, label, s["gates_passed"], s["max_center_offset_m"],
           s["ball_contacts"], s["closest_ball_m"], len(s["stalls_s"]), s["final_state"],
           s["meta"].get("sim_seconds"), s["meta"].get("real_time_factor")]
else:
    row = [time.strftime("%H:%M:%S"), name, label, "ERROR", "", "", "", "", "no summary", "", ""]
with open(ledger, "a") as handle:
    handle.write("\t".join(str(v) for v in row) + "\n")
print("\t".join(str(v) for v in row))
PY
done

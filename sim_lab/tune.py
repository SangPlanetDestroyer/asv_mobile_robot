#!/usr/bin/env python3
"""Black-box tuning of the mission controller parameters with the lab as the environment.

This is optimization around the lab, not reinforcement learning: a separable CMA-ES proposes
parameter sets, every candidate drives the whole mission (G01-G13) in the simulator on the left and
on the right field, and the lab's own checks turn each run into a cost. Nothing here changes the
defaults of the controller. Results go to sim_lab/tuning/<tag>/ (best_params.yaml is only a
candidate overlay) and the run folders are sim_lab/runs/tune_<tag>_* (git-ignored).

  sim_lab/tune.py search   --tag T [--generations 6] [--popsize 6] [--parallel 4] [--resume]
  sim_lab/tune.py validate --tag T [--repeats 3]        compare best vs the current defaults
  sim_lab/tune.py report   --tag T

Python standard library only. See sim_lab/TUNING.md.
"""

import argparse
import concurrent.futures
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
RUNS = REPO / "sim_lab" / "runs"
TUNING = REPO / "sim_lab" / "tuning"

# name: (default in the controller, lower, upper). The defaults are what the lab results so far were
# measured with; the search starts from them and the bounds keep it inside safe driving.
PARAMETERS = {
    "cruise_speed": (0.55, 0.35, 0.80),
    "max_angular_speed": (1.2, 0.8, 1.6),
    "pair_steering_gain": (1.6, 0.8, 3.0),
    "pair_pass_range": (2.4, 1.6, 3.2),
    "pair_exit_clearance": (-0.1, -0.4, 0.2),
    "route_approach_distance": (4.0, 2.5, 6.0),
}
FIELDS = ("left", "right")
# validation scenarios that were not used while searching: start poses shifted from the dock
VALIDATION_SPAWNS = {"left": (-4.0, -11.0, 1.75), "right": (4.9, -11.0, 1.40)}


# ---------------------------------------------------------------- parameters and cost

def to_value(name, unit):
    _default, low, high = PARAMETERS[name]
    return low + min(max(unit, 0.0), 1.0) * (high - low)


def to_unit(name, value):
    _default, low, high = PARAMETERS[name]
    return (value - low) / (high - low)


def defaults_unit():
    return [to_unit(name, PARAMETERS[name][0]) for name in PARAMETERS]


def unit_to_params(units):
    return {name: round(to_value(name, u), 4) for name, u in zip(PARAMETERS, units)}


def params_string(params):
    return ",".join(["route_guidance=true"] + [f"{k}={v}" for k, v in params.items()])


def cost_from_summary(summary):
    """(cost, parts) of one finished run; lower is better. A clean run costs about its duration."""
    if not summary:
        return 2000.0, {"error": "no summary"}
    checks = summary.get("checks", {})
    failed = sorted(name for name, ok in checks.items() if not ok)
    meta = summary.get("meta", {})
    seconds = float(meta.get("sim_seconds") or summary.get("duration_s") or 300.0)
    contacts = int(summary.get("ball_contacts") or 0)
    offset = float(summary.get("max_center_offset_m") or 0.0)
    cost = seconds + 150.0 * len(failed) + 400.0 * contacts + 100.0 * offset
    gates = str(summary.get("gates_passed", "0/10")).split("/")[0]
    if summary.get("final_state") != "FINISHED":
        cost += 500.0 + 30.0 * (10 - int(gates))
    parts = {
        "seconds": round(seconds, 1), "failed": failed, "contacts": contacts,
        "max_offset_m": round(offset, 3), "final_state": summary.get("final_state"),
        "gates": summary.get("gates_passed"), "rtf": meta.get("real_time_factor"),
    }
    return round(cost, 2), parts


# ---------------------------------------------------------------- separable CMA-ES

class SepCMA:
    """Diagonal-covariance CMA-ES in the unit cube (Ros and Hansen, 2008)."""

    def __init__(self, mean, sigma=0.15, popsize=6, seed=1):
        self.n = len(mean)
        self.mean = list(mean)
        self.sigma = sigma
        self.lam = popsize
        self.mu = popsize // 2
        raw = [math.log(self.mu + 0.5) - math.log(i + 1) for i in range(self.mu)]
        total = sum(raw)
        self.weights = [w / total for w in raw]
        self.mu_eff = 1.0 / sum(w * w for w in self.weights)
        n, mu_eff = self.n, self.mu_eff
        self.cs = (mu_eff + 2.0) / (n + mu_eff + 5.0)
        self.ds = 1.0 + 2.0 * max(0.0, math.sqrt((mu_eff - 1.0) / (n + 1.0)) - 1.0) + self.cs
        self.cc = (4.0 + mu_eff / n) / (n + 4.0 + 2.0 * mu_eff / n)
        scale = (n + 2.0) / 3.0
        c1 = 2.0 / ((n + 1.3) ** 2 + mu_eff)
        cmu = min(1.0 - c1, 2.0 * (mu_eff - 2.0 + 1.0 / mu_eff) / ((n + 2.0) ** 2 + mu_eff))
        self.c1 = min(c1 * scale, 0.5)
        self.cmu = min(cmu * scale, 0.9 - self.c1)
        self.chi = math.sqrt(n) * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n))
        self.c = [1.0] * n
        self.ps = [0.0] * n
        self.pc = [0.0] * n
        self.generation = 0
        self.seed = seed

    def ask(self):
        rng = random.Random(self.seed * 1000 + self.generation)
        points = []
        for _ in range(self.lam):
            point = [
                min(1.0, max(0.0, m + self.sigma * math.sqrt(c) * rng.gauss(0.0, 1.0)))
                for m, c in zip(self.mean, self.c)
            ]
            points.append(point)
        return points

    def tell(self, points, costs):
        order = sorted(range(len(points)), key=lambda i: costs[i])[: self.mu]
        old = list(self.mean)
        ys = [[(points[i][d] - old[d]) / self.sigma for d in range(self.n)] for i in order]
        yw = [sum(w * y[d] for w, y in zip(self.weights, ys)) for d in range(self.n)]
        self.mean = [old[d] + self.sigma * yw[d] for d in range(self.n)]
        for d in range(self.n):
            self.ps[d] = (1 - self.cs) * self.ps[d] + math.sqrt(
                self.cs * (2 - self.cs) * self.mu_eff
            ) * yw[d] / math.sqrt(self.c[d])
        ps_norm = math.sqrt(sum(p * p for p in self.ps))
        g = self.generation + 1
        hsig = (
            ps_norm / math.sqrt(1 - (1 - self.cs) ** (2 * g)) / self.chi
            < 1.4 + 2.0 / (self.n + 1.0)
        )
        for d in range(self.n):
            self.pc[d] = (1 - self.cc) * self.pc[d] + (
                math.sqrt(self.cc * (2 - self.cc) * self.mu_eff) * yw[d] if hsig else 0.0
            )
            rank_mu = sum(w * y[d] ** 2 for w, y in zip(self.weights, ys))
            self.c[d] = max(
                1e-4,
                (1 - self.c1 - self.cmu) * self.c[d]
                + self.c1 * (self.pc[d] ** 2 + (0.0 if hsig else self.cc * (2 - self.cc) * self.c[d]))
                + self.cmu * rank_mu,
            )
        self.sigma *= math.exp(self.cs / self.ds * (ps_norm / self.chi - 1.0))
        self.sigma = min(max(self.sigma, 0.01), 0.5)
        self.generation += 1

    def state(self):
        return {k: getattr(self, k) for k in ("mean", "sigma", "c", "ps", "pc", "generation", "seed", "lam")}

    def load(self, state):
        for key, value in state.items():
            if key != "lam":
                setattr(self, key, value)


# ---------------------------------------------------------------- running the lab

def run_lab(name, field, params, extra=(), timeout=1200):
    """One mission run in the lab; returns the parsed summary.json (or None)."""
    shutil.rmtree(RUNS / name, ignore_errors=True)
    command = [
        str(REPO / "sim_lab" / "lab.sh"), "run", name, "--field", field, "--duration", "300",
        "--params", params_string(params), *extra,
    ]
    log = RUNS / f".{name}.log"
    RUNS.mkdir(parents=True, exist_ok=True)
    try:
        with open(log, "w") as handle:
            subprocess.run(command, cwd=REPO, stdout=handle, stderr=subprocess.STDOUT, timeout=timeout)
    except subprocess.TimeoutExpired:
        subprocess.run(["docker", "rm", "-f", f"asv_lab_{name}"], capture_output=True)
    summary_path = RUNS / name / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else None
    for heavy in ("top.mp4", "robot_cam", "photos", "detections.jsonl", "top_calib.png"):
        target = RUNS / name / heavy
        if target.is_dir():
            shutil.rmtree(target, ignore_errors=True)
        elif target.exists():
            target.unlink()
    return summary


def evaluate(tasks, parallel, journal):
    """tasks: [(label, params, field, extra)] run `parallel` at a time; appends each to the journal."""
    results = {}

    def one(task):
        label, params, field, extra, tag = task
        name = f"tune_{tag}_{label}_{field}"
        summary = run_lab(name, field, params, extra)
        cost, parts = cost_from_summary(summary)
        entry = {"label": label, "field": field, "params": params, "cost": cost, "parts": parts,
                 "run": name, "extra": list(extra), "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        with journal.open("a") as handle:
            handle.write(json.dumps(entry) + "\n")
        print(f"  {name}: cost {cost}  {parts.get('gates')}  failed={parts.get('failed')}", flush=True)
        return task, cost

    with concurrent.futures.ThreadPoolExecutor(max_workers=parallel) as pool:
        for task, cost in pool.map(one, tasks):
            results[(task[0], task[2], tuple(task[3]))] = cost
    return results


def load_journal(path):
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def mean(values):
    values = list(values)
    return sum(values) / len(values) if values else float("nan")


# ---------------------------------------------------------------- commands

def search(args):
    out = TUNING / args.tag
    out.mkdir(parents=True, exist_ok=True)
    journal = out / "evals.jsonl"
    state_path = out / "state.json"
    es = SepCMA(defaults_unit(), sigma=args.sigma, popsize=args.popsize, seed=args.seed)
    if args.resume and state_path.exists():
        es.load(json.loads(state_path.read_text()))
        print(f"resuming at generation {es.generation}")
    elif state_path.exists() or journal.exists():
        sys.exit(f"{out} already has results, use --resume or another --tag")
    (out / "config.json").write_text(json.dumps({
        "parameters": PARAMETERS, "fields": FIELDS, "popsize": args.popsize, "sigma": args.sigma,
        "seed": args.seed, "parallel": args.parallel,
    }, indent=2))

    if not any(e["label"].startswith("base") for e in load_journal(journal)):
        print("baseline: the current defaults", flush=True)
        defaults = {name: PARAMETERS[name][0] for name in PARAMETERS}
        tasks = [(f"base{r}", defaults, field, (), args.tag) for r in range(args.baseline_repeats) for field in FIELDS]
        evaluate(tasks, args.parallel, journal)

    while es.generation < args.generations:
        if (out / "STOP").exists():
            print("STOP file found")
            break
        generation = es.generation
        points = es.ask()
        print(f"generation {generation}: sigma {es.sigma:.3f}", flush=True)
        tasks = []
        for index, point in enumerate(points):
            params = unit_to_params(point)
            tasks += [(f"g{generation:02d}c{index}", params, field, (), args.tag) for field in FIELDS]
        results = evaluate(tasks, args.parallel, journal)
        costs = [
            mean(results[(f"g{generation:02d}c{index}", field, ())] for field in FIELDS)
            for index in range(len(points))
        ]
        es.tell(points, costs)
        state_path.write_text(json.dumps(es.state(), indent=2))
        print(f"  best of generation: {min(costs):.1f}  mean {mean(costs):.1f}", flush=True)
    write_report(args.tag)


def best_candidates(entries, count=3):
    """Candidates (not the baseline) ranked by their mean cost over the fields."""
    groups = {}
    for entry in entries:
        if entry["label"].startswith("g") and not entry["extra"]:
            groups.setdefault(entry["label"], []).append(entry)
    ranked = sorted(
        (mean(e["cost"] for e in group), label, group[0]["params"])
        for label, group in groups.items()
        if len(group) == len(FIELDS)
    )
    return ranked[:count]


def write_report(tag):
    out = TUNING / tag
    entries = load_journal(out / "evals.jsonl")
    base = [e["cost"] for e in entries if e["label"].startswith("base")]
    ranked = best_candidates(entries, 5)
    lines = [f"# Tuning {tag}", "",
             f"Baseline (current defaults): mean cost {mean(base):.1f} over {len(base)} runs.", ""]
    if ranked:
        lines += ["## Best candidates in the search", "", "| label | mean cost | parameters |", "|---|---|---|"]
        for cost, label, params in ranked:
            lines.append(f"| {label} | {cost:.1f} | `{params_string(params)[len('route_guidance=true,'):]}` |")
        best = ranked[0][2]
        yaml = ["asv_mission_controller:", "  ros__parameters:", "    route_guidance: true"]
        yaml += [f"    {k}: {v}" for k, v in best.items()]
        (out / "best_params.yaml").write_text("\n".join(yaml) + "\n")
        lines += ["", "`best_params.yaml` is the best candidate of the search. It is not applied anywhere and",
                  "has not been validated yet (run `sim_lab/tune.py validate`).", ""]
    validation = load_journal(out / "validation.jsonl")
    if validation:
        lines += ["## Validation (scenarios not used in the search)", "",
                  "| set | runs | passed | mean cost | worst cost |", "|---|---|---|---|---|"]
        for label in sorted({v["label"] for v in validation}):
            group = [v for v in validation if v["label"] == label]
            ok = sum(1 for v in group if not v["parts"].get("failed") and v["parts"].get("final_state") == "FINISHED")
            lines.append(f"| {label} | {len(group)} | {ok}/{len(group)} | "
                         f"{mean(v['cost'] for v in group):.1f} | {max(v['cost'] for v in group):.1f} |")
    (out / "report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def validate(args):
    out = TUNING / args.tag
    entries = load_journal(out / "evals.jsonl")
    ranked = best_candidates(entries, args.top)
    if not ranked:
        sys.exit("no finished candidates, run search first")
    journal = out / "validation.jsonl"
    sets = [("defaults", {name: PARAMETERS[name][0] for name in PARAMETERS})]
    sets += [(f"top{i + 1}_{label}", params) for i, (_c, label, params) in enumerate(ranked)]
    tasks = []
    for label, params in sets:
        for repeat in range(args.repeats):
            for field in FIELDS:
                tasks.append((f"{label}_r{repeat}", params, field, (), args.tag, label))
                spawn = VALIDATION_SPAWNS[field]
                tasks.append((f"{label}_off{repeat}", params, field, ("--spawn", *map(str, spawn)), args.tag, label))
    # reuse the runner, tagging each journal line with its parameter set
    def run(task):
        run_label, params, field, extra, tag, set_label = task
        name = f"tune_{tag}_val_{run_label}_{field}"
        summary = run_lab(name, field, params, extra)
        cost, parts = cost_from_summary(summary)
        entry = {"label": set_label, "run": name, "field": field, "params": params, "extra": list(extra),
                 "cost": cost, "parts": parts, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        with journal.open("a") as handle:
            handle.write(json.dumps(entry) + "\n")
        print(f"  {name}: cost {cost}  {parts.get('gates')}  failed={parts.get('failed')}", flush=True)
        return cost

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.parallel) as pool:
        list(pool.map(run, tasks))
    write_report(args.tag)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("search")
    p.add_argument("--tag", required=True)
    p.add_argument("--generations", type=int, default=6)
    p.add_argument("--popsize", type=int, default=6)
    p.add_argument("--parallel", type=int, default=4)
    p.add_argument("--sigma", type=float, default=0.15)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--baseline-repeats", type=int, default=2)
    p.add_argument("--resume", action="store_true")
    p.set_defaults(func=search)
    p = sub.add_parser("validate")
    p.add_argument("--tag", required=True)
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--top", type=int, default=2)
    p.add_argument("--parallel", type=int, default=4)
    p.set_defaults(func=validate)
    p = sub.add_parser("report")
    p.add_argument("--tag", required=True)
    p.set_defaults(func=lambda a: write_report(a.tag))
    args = parser.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()

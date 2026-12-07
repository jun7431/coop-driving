"""Feature-comparison (ablation) batch: the effect of three design changes (team 2026-12-07,
notes/decisions_log.md), each switched off by config overrides only:
  1. initial state from the previous plan (planner.delta_* = 1e-12: always the measurement),
  2. seven FCP candidates (planner.fcp_j_max = 1: j = -1, 0, 1, the former D/C/A),
  3. continuation of the joint trajectory without communication (planner.continuation = false).
Variants: all_on, off3, off23, off123. Switching off 1 also invalidates every stored joint record
(the validity check uses the same tolerances), so 3 is off whenever 1 is.

Scenes: --n scenes drawn without replacement from the scene grid of scripts/gen_grid_jobs.py with
--seed. Communication patterns per variant (team 2026-12-07, PATTERNS_OF):
  all_on  every pattern of scripts/gen_grid_jobs.py
  off3    the patterns that switch between cycles with and without communication: 3 has no
          effect with communication in every cycle, nor without any (no joint record is ever
          stored), where off3 equals all_on. Effect of 3 = all_on vs off3
  off23, off123  the pattern with communication in every cycle: effect of 2 = all_on vs off23,
          effect of 1 = off23 vs off123

Subcommands (same --out for all):
  jobs       write scenes.json and jobs_<variant>_<pattern>.json
  run        run every jobs file with scripts/run_batch.py into <out>/<variant>/<pattern>
             (finished jobs are skipped, so an interrupted batch can be run again)
  summarize  count jobs, finished runs (a stopped or failed job leaves no metrics.json), runs
             with contact, Fallback, road departure, none of these ("clean"), and the mean
             number of continuation cycles; writes summary.csv and prints a table

Usage: uv run --locked python scripts/ablation.py jobs --out outputs/ablation
       uv run --locked python scripts/ablation.py run --out outputs/ablation [--workers 18]
       uv run --locked python scripts/ablation.py summarize --out outputs/ablation
"""
from __future__ import annotations

import argparse
import csv
import json
import random
from pathlib import Path

import gen_grid_jobs
import run_batch

N_SCENES = 1000
SEED = 20261207
WORKERS = 18          # 20-core machine
OFF_TOL = 1e-12       # initial-state tolerance that rejects every previous-plan value
OFF3 = ("planner.continuation=false",)
OFF23 = OFF3 + ("planner.fcp_j_max=1",)
OFF123 = OFF23 + tuple(f"planner.delta_{q}={OFF_TOL!r}" for q in ("p_x", "v_x", "p_y", "v_y"))
VARIANTS = {"all_on": (), "off3": OFF3, "off23": OFF23, "off123": OFF123}
ALL_PATTERNS = tuple(gen_grid_jobs.PATTERNS)
ALWAYS = tuple(p for p, (_, off_time) in gen_grid_jobs.PATTERNS.items() if off_time == 0)
SWITCHING = tuple(p for p, (on_time, off_time) in gen_grid_jobs.PATTERNS.items()
                  if on_time > 0 and off_time > 0)
PATTERNS_OF = {"all_on": ALL_PATTERNS, "off3": SWITCHING, "off23": ALWAYS, "off123": ALWAYS}
OUTCOMES = ("contact", "fallback", "departure", "clean")


def sample(n: int, seed: int) -> list[dict]:
    grid = gen_grid_jobs.scenes()
    return [grid[i] for i in sorted(random.Random(seed).sample(range(len(grid)), n))]


def batches() -> list[tuple[str, str]]:
    """(variant, pattern) of every batch, by pattern then variant."""
    return [(v, p) for p in ALL_PATTERNS for v in VARIANTS if p in PATTERNS_OF[v]]


def jobs_file(out: Path, variant: str, pattern: str) -> Path:
    return out / f"jobs_{variant}_{pattern}.json"


def write_jobs(out: Path, n: int, seed: int) -> None:
    out.mkdir(parents=True, exist_ok=True)
    scenes = sample(n, seed)
    (out / "scenes.json").write_text(json.dumps(scenes, indent=1))
    for variant, pattern in batches():
        base = gen_grid_jobs.jobs(scenes, *gen_grid_jobs.PATTERNS[pattern])
        jobs = [{"name": j["name"], "set": j["set"] + list(VARIANTS[variant])} for j in base]
        jobs_file(out, variant, pattern).write_text(json.dumps(jobs, indent=1))
    print(f"{n} scenes (seed {seed}) x {len(batches())} batches = {n * len(batches())} runs -> {out}")


def run(out: Path, workers: int) -> int:
    """Every batch runs even if an earlier one had stopped or failed jobs; returns 1 if any had."""
    codes = [run_batch.main([str(jobs_file(out, variant, pattern)),
                             "--out", str(out / variant / pattern), "--workers", str(workers)])
             for variant, pattern in batches()]
    return int(any(codes))


def outcome(summary: dict) -> dict[str, bool]:
    contact = any(t is not None for t in summary["first_contact"].values())
    fallback = summary["fallback_time"] is not None
    departure = any(t is not None for t in summary["first_road_departure"].values())
    return {"contact": contact, "fallback": fallback, "departure": departure,
            "clean": not (contact or fallback or departure)}


def summarize(out: Path) -> list[dict]:
    rows = []
    for variant, pattern in batches():
        paths = sorted((out / variant / pattern).glob("*/metrics.json"))
        if not paths:
            continue
        runs = [json.loads(p.read_text())["summary"] for p in paths]
        outs = [outcome(s) for s in runs]
        n_jobs = len(json.loads(jobs_file(out, variant, pattern).read_text()))
        rows.append({"pattern": pattern, "variant": variant, "jobs": n_jobs, "runs": len(runs),
                     **{key: sum(o[key] for o in outs) for key in OUTCOMES},
                     "continuation_cycles_mean": sum(s["continuation_cycles"] for s in runs) / len(runs)})
    if not rows:
        raise SystemExit(f"no metrics.json under {out}")
    with open(out / "summary.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"{'pattern':8} {'variant':8} {'jobs':>5} {'runs':>5} {'contact':>8} {'fallback':>9} {'depart':>7} {'clean':>6} {'cont/run':>9}")
    for r in rows:
        print(f"{r['pattern']:8} {r['variant']:8} {r['jobs']:5d} {r['runs']:5d} {r['contact']:8d} {r['fallback']:9d} "
              f"{r['departure']:7d} {r['clean']:6d} {r['continuation_cycles_mean']:9.1f}")
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("jobs", "run", "summarize"):
        p = sub.add_parser(name)
        p.add_argument("--out", type=Path, required=True)
        if name == "jobs":
            p.add_argument("--n", type=int, default=N_SCENES)
            p.add_argument("--seed", type=int, default=SEED)
        if name == "run":
            p.add_argument("--workers", type=int, default=WORKERS)
    args = parser.parse_args(argv)
    if args.command == "jobs":
        write_jobs(args.out, args.n, args.seed)
    elif args.command == "run":
        return run(args.out, args.workers)
    else:
        summarize(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

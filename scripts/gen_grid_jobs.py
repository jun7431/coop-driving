"""Write the jobs files of the scene grid (docs/scenario.tex Sec. 4) for scripts/run_batch.py.

Grid: four scene keys, evenly spaced; every other value keeps its default (v_obs = 0).
  v0_E 25..30 step 1, v0_O 25..40 step 1, D_O -100..100 step 10 (negative = O starts ahead of E),
  D_obs 100..250 step 10: 6 * 16 * 21 * 16 = 32,256 scenes.
Every scene runs under the five communication patterns of docs/simulation.tex Sec. 1. One jobs
file per pattern, with the same scene names in each, so each pattern goes to its own --out folder
of run_batch.py (outputs/100_0, outputs/75_25, ...).
Writes jobs_<pattern>.json and scenes.json to --out.

Usage: uv run --locked python scripts/gen_grid_jobs.py --out outputs/grid
"""
from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

AXES = {  # scene key: (first, last, step)
    "v0_E": (25.0, 30.0, 1.0),
    "v0_O": (25.0, 40.0, 1.0),
    "D_O": (-100.0, 100.0, 10.0),
    "D_obs": (100.0, 250.0, 10.0),
}
V_OBS = (0.0,)
PATTERNS = {  # folder name (share of time with / without V2V): (on_time, off_time) [s]
    "100_0": (4.0, 0.0), "75_25": (3.0, 1.0), "50_50": (2.0, 2.0), "25_75": (1.0, 3.0), "0_100": (0.0, 4.0)}
STEP_TOL = 1e-9  # largest mismatch of `last` from first + whole steps
DIGITS = 9       # rounding of grid values, removes float noise from first + i * step


def levels(first, last, step):
    count = round((last - first) / step)
    if abs(first + count * step - last) > STEP_TOL:
        raise ValueError(f"{last} is not {first} plus a whole number of steps of {step}")
    return [round(first + i * step, DIGITS) for i in range(count + 1)]


def scenes():
    values = {key: levels(*spec) for key, spec in AXES.items()} | {"v_obs": list(V_OBS)}
    grid = list(itertools.product(*values.values()))
    width = len(str(len(grid) - 1))
    return [{"scene": f"s{i:0{width}d}", **dict(zip(values, combo))} for i, combo in enumerate(grid)]


def jobs(scene_list, on_time, off_time):
    return [{"name": s["scene"],
             "set": [f"scene.{key}={value!r}" for key, value in s.items() if key != "scene"]
                    + [f"communication.on_time={on_time!r}", f"communication.off_time={off_time!r}"]}
            for s in scene_list]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True,
                        help="Folder that receives jobs_<pattern>.json and scenes.json")
    args = parser.parse_args(argv)

    args.out.mkdir(parents=True, exist_ok=True)
    scene_list = scenes()
    (args.out / "scenes.json").write_text(json.dumps(scene_list, indent=1))
    for pattern, (on_time, off_time) in PATTERNS.items():
        (args.out / f"jobs_{pattern}.json").write_text(json.dumps(jobs(scene_list, on_time, off_time), indent=1))
    print(len(scene_list), "scenes x", len(PATTERNS), "patterns =", len(scene_list) * len(PATTERNS), "runs ->", args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

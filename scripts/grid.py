"""Full scene grid x five communication patterns (report Sec. 6): run, collect, tables.

The 32,256 scenes of scripts/gen_grid_jobs.py run under every pattern (161,280 runs). Baseline
"No V2V" is pattern 0_100; "Ours" is the mean of the four patterns with V2V (100_0 ... 25_75).

Subcommands:
  jobs     write scenes.json and jobs_<pattern>.json (scripts/gen_grid_jobs.py) to --out
  run      run every jobs file with scripts/run_batch.py into <out>/<pattern>
           (finished jobs are skipped, so an interrupted batch can be run again)
  collect  one row per finished run of <out>/<pattern>/<scene>: scene keys, Fallback time per
           vehicle, first contact time per pair, E's final lane and the distance each vehicle
           travelled -> --dest (default <out>/runs.csv.gz)
  tables   report tables from a runs file -> --out:
             results_pattern.csv/.png        per pattern: runs, Fallback, contact, E ending in
                                             lane 1, E + O distance; plus the Ours row
             results_zone.csv/.png           per zone of O's start: No V2V -> Ours
             results_zone_patterns.csv       per zone and pattern, with E and O distances

Zones (analysis convention for presenting results, not a definition of docs/): O's start
position D_O ahead (< -BESIDE_MAX), beside (|D_O| <= BESIDE_MAX) or behind (> BESIDE_MAX), and
O's initial speed relative to E, v0_O - v0_E, slower (<= -SPEED_EDGE), similar or faster
(>= SPEED_EDGE).

scripts/grid_runs.csv.gz is the collect output of the team's full run of this grid (code
3f1892e); reproduce.sh --saved-grid draws the tables from it instead of running the grid.

Usage: uv run --locked python scripts/grid.py jobs --out outputs/grid
       uv run --locked python scripts/grid.py run --out outputs/grid [--workers 18]
       uv run --locked python scripts/grid.py collect --out outputs/grid [--dest FILE]
       uv run --locked python scripts/grid.py tables --runs outputs/grid/runs.csv.gz --out DIR
"""
from __future__ import annotations

import argparse
import csv
import gzip
import io
import json
import os
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import gen_grid_jobs
import run_batch

PATTERNS = tuple(gen_grid_jobs.PATTERNS)
BASE = "0_100"                                  # No V2V
OURS = tuple(p for p in PATTERNS if p != BASE)  # V2V on 25-100 % of the time
WORKERS = 18
RUNS_FILE = "runs.csv.gz"
SAVED_RUNS = Path(__file__).resolve().parent / "grid_runs.csv.gz"
VEHICLES = ("E", "O")
PAIRS = ("E-O", "E-S", "O-S")
SCENE_KEYS = tuple(gen_grid_jobs.AXES)
COLUMNS = ("pattern", "scene", *SCENE_KEYS, *(f"fallback_{v}" for v in VEHICLES),
           *(f"contact_{p}" for p in PAIRS), "E_end_lane", *(f"distance_{v}" for v in VEHICLES))
TIME_DIGITS = 3
DISTANCE_DIGITS = 4
TARGET_LANE_E = 1     # E's preferred lane in the grid scenes
BESIDE_MAX = 30.0     # |D_O| [m] up to which O starts beside E
SPEED_EDGE = 4.0      # |v0_O - v0_E| [m/s] from which O is slower or faster
POSITIONS = ("ahead", "beside", "behind")
SPEEDS = ("slower", "similar", "faster")
PATTERN_NAMES = {"100_0": "V2V 100%", "75_25": "V2V 75%", "50_50": "V2V 50%", "25_75": "V2V 25%",
                 "0_100": "No V2V (0%)"}
OURS_NAME = "Ours (mean of V2V 25-100%)"


# ---- run --------------------------------------------------------------------------------------

def jobs_file(out: Path, pattern: str) -> Path:
    return out / f"jobs_{pattern}.json"


def write_jobs(out: Path) -> None:
    gen_grid_jobs.main(["--out", str(out)])


def run(out: Path, workers: int) -> int:
    """Every pattern runs even if an earlier one had stopped or failed jobs; returns 1 if any had."""
    codes = [run_batch.main([str(jobs_file(out, p)), "--out", str(out / p), "--workers", str(workers)])
             for p in PATTERNS]
    return int(any(codes))


# ---- collect ----------------------------------------------------------------------------------

def end_lane(p_y: float, lane_start: int, w_lane: float) -> int:
    """Lane number at lateral position p_y; p_y = 0 is the centre of the start lane and lane
    numbers decrease towards +p_y (lane 1 is left of lane 2)."""
    return lane_start - round(p_y / w_lane)


def collect_row(args: tuple[str, str]) -> dict:
    """Row of one run folder (metrics.json and steps.npz written by coop.simulation.save_outputs)."""
    import numpy as np

    pattern, folder = args
    folder = Path(folder)
    metrics = json.loads((folder / "metrics.json").read_text())
    scene, summary = metrics["config"]["scene"], metrics["summary"]
    with np.load(folder / "steps.npz") as z:
        pos = {v: z[v] for v in VEHICLES}
    rnd = lambda x, d: None if x is None else round(float(x), d)
    return {
        "pattern": pattern, "scene": folder.name, **{k: scene[k] for k in SCENE_KEYS},
        **{f"fallback_{v}": rnd(summary["fallback_time_by_vehicle"][v], TIME_DIGITS) for v in VEHICLES},
        **{f"contact_{p}": rnd(summary["first_contact"][p], TIME_DIGITS) for p in PAIRS},
        "E_end_lane": end_lane(float(pos["E"][-1, 1]), scene["lane_E"], scene["W_lane"]),
        **{f"distance_{v}": rnd(pos[v][-1, 0] - pos[v][0, 0], DISTANCE_DIGITS) for v in VEHICLES},
    }


def write_runs(rows: list[dict], path: Path) -> None:
    """gzip CSV without file name or time in its header, so the same rows give the same bytes."""
    text = io.StringIO()
    writer = csv.DictWriter(text, fieldnames=COLUMNS, lineterminator="\n")
    writer.writeheader()
    writer.writerows({k: ("" if r[k] is None else r[k]) for k in COLUMNS} for r in rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as raw, gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as f:
        f.write(text.getvalue().encode())


def collect(out: Path, dest: Path, workers: int) -> int:
    """Returns 1 if a job of a jobs file has no finished run (it stopped, failed or never ran)."""
    tasks, missing = [], {}
    for pattern in PATTERNS:
        names = [j["name"] for j in json.loads(jobs_file(out, pattern).read_text())]
        done = [n for n in names if (out / pattern / n / "metrics.json").exists()]
        tasks += [(pattern, str(out / pattern / n)) for n in done]
        if len(done) < len(names):
            missing[pattern] = len(names) - len(done)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(collect_row, tasks, chunksize=64))
    write_runs(rows, dest)
    print(f"{len(rows)} runs -> {dest}")
    if missing:
        print(f"warning: jobs without a finished run, per pattern: {missing}")
    return int(bool(missing))


# ---- tables -----------------------------------------------------------------------------------

def read_runs(path: Path) -> list[dict]:
    """Rows of a runs file with numbers parsed; empty time fields become None."""
    with gzip.open(path, "rt", newline="") as f:
        reader = csv.DictReader(f)
        if tuple(reader.fieldnames or ()) != COLUMNS:
            raise ValueError(f"{path}: columns {reader.fieldnames}, expected {list(COLUMNS)}")
        rows = list(reader)
    for r in rows:
        for k in COLUMNS[2:]:
            r[k] = None if r[k] == "" else int(r[k]) if k == "E_end_lane" else float(r[k])
    return rows


def fallback(r: dict) -> bool:
    return any(r[f"fallback_{v}"] is not None for v in VEHICLES)


def contact(r: dict) -> bool:
    return any(r[f"contact_{p}"] is not None for p in PAIRS)


def zone(r: dict) -> tuple[str, str]:
    d_o, dv = r["D_O"], r["v0_O"] - r["v0_E"]
    position = "beside" if abs(d_o) <= BESIDE_MAX else "ahead" if d_o < 0 else "behind"
    speed = "slower" if dv <= -SPEED_EDGE else "faster" if dv >= SPEED_EDGE else "similar"
    return position, speed


def stats(rows: list[dict]) -> dict:
    """Counts and means of one group of runs (one pattern)."""
    n = len(rows)
    mean = lambda f: sum(f(r) for r in rows) / n
    return {"runs": n, "fallback": sum(map(fallback, rows)), "contact": sum(map(contact, rows)),
            "lane1_pct": 100 * mean(lambda r: r["E_end_lane"] == TARGET_LANE_E),
            "distance": mean(lambda r: r["distance_E"] + r["distance_O"]),
            "distance_E": mean(lambda r: r["distance_E"]), "distance_O": mean(lambda r: r["distance_O"])}


def by_pattern(rows: list[dict]) -> dict[str, list[dict]]:
    groups = {p: [] for p in PATTERNS}
    for r in rows:
        if r["pattern"] not in groups:
            raise ValueError(f"unknown pattern {r['pattern']!r}")
        groups[r["pattern"]].append(r)
    empty = [p for p, g in groups.items() if not g]
    if empty:
        raise ValueError(f"no runs of pattern(s) {empty}")
    return groups


def ours_mean(per_pattern: dict[str, dict], key: str) -> float:
    return sum(per_pattern[p][key] for p in OURS) / len(OURS)


def pattern_table(rows: list[dict]) -> list[dict]:
    per = {p: stats(g) for p, g in by_pattern(rows).items()}
    out = [{"pattern": p, **{k: per[p][k] for k in ("runs", "fallback", "contact")},
            "fallback_pct": 100 * per[p]["fallback"] / per[p]["runs"],
            "lane1_pct": per[p]["lane1_pct"], "distance": per[p]["distance"]} for p in PATTERNS]
    total = lambda key: sum(per[p][key] for p in OURS)
    out.append({"pattern": "ours", "runs": total("runs"), "fallback": total("fallback"),
                "contact": total("contact"), "fallback_pct": 100 * total("fallback") / total("runs"),
                "lane1_pct": ours_mean(per, "lane1_pct"), "distance": ours_mean(per, "distance")})
    return out


def zone_tables(rows: list[dict]) -> tuple[list[dict], list[dict]]:
    """(No V2V -> Ours per zone, every zone and pattern). Ours: mean over the four patterns."""
    groups = {}
    for r in rows:
        groups.setdefault((zone(r), r["pattern"]), []).append(r)
    summary, detail = [], []
    for position in POSITIONS:
        for speed in SPEEDS:
            key = (position, speed)
            per = {p: stats(groups.get((key, p), [])) if groups.get((key, p)) else None for p in PATTERNS}
            if any(v is None for v in per.values()):
                raise ValueError(f"zone {key} has no runs for some pattern")
            for p in PATTERNS:
                detail.append({"position": position, "speed": speed, "pattern": p, **per[p]})
            base = per[BASE]
            summary.append({
                "position": position, "speed": speed, "scenes": base["runs"],
                "fallback_no_v2v": base["fallback"], "fallback_ours": ours_mean(per, "fallback"),
                "contact_no_v2v": base["contact"], "contact_ours": ours_mean(per, "contact"),
                "lane1_pct_no_v2v": base["lane1_pct"], "lane1_pct_ours": ours_mean(per, "lane1_pct"),
                "distance_no_v2v": base["distance"], "distance_ours": ours_mean(per, "distance")})
    return summary, detail


def fmt(x, digits: int = 1) -> str:
    """Integers as integers, other numbers with `digits` decimals."""
    if isinstance(x, str):
        return x
    return str(int(x)) if float(x).is_integer() else f"{x:.{digits}f}"


def write_csv(rows: list[dict], path: Path, digits: int = 2) -> None:
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows({k: fmt(v, digits) for k, v in r.items()} for r in rows)


def change(before, after, digits: int = 1) -> str:
    b, a = fmt(before, digits), fmt(after, digits)
    return b if b == a else f"{b} -> {a}"


def draw(header: list[str], cells: list[list[str]], title: str, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import report_tables as style

    fig, ax = plt.subplots(figsize=(style.WIDTH_IN * 1.3,
                                    style.TITLE_HEIGHT_IN + style.ROW_HEIGHT_IN * (len(cells) + 2)))
    ax.axis("off")
    table = ax.table(cellText=cells, colLabels=header, colColours=[style.HEADER_COLOR] * len(header),
                     cellLoc="center", loc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(style.FONT_SIZE)
    table.scale(1.0, style.ROW_SCALE)
    for (row, col), cell in table.get_celld().items():
        if col == 0:
            cell.set_width(cell.get_width() * style.FIRST_COL_WIDTH)
        if row == 0:
            cell.set_height(cell.get_height() * style.HEADER_ROWS)
            cell.get_text().set_fontweight("bold")
    ax.set_title(title, fontsize=style.FONT_SIZE)
    fig.savefig(path, dpi=style.DPI, bbox_inches="tight")
    plt.close(fig)


def tables(runs: Path, out: Path) -> None:
    rows = read_runs(runs)
    out.mkdir(parents=True, exist_ok=True)
    patterns = pattern_table(rows)
    zones, detail = zone_tables(rows)
    write_csv(patterns, out / "results_pattern.csv")
    write_csv(zones, out / "results_zone.csv")
    write_csv(detail, out / "results_zone_patterns.csv")

    n = patterns[0]["runs"]
    draw(["Pattern", "Runs", "Fallback\nruns", "Contact\nruns", "E ends in\nlane 1 [%]", "E + O distance\nin 12 s [m]"],
         [[PATTERN_NAMES.get(r["pattern"], OURS_NAME), str(r["runs"]), fmt(r["fallback"]), fmt(r["contact"]),
           fmt(r["lane1_pct"]), fmt(r["distance"])] for r in patterns],
         f"Scene grid x communication pattern ({n} scenes per pattern)", out / "results_pattern.png")
    draw(["Zone (O start,\nO speed)", "Scenes", "Fallback runs", "E ends in\nlane 1 [%]", "E + O distance\n[m]"],
         [[f"{z['position']}, {z['speed']}", str(z["scenes"]),
           change(z["fallback_no_v2v"], z["fallback_ours"]), change(z["lane1_pct_no_v2v"], z["lane1_pct_ours"]),
           change(z["distance_no_v2v"], z["distance_ours"])] for z in zones],
         "Per zone: No V2V -> Ours (mean of V2V 25-100%)", out / "results_zone.png")
    for name in ("results_pattern", "results_zone"):
        print(f"{name}: {out / name}.csv, .png")
    print(f"results_zone_patterns: {out / 'results_zone_patterns.csv'}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("jobs", "run", "collect"):
        p = sub.add_parser(name)
        p.add_argument("--out", type=Path, required=True, help="Grid folder")
        if name in ("run", "collect"):
            p.add_argument("--workers", type=int, default=WORKERS)
        if name == "collect":
            p.add_argument("--dest", type=Path, help=f"Runs file; default <out>/{RUNS_FILE}")
    p = sub.add_parser("tables")
    p.add_argument("--runs", type=Path, required=True, help="Runs file of the collect subcommand")
    p.add_argument("--out", type=Path, required=True, help="Folder that receives the tables")
    args = parser.parse_args(argv)
    if args.command == "jobs":
        write_jobs(args.out)
    elif args.command == "run":
        return run(args.out, args.workers)
    elif args.command == "collect":
        return collect(args.out, args.dest or args.out / RUNS_FILE, args.workers)
    else:
        with tempfile.TemporaryDirectory() as mpl_config:
            os.environ.setdefault("MPLCONFIGDIR", mpl_config)
            tables(args.runs, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

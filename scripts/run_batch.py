"""Run many closed-loop simulations in parallel, without figures.

Each job is one ``coop simulate`` run: the default config (or ``--config``) with the batch-wide
``--set`` overrides and then the job's own overrides. A job writes metrics.json, cycles.json and
steps.npz (``save_outputs``) to ``<out>/<name>``; figures can be drawn later from those folders
with ``coop.viz.render_all``. One line per job goes to ``<out>/batch.jsonl``.

Parallel runs give the same results as serial ones only because ``run_simulation`` uses the
simulated clock by default (planning takes no time, so CPU load cannot cause a missed deadline);
the script refuses to run on code without it. ``wall_time_s`` in the outputs grows with load.

Jobs file (JSON): [{"name": "demo01", "set": ["scene.D_obs=120.0", ...]}, ...]
Usage: uv run --locked python scripts/run_batch.py JOBS.json --out outputs/<new folder>
       [--workers 24] [--config FILE.toml] [--set TABLE.KEY=VALUE ...]
A job whose folder already exists is skipped, so an interrupted batch can be run again.
"""
from __future__ import annotations

import os

# One BLAS/OpenMP thread per worker: many workers with many threads each slow each other down.
for _var in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import argparse
import inspect
import json
import multiprocessing
import platform
import re
import subprocess
import sys
import tempfile
import time
import warnings
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime, timezone
from pathlib import Path

DEFAULT_WORKERS = 24  # 32-core machine with ~12 GB free; ~370 MB per worker
LOG_NAME = "batch.jsonl"
PARTIAL_PREFIX = ".partial-"
JOB_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*")
REPO = Path(__file__).resolve().parent.parent


def load_jobs(path: Path) -> list[dict]:
    jobs = json.loads(path.read_text())
    if not isinstance(jobs, list) or not jobs:
        raise ValueError(f"{path}: expected a non-empty JSON list of jobs")
    names = set()
    for i, job in enumerate(jobs):
        if not isinstance(job, dict) or set(job) - {"name", "set"} or "name" not in job:
            raise ValueError(f"{path}: job {i} must be an object with 'name' and optional 'set'")
        name, overrides = job["name"], job.setdefault("set", [])
        if not isinstance(name, str) or not JOB_NAME.fullmatch(name):
            raise ValueError(f"{path}: job {i} has an invalid folder name {name!r}")
        if name in names:
            raise ValueError(f"{path}: duplicate job name {name!r}")
        if not isinstance(overrides, list) or not all(isinstance(o, str) for o in overrides):
            raise ValueError(f"{path}: job {name!r}: 'set' must be a list of TABLE.KEY=VALUE strings")
        names.add(name)
    return jobs


def git_state() -> dict:
    def git(*args):
        proc = subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True)
        return proc.stdout.strip() if proc.returncode == 0 else None
    return {"commit": git("rev-parse", "HEAD"), "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "src_changes": git("status", "--porcelain", "--", "src")}


def run_job(name: str, overrides: list[str], config_path: str | None, out_root: str) -> dict:
    """Worker: simulate one job into a hidden folder, then rename it to <out_root>/<name>."""
    from coop.config import load_config
    from coop.cooperation import UnsupportedSelection
    from coop.simulation import run_simulation, save_outputs, summary

    start = time.perf_counter()
    record = {"event": "job", "name": name, "set": overrides}
    try:
        config = load_config(overrides, config_path)
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Solution may be inaccurate")
            result = run_simulation(config)
        partial = Path(tempfile.mkdtemp(prefix=f"{PARTIAL_PREFIX}{name}-", dir=out_root))
        save_outputs(result, partial)
        partial.rename(Path(out_root) / name)
        record.update(status="ok", seed=result.seed, summary=summary(result))
    except UnsupportedSelection as error:
        record.update(status="stopped", message=str(error))
    except Exception as error:  # noqa: BLE001 - one failed job must not stop the batch
        record.update(status="error", message=f"{type(error).__name__}: {error}")
    record["elapsed_s"] = time.perf_counter() - start
    return record


def short(record: dict) -> str:
    if record["status"] != "ok":
        return record["message"]
    info = record["summary"]
    contacts = {k: v for k, v in info["first_contact"].items() if v is not None}
    return (f"contact={contacts or 'none'} fallback={info['fallback_time']} "
            f"pairs={info['selected_pair_counts']}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("jobs", type=Path, help="JSON list of {name, set}")
    parser.add_argument("--out", type=Path, required=True, help="Folder that receives one folder per job")
    parser.add_argument("--workers", type=int, default=DEFAULT_WORKERS)
    parser.add_argument("--config", type=Path, help="Complete TOML config; defaults to configs/v3.toml")
    parser.add_argument("--set", action="append", default=[], metavar="TABLE.KEY=VALUE",
                        help="Override applied to every job, before the job's own overrides")
    args = parser.parse_args(argv)

    from coop.config import load_config
    from coop.simulation import instant, run_simulation

    try:
        if args.workers < 1:
            raise ValueError("--workers must be at least 1")
        if inspect.signature(run_simulation).parameters["clock"].default is not instant:
            raise ValueError("run_simulation does not default to the simulated clock; parallel "
                             "runs would change results under load")
        jobs = load_jobs(args.jobs)
        config_path = str(args.config) if args.config is not None else None
        for job in jobs:  # fail on a bad override before any run starts
            job["set"] = [*args.set, *job["set"]]
            load_config(job["set"], config_path)
    except (ValueError, OSError) as error:
        parser.error(str(error))

    args.out.mkdir(parents=True, exist_ok=True)
    pending = [job for job in jobs if not (args.out / job["name"]).exists()]
    leftovers = sorted(p.name for p in args.out.glob(f"{PARTIAL_PREFIX}*"))
    if leftovers:
        print(f"Note: unfinished folders from an earlier batch (not removed): {leftovers}")
    git = git_state()
    if git["src_changes"]:
        print(f"Note: src/ has uncommitted changes:\n{git['src_changes']}")
    header = {"event": "start", "time": datetime.now(timezone.utc).isoformat(), **git,
              "python": platform.python_version(), "workers": args.workers,
              "config": config_path, "batch_set": args.set, "jobs_file": str(args.jobs),
              "jobs": len(jobs), "skipped_existing": len(jobs) - len(pending)}
    log = (args.out / LOG_NAME).open("a", encoding="utf-8")
    log.write(json.dumps(header) + "\n")
    log.flush()
    print(f"{len(pending)} jobs to run, {len(jobs) - len(pending)} skipped (folder exists), "
          f"{args.workers} workers -> {args.out}", flush=True)

    counts = {"ok": 0, "stopped": 0, "error": 0}
    start = time.perf_counter()
    context = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(min(args.workers, max(len(pending), 1)), mp_context=context) as pool:
        futures = [pool.submit(run_job, job["name"], job["set"], config_path, str(args.out))
                   for job in pending]
        for done, future in enumerate(as_completed(futures), 1):
            record = future.result()
            counts[record["status"]] += 1
            log.write(json.dumps(record) + "\n")
            log.flush()
            print(f"[{done}/{len(pending)}] {record['name']} {record['status']} "
                  f"{record['elapsed_s']:.1f}s | {short(record)}", flush=True)
    end = {"event": "end", "time": datetime.now(timezone.utc).isoformat(),
           "elapsed_s": time.perf_counter() - start, **counts}
    log.write(json.dumps(end) + "\n")
    log.close()
    print(f"Done in {end['elapsed_s']:.0f}s: {counts}")
    return 0 if counts["error"] == 0 and counts["stopped"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

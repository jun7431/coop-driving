"""Write the report's GIFs: for each scene of a list, the candidate GIF of two configs
(``coop.viz.render_candidates_gif``), as <out>/<name>/before.gif and after.gif: before and after an
improvement (scripts/report_gifs.json, the default list), or No V2V and V2V 50 % in a qualitative
case of the report (scripts/report_case_gifs.json).

Scene list (JSON):
  [{"name": "improvement1_s13264", "before": ["scene.v0_E=27.0", ...], "after": [...]}, ...]
  name           output folder under --out
  before, after  config overrides (TABLE.KEY=VALUE) applied to configs/v3.toml; [] is the
                 default config. A job's "set" from an ablation jobs file can be copied in as is.

Every entry is checked (unique names, valid overrides) before any simulation starts. Each GIF is
rendered in a hidden folder next to it and only the finished GIF is moved into place, so a GIF
that exists is skipped and an interrupted one is rendered again on the next run.

Usage: uv run --locked python scripts/report_gifs.py --out outputs/reproduce/gifs
       [--list scripts/report_gifs.json]
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import sys
import tempfile
import warnings
from pathlib import Path

from coop.config import load_config

DEFAULT_LIST = Path(__file__).resolve().parent / "report_gifs.json"
NAME = re.compile(r"[A-Za-z0-9_.-]+")
SIDES = ("before", "after")
PARTIAL_PREFIX = ".partial-"
SOURCE_GIF = "candidates.gif"  # file written by coop.viz.render_candidates_gif


def load_list(path: Path) -> list[dict]:
    entries = json.loads(path.read_text())
    if not isinstance(entries, list) or not entries:
        raise ValueError(f"{path}: expected a non-empty JSON list")
    names = set()
    for entry in entries:
        if not isinstance(entry, dict) or set(entry) != {"name", *SIDES}:
            raise ValueError(f"{path}: every entry needs exactly the keys name, {', '.join(SIDES)}: {entry!r}")
        name = entry["name"]
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError(f"{path}: invalid name {name!r}")
        if name in names:
            raise ValueError(f"{path}: duplicate name {name!r}")
        names.add(name)
        for side in SIDES:
            overrides = entry[side]
            if not isinstance(overrides, list) or not all(isinstance(s, str) for s in overrides):
                raise ValueError(f"{path}: {side} of {name!r} must be a list of strings")
            load_config(overrides)  # raises on unknown keys or invalid values
    return entries


def simulate_gif(overrides: list[str], work: Path) -> Path:
    """Simulate one config into the empty folder ``work`` and draw its candidate GIF there."""
    from coop.cooperation import UnsupportedSelection
    from coop.simulation import run_simulation, save_outputs, summary
    from coop.viz import render_candidates_gif

    try:
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Solution may be inaccurate")
            result = run_simulation(load_config(overrides))
    except UnsupportedSelection as error:
        print(f"Stopped: {error}", file=sys.stderr)
        raise SystemExit(1)
    save_outputs(result, work)
    render_candidates_gif(work)
    info = summary(result)
    contacts = {k: v for k, v in info["first_contact"].items() if v is not None}
    print(f"  contact: {contacts or 'none'} | Fallback: {info['fallback_time']}")
    return work / SOURCE_GIF


def render(entries: list[dict], out: Path, simulate=simulate_gif) -> None:
    for entry in entries:
        folder = out / entry["name"]
        for side in SIDES:
            target = folder / f"{side}.gif"
            label = f"{entry['name']}/{side}.gif"
            if target.exists():
                print(f"{label}: exists, skipped")
                continue
            work = folder / f"{PARTIAL_PREFIX}{side}"
            if work.exists():
                shutil.rmtree(work)  # left by an interrupted run
            work.mkdir(parents=True)
            print(f"{label}: {' '.join(entry[side]) or 'default config'}")
            gif = simulate(entry[side], work)
            gif.rename(target)
            shutil.rmtree(work)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True, help="Folder that receives one folder per entry")
    parser.add_argument("--list", type=Path, default=DEFAULT_LIST, help="Scene list (JSON)")
    args = parser.parse_args(argv)
    entries = load_list(args.list)
    with tempfile.TemporaryDirectory() as mpl_config:  # matplotlib cache outside the outputs
        os.environ.setdefault("MPLCONFIGDIR", mpl_config)
        render(entries, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

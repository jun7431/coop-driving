"""Write the report's case figures: one frame of a GIF of scripts/report_gifs.py, cut to the header
and the close-up (the whole range below them is left out), as <out>/<png>.png.

Frame list (JSON):
  [{"png": "case_expected_off", "gif": "case_expected_05/before.gif", "time": 1.8}, ...]
  png   output file name without .png
  gif   GIF path relative to --gifs
  time  [s] simulated time of the frame; a candidate GIF has one frame per planning cycle, so the
        frame is round(time / planner.h) of configs/v3.toml

Usage: uv run --locked python scripts/report_frames.py --gifs outputs/reproduce/gifs
       --out outputs/reproduce/figures [--list scripts/report_frames.json]
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from coop.config import load_config

DEFAULT_LIST = Path(__file__).resolve().parent / "report_frames.json"
NAME = re.compile(r"[A-Za-z0-9_.-]+")
KEYS = {"png", "gif", "time"}
CROP_HEIGHT_PX = 378  # header and close-up with its legend at the top of every candidate GIF frame


def load_list(path: Path) -> list[dict]:
    entries = json.loads(path.read_text())
    if not isinstance(entries, list) or not entries:
        raise ValueError(f"{path}: expected a non-empty JSON list")
    names = set()
    for entry in entries:
        if not isinstance(entry, dict) or set(entry) != KEYS:
            raise ValueError(f"{path}: every entry needs exactly the keys {', '.join(sorted(KEYS))}: {entry!r}")
        png, gif, time = entry["png"], entry["gif"], entry["time"]
        if not isinstance(png, str) or not NAME.fullmatch(png):
            raise ValueError(f"{path}: invalid png name {png!r}")
        if png in names:
            raise ValueError(f"{path}: duplicate png name {png!r}")
        names.add(png)
        if not isinstance(gif, str) or Path(gif).is_absolute() or ".." in Path(gif).parts:
            raise ValueError(f"{path}: gif must be a path inside --gifs: {gif!r}")
        if isinstance(time, bool) or not isinstance(time, (int, float)) or time < 0:
            raise ValueError(f"{path}: time must be a number >= 0: {time!r}")
    return entries


def frame_index(time: float, period: float) -> int:
    return round(time / period)


def write_frame(gif: Path, index: int, target: Path) -> None:
    from PIL import Image

    with Image.open(gif) as image:
        if index >= image.n_frames:
            raise ValueError(f"{gif}: frame {index} requested, the GIF has {image.n_frames}")
        image.seek(index)
        frame = image.convert("RGB")
    if frame.height < CROP_HEIGHT_PX:
        raise ValueError(f"{gif}: frame is {frame.height} px high, less than {CROP_HEIGHT_PX}")
    target.parent.mkdir(parents=True, exist_ok=True)
    frame.crop((0, 0, frame.width, CROP_HEIGHT_PX)).save(target)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--gifs", type=Path, required=True, help="Output folder of scripts/report_gifs.py")
    parser.add_argument("--out", type=Path, required=True, help="Folder that receives the PNGs")
    parser.add_argument("--list", type=Path, default=DEFAULT_LIST, help="Frame list (JSON)")
    args = parser.parse_args(argv)
    entries = load_list(args.list)
    period = load_config([]).planner.h
    for entry in entries:
        index = frame_index(entry["time"], period)
        target = args.out / f"{entry['png']}.png"
        write_frame(args.gifs / entry["gif"], index, target)
        print(f"{target}: {entry['gif']} frame {index} (t = {entry['time']:g} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

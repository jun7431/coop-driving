"""Draw the report's before/after tables of the two improvements from an ablation summary.csv.

  improvement 1 (initial state from the previous plan): off12 -> all_on, pattern 100_0
  improvement 2 (continuation without communication):   off2  -> all_on, patterns 75_25, 50_50, 25_75

Each table has one row per communication pattern and the number of runs with contact and with
Fallback before (improvement off) and after (on). Writes improvement1.png and improvement2.png.

Usage: uv run --locked python scripts/report_tables.py --summary outputs/reproduce/ablation/summary.csv
       --out outputs/reproduce/tables
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

AFTER = "all_on"
TABLES = {  # file stem: (title, variant before, patterns)
    "improvement1": ("Improvement 1: initial state from the previous plan", "off12", ("100_0",)),
    "improvement2": ("Improvement 2: continuation without communication", "off2",
                     ("75_25", "50_50", "25_75")),
}
COUNTS = (("contact", "Contact"), ("fallback", "Fallback"))
DPI = 200
FONT_SIZE = 11
ROW_HEIGHT_IN = 0.4
WIDTH_IN = 7.0
TITLE_HEIGHT_IN = 0.6
ROW_SCALE = 1.8        # row height relative to matplotlib's default
HEADER_ROWS = 2        # header cells hold two text lines
FIRST_COL_WIDTH = 1.5  # width of the pattern column relative to the others
HEADER_COLOR = "#e8e8e8"
BETTER_COLOR = "#d9f0d9"
WORSE_COLOR = "#f6d5d5"


def load(path: Path) -> dict[tuple[str, str], dict]:
    with open(path, newline="") as f:
        return {(r["pattern"], r["variant"]): r for r in csv.DictReader(f)}


def pattern_label(pattern: str) -> str:
    on, off = pattern.split("_")
    return f"{on} / {off}"


def table_rows(summary: dict, before: str, patterns) -> list[dict]:
    rows = []
    for pattern in patterns:
        missing = [v for v in (before, AFTER) if (pattern, v) not in summary]
        if missing:
            raise ValueError(f"summary.csv has no row for pattern {pattern}, variant(s) {missing}")
        b, a = summary[pattern, before], summary[pattern, AFTER]
        if b["runs"] != a["runs"]:
            raise ValueError(f"pattern {pattern}: {before} has {b['runs']} runs, {AFTER} {a['runs']}")
        rows.append({"pattern": pattern, "runs": int(a["runs"]),
                     **{f"{key}_{side}": int(r[key]) for key, _ in COUNTS
                        for side, r in (("before", b), ("after", a))}})
    return rows


def draw(rows: list[dict], title: str, before: str, path: Path) -> None:
    header = ["V2V on / off\n[% of time]", "Runs"]
    for _, name in COUNTS:
        header += [f"{name}\nbefore", f"{name}\nafter"]
    cells, colors = [], []
    for r in rows:
        line, shade = [pattern_label(r["pattern"]), str(r["runs"])], ["white", "white"]
        for key, _ in COUNTS:
            b, a = r[f"{key}_before"], r[f"{key}_after"]
            line += [str(b), str(a)]
            shade += ["white", BETTER_COLOR if a < b else WORSE_COLOR if a > b else "white"]
        cells.append(line)
        colors.append(shade)

    fig, ax = plt.subplots(figsize=(WIDTH_IN, TITLE_HEIGHT_IN + ROW_HEIGHT_IN * (len(rows) + 2)))
    ax.axis("off")
    table = ax.table(cellText=cells, colLabels=header, cellColours=colors,
                     colColours=[HEADER_COLOR] * len(header), cellLoc="center", loc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(FONT_SIZE)
    table.scale(1.0, ROW_SCALE)
    for (row, col), cell in table.get_celld().items():
        if col == 0:
            cell.set_width(cell.get_width() * FIRST_COL_WIDTH)
        if row == 0:
            cell.set_height(cell.get_height() * HEADER_ROWS)
            cell.get_text().set_fontweight("bold")
    ax.set_title(f"{title}\nbefore = {before}, after = {AFTER}", fontsize=FONT_SIZE)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=DPI, bbox_inches="tight")
    plt.close(fig)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--summary", type=Path, required=True, help="summary.csv of scripts/ablation.py")
    parser.add_argument("--out", type=Path, required=True, help="Folder that receives the PNG files")
    args = parser.parse_args(argv)
    summary = load(args.summary)
    for stem, (title, before, patterns) in TABLES.items():
        path = args.out / f"{stem}.png"
        draw(table_rows(summary, before, patterns), title, before, path)
        print(f"{stem}: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

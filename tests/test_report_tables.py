"""scripts/report_tables.py: before/after rows taken from summary.csv."""
import csv
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import ablation  # noqa: E402
import report_tables  # noqa: E402

FIELDS = ("pattern", "variant", "jobs", "runs", "contact", "fallback", "departure", "clean",
          "continuation_cycles_mean")


def write_summary(path, rows):
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for i, (variant, pattern) in enumerate(ablation.batches()):
            row = {"pattern": pattern, "variant": variant, "jobs": 10, "runs": 10, "contact": i,
                   "fallback": 2 * i, "departure": 0, "clean": 0, "continuation_cycles_mean": 0.0}
            writer.writerow(row | rows.get((pattern, variant), {}))


def test_tables_compare_each_improvement_with_all_on_on_the_ablation_batches():
    for _, before, patterns in report_tables.TABLES.values():
        for pattern in patterns:
            assert (report_tables.AFTER, pattern) in ablation.batches()
            assert (before, pattern) in ablation.batches()
            assert pattern in ablation.PATTERNS_OF[before]


def test_rows_hold_the_summary_counts_before_and_after(tmp_path):
    path = tmp_path / "summary.csv"
    write_summary(path, {})
    summary = report_tables.load(path)
    for _, before, patterns in report_tables.TABLES.values():
        for row in report_tables.table_rows(summary, before, patterns):
            b, a = summary[row["pattern"], before], summary[row["pattern"], report_tables.AFTER]
            assert row["contact_before"] == int(b["contact"])
            assert row["contact_after"] == int(a["contact"])
            assert row["fallback_before"] == int(b["fallback"])
            assert row["fallback_after"] == int(a["fallback"])


def test_unequal_run_counts_are_rejected(tmp_path):
    path = tmp_path / "summary.csv"
    write_summary(path, {("100_0", "off12"): {"runs": 9}})
    with pytest.raises(ValueError):
        report_tables.table_rows(report_tables.load(path), "off12", ("100_0",))


def test_main_writes_one_png_per_improvement(tmp_path):
    path = tmp_path / "summary.csv"
    write_summary(path, {})
    report_tables.main(["--summary", str(path), "--out", str(tmp_path / "tables")])
    assert sorted(p.name for p in (tmp_path / "tables").iterdir()) == [
        f"{stem}.png" for stem in sorted(report_tables.TABLES)]

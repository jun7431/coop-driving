"""scripts/grid.py: run rows, zones, report tables, and the saved runs of the full grid."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import gen_grid_jobs  # noqa: E402
import grid  # noqa: E402

W_LANE = 3.6


def fake_run(folder: Path, *, fallback=None, contact=None, end_y=0.0, start_x=(0.0, 10.0), end_x=(300.0, 350.0)):
    """A run folder with the files collect_row reads."""
    folder.mkdir(parents=True)
    scene = {"v0_E": 27.0, "v0_O": 31.0, "D_O": -50.0, "D_obs": 150.0, "lane_E": 2, "W_lane": W_LANE}
    summary = {"fallback_time_by_vehicle": {"E": fallback, "O": None},
               "first_contact": {"E-O": None, "E-S": contact, "O-S": None}}
    (folder / "metrics.json").write_text(json.dumps({"config": {"scene": scene}, "summary": summary}))
    e = np.array([[start_x[0], 0.0], [end_x[0], end_y]])
    o = np.array([[start_x[1], W_LANE], [end_x[1], W_LANE]])
    np.savez(folder / "steps.npz", E=e, O=o)


def row(pattern="0_100", *, d_o=-50.0, dv=-4.0, fb=None, ct=None, lane=1, dist=(300.0, 350.0)):
    return {"pattern": pattern, "scene": "s0", "v0_E": 27.0, "v0_O": 27.0 + dv, "D_O": d_o, "D_obs": 150.0,
            "fallback_E": fb, "fallback_O": None, "contact_E-O": None, "contact_E-S": ct, "contact_O-S": None,
            "E_end_lane": lane, "distance_E": dist[0], "distance_O": dist[1]}


@pytest.mark.parametrize("p_y, lane", [(0.0, 2), (W_LANE, 1), (-W_LANE, 3), (1.7, 2), (1.9, 1)])
def test_end_lane_counts_lanes_from_the_start_lane(p_y, lane):
    assert grid.end_lane(p_y, 2, W_LANE) == lane


def test_collect_row_reads_times_lane_and_distances(tmp_path):
    fake_run(tmp_path / "s00007", fallback=2.6000000000000001, contact=3.1, end_y=W_LANE)
    r = grid.collect_row(("0_100", str(tmp_path / "s00007")))
    assert r["pattern"] == "0_100" and r["scene"] == "s00007"
    assert (r["fallback_E"], r["fallback_O"]) == (2.6, None)
    assert (r["contact_E-S"], r["contact_E-O"], r["contact_O-S"]) == (3.1, None, None)
    assert r["E_end_lane"] == 1
    assert (r["distance_E"], r["distance_O"]) == (300.0, 340.0)
    assert tuple(r) == grid.COLUMNS


def test_runs_file_round_trip_and_same_bytes(tmp_path):
    rows = [row(fb=1.5, ct=2.0), row("100_0")]
    first, second = tmp_path / "a.csv.gz", tmp_path / "b.csv.gz"
    grid.write_runs(rows, first)
    grid.write_runs(rows, second)
    assert first.read_bytes() == second.read_bytes()
    assert grid.read_runs(first) == rows


@pytest.mark.parametrize("d_o, position", [(-40.0, "ahead"), (-30.0, "beside"), (30.0, "beside"), (40.0, "behind")])
def test_zone_position_edges(d_o, position):
    assert grid.zone(row(d_o=d_o))[0] == position


@pytest.mark.parametrize("dv, speed", [(-4.0, "slower"), (-3.0, "similar"), (3.0, "similar"), (4.0, "faster")])
def test_zone_speed_edges(dv, speed):
    assert grid.zone(row(dv=dv))[1] == speed


def test_zones_split_the_grid():
    """Every grid scene falls in one of the nine zones, and each zone holds scenes."""
    counts = {}
    for s in gen_grid_jobs.scenes():
        z = grid.zone(s)
        counts[z] = counts.get(z, 0) + 1
    assert set(counts) == {(p, s) for p in grid.POSITIONS for s in grid.SPEEDS}
    assert sum(counts.values()) == len(gen_grid_jobs.scenes())


def test_pattern_table_counts_and_ours_row():
    rows = [row("0_100", fb=1.0, ct=2.0, lane=2), row("0_100", lane=1)]
    for p in grid.OURS:
        rows += [row(p, lane=1), row(p, lane=1, dist=(310.0, 350.0))]
    table = {r["pattern"]: r for r in grid.pattern_table(rows)}
    base, ours = table["0_100"], table["ours"]
    assert (base["runs"], base["fallback"], base["contact"]) == (2, 1, 1)
    assert base["lane1_pct"] == 50.0 and base["fallback_pct"] == 50.0
    assert (ours["runs"], ours["fallback"], ours["contact"]) == (2 * len(grid.OURS), 0, 0)
    assert ours["lane1_pct"] == 100.0
    assert ours["distance"] == pytest.approx(655.0)


def test_zone_tables_compare_no_v2v_with_the_mean_of_ours():
    rows = []
    for position, d_o in (("ahead", -50.0), ("beside", 0.0), ("behind", 50.0)):
        for speed, dv in (("slower", -5.0), ("similar", 0.0), ("faster", 5.0)):
            for p in grid.PATTERNS:
                fb = 1.0 if (p == "0_100" and (position, speed) == ("ahead", "slower")) else None
                rows.append(row(p, d_o=d_o, dv=dv, fb=fb, lane=2 if p == "0_100" else 1))
    zones, detail = grid.zone_tables(rows)
    first = zones[0]
    assert (first["position"], first["speed"]) == ("ahead", "slower")
    assert (first["fallback_no_v2v"], first["fallback_ours"]) == (1, 0)
    assert (first["lane1_pct_no_v2v"], first["lane1_pct_ours"]) == (0.0, 100.0)
    assert len(zones) == 9 and len(detail) == 9 * len(grid.PATTERNS)


def test_saved_runs_cover_the_grid_under_every_pattern():
    rows = grid.read_runs(grid.SAVED_RUNS)
    scenes = {s["scene"]: s for s in gen_grid_jobs.scenes()}
    for pattern in grid.PATTERNS:
        own = [r for r in rows if r["pattern"] == pattern]
        assert sorted(r["scene"] for r in own) == sorted(scenes)
        for r in own:
            assert all(r[k] == scenes[r["scene"]][k] for k in grid.SCENE_KEYS)
    assert len(rows) == len(scenes) * len(grid.PATTERNS)

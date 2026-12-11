"""scripts/report_gifs.py: scene list validation and resumable before/after rendering."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import report_gifs  # noqa: E402

GOOD = {"name": "a", "before": [], "after": []}


def write(tmp_path, entries):
    path = tmp_path / "list.json"
    path.write_text(json.dumps(entries))
    return path


def test_shipped_list_is_valid():
    assert report_gifs.load_list(report_gifs.DEFAULT_LIST)


@pytest.mark.parametrize("entries", [
    [],
    [{"name": "a", "before": []}],
    [GOOD | {"extra": 1}],
    [GOOD | {"name": "a/b"}],
    [GOOD, GOOD],
    [GOOD | {"after": "scene.v0_E=27.0"}],
    [GOOD | {"before": ["no_such_table.key=1"]}],
])
def test_invalid_lists_are_rejected(tmp_path, entries):
    with pytest.raises(ValueError):
        report_gifs.load_list(write(tmp_path, entries))


def fake_simulate(calls):
    def simulate(overrides, work):
        calls.append((overrides, work))
        assert work.is_dir() and not any(work.iterdir())  # a new, empty folder
        (work / "metrics.json").write_text("{}")
        gif = work / report_gifs.SOURCE_GIF
        gif.write_bytes(b"GIF")
        return gif
    return simulate


def test_only_before_and_after_gifs_remain(tmp_path):
    calls = []
    report_gifs.render([{"name": "imp", "before": ["scene.v0_E=27.0"], "after": []}], tmp_path,
                       simulate=fake_simulate(calls))
    assert [c[0] for c in calls] == [["scene.v0_E=27.0"], []]
    assert sorted(p.name for p in (tmp_path / "imp").iterdir()) == ["after.gif", "before.gif"]


def test_finished_gifs_are_skipped_and_interrupted_ones_rerun(tmp_path):
    folder = tmp_path / "imp"
    folder.mkdir()
    (folder / "before.gif").write_bytes(b"GIF")
    stale = folder / f"{report_gifs.PARTIAL_PREFIX}after"
    stale.mkdir()
    (stale / "steps.npz").write_bytes(b"")
    calls = []
    report_gifs.render([{"name": "imp", "before": [], "after": ["scene.v0_E=27.0"]}], tmp_path,
                       simulate=fake_simulate(calls))
    assert [c[0] for c in calls] == [["scene.v0_E=27.0"]]
    assert sorted(p.name for p in folder.iterdir()) == ["after.gif", "before.gif"]


def test_failed_simulation_leaves_no_gif(tmp_path):
    def failing(overrides, work):
        raise SystemExit(1)

    with pytest.raises(SystemExit):
        report_gifs.render([GOOD], tmp_path, simulate=failing)
    assert not (tmp_path / "a" / "before.gif").exists()


def test_shipped_scenes_match_ablation_jobs():
    """Each entry improvement<k>_<scene> renders the same configs as the ablation jobs that
    scripts/report_tables.py compares for improvement <k>: one grid scene and pattern, before =
    that table's variant, after = all_on."""
    import ablation
    import gen_grid_jobs
    import report_tables

    grid = {s["scene"]: s for s in gen_grid_jobs.scenes()}
    for entry in report_gifs.load_list(report_gifs.DEFAULT_LIST):
        stem, scene = entry["name"].rsplit("_", 1)
        _, before, patterns = report_tables.TABLES[stem]
        matches = []
        for pattern in patterns:
            job = gen_grid_jobs.jobs([grid[scene]], *gen_grid_jobs.PATTERNS[pattern])[0]["set"]
            if (entry["before"] == job + list(ablation.VARIANTS[before])
                    and entry["after"] == job + list(ablation.VARIANTS[report_tables.AFTER])):
                matches.append(pattern)
        assert len(matches) == 1, entry["name"]


def test_case_scenes_compare_no_v2v_with_v2v_half_of_the_time():
    """Each qualitative case renders one scene twice: before = No V2V (pattern 0_100), after =
    V2V 50 % (50_50); every other override is the same."""
    import gen_grid_jobs

    cases = report_gifs.load_list(Path(report_gifs.__file__).resolve().parent / "report_case_gifs.json")
    comm = lambda pattern: [f"communication.on_time={t!r}" for t in gen_grid_jobs.PATTERNS[pattern][:1]] + \
        [f"communication.off_time={t!r}" for t in gen_grid_jobs.PATTERNS[pattern][1:]]
    for entry in cases:
        rest = [s for s in entry["before"] if not s.startswith("communication.")]
        assert entry["before"] == rest + comm("0_100"), entry["name"]
        assert entry["after"] == rest + comm("50_50"), entry["name"]

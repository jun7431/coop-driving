"""scripts/ablation.py: variant overrides, scene sampling, outcome counting."""
import json
import sys
from pathlib import Path

import pytest

from coop.config import load_config

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import ablation  # noqa: E402
import gen_grid_jobs  # noqa: E402

DELTAS = ("delta_p_x", "delta_v_x", "delta_p_y", "delta_v_y")
N_TEST = 20


def planner(variant):
    return load_config(list(ablation.VARIANTS[variant])).planner


def test_all_on_is_the_default_configuration():
    assert ablation.VARIANTS["all_on"] == ()


@pytest.mark.parametrize("variant, continuation, j_max, deltas_off", [
    ("off3", False, 3, False),
    ("off23", False, 1, False),
    ("off123", False, 1, True),
])
def test_each_variant_switches_off_exactly_its_changes(variant, continuation, j_max, deltas_off):
    default, p = load_config().planner, planner(variant)
    assert p.continuation is continuation
    assert p.fcp_j_max == j_max
    for name in DELTAS:
        assert getattr(p, name) == (ablation.OFF_TOL if deltas_off else getattr(default, name))
    switched = {"continuation", "fcp_j_max", *DELTAS}
    for name in default.__dataclass_fields__:
        if name not in switched:
            assert getattr(p, name) == getattr(default, name), name


def test_fcp_with_one_step_reproduces_the_former_a_c_d_targets():
    """fcp_j_max = 1 with delta_v = 3: targets v0 - 3, v0, v0 + 3 (former delta_v_D = delta_v_A = 3)."""
    p = planner("off23")
    assert (p.fcp_j_max, p.delta_v) == (1, 3.0)


@pytest.fixture(scope="module")
def generated(tmp_path_factory):
    out = tmp_path_factory.mktemp("ablation")
    ablation.write_jobs(out, N_TEST, ablation.SEED)
    return out


def test_sampling_is_reproducible_unique_and_inside_the_grid():
    first, again = ablation.sample(N_TEST, ablation.SEED), ablation.sample(N_TEST, ablation.SEED)
    assert first == again
    names = [s["scene"] for s in first]
    assert len(set(names)) == N_TEST
    grid = {s["scene"]: s for s in gen_grid_jobs.scenes()}
    assert all(grid[s["scene"]] == s for s in first)
    assert ablation.sample(N_TEST, ablation.SEED + 1) != first


def test_patterns_per_variant():
    """all_on: every pattern; off3: only patterns switching between cycles with and without
    communication; off23, off123: only the pattern with communication in every cycle
    (team 2026-12-07)."""
    always = [p for p, (_, off) in gen_grid_jobs.PATTERNS.items() if off == 0]
    switching = [p for p, (on, off) in gen_grid_jobs.PATTERNS.items() if on > 0 and off > 0]
    assert always == ["100_0"] and switching == ["75_25", "50_50", "25_75"]
    assert list(ablation.PATTERNS_OF["all_on"]) == list(gen_grid_jobs.PATTERNS)
    assert list(ablation.PATTERNS_OF["off3"]) == switching
    assert list(ablation.PATTERNS_OF["off23"]) == list(ablation.PATTERNS_OF["off123"]) == always
    assert len(ablation.batches()) == 5 + 3 + 1 + 1


def test_jobs_files_exist_only_for_the_batches_with_the_same_scenes_and_overrides(generated):
    scenes = json.loads((generated / "scenes.json").read_text())
    names = [s["scene"] for s in scenes]
    expected = {ablation.jobs_file(generated, v, p).name for v, p in ablation.batches()}
    assert {f.name for f in generated.glob("jobs_*.json")} == expected
    for variant, pattern in ablation.batches():
        base = gen_grid_jobs.jobs(scenes, *gen_grid_jobs.PATTERNS[pattern])
        jobs = json.loads(ablation.jobs_file(generated, variant, pattern).read_text())
        assert [j["name"] for j in jobs] == names
        assert [j["set"] for j in jobs] == [b["set"] + list(ablation.VARIANTS[variant]) for b in base]


def metrics(contact=None, fallback=None, departure=None, continuation=0):
    return {"summary": {"first_contact": {"E-O": None, "E-S": contact, "O-S": None},
                        "fallback_time": fallback,
                        "first_road_departure": {"E": None, "O": departure},
                        "continuation_cycles": continuation}}


def test_outcomes_are_counted_per_variant_and_pattern(generated):
    folder = generated / "off3" / "50_50"
    runs = {"a": metrics(), "b": metrics(contact=2.0, fallback=1.0), "c": metrics(departure=3.0),
            "d": metrics(fallback=0.5, continuation=4)}
    for name, data in runs.items():
        (folder / name).mkdir(parents=True)
        (folder / name / "metrics.json").write_text(json.dumps(data))
    rows = ablation.summarize(generated)
    assert len(rows) == 1
    row = rows[0]
    assert (row["pattern"], row["variant"], row["jobs"], row["runs"]) == ("50_50", "off3", N_TEST, 4)
    assert (row["contact"], row["fallback"], row["departure"], row["clean"]) == (1, 2, 1, 1)
    assert row["continuation_cycles_mean"] == 1.0
    assert (generated / "summary.csv").exists()

"""scripts/gen_grid_jobs.py: the scene grid of scenario.tex Sec. 4 under the patterns of simulation.tex Sec. 1."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from coop.config import load_config

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import gen_grid_jobs  # noqa: E402
import run_batch  # noqa: E402

# scenario.tex Sec. 4: (first, last, step, number of values)
GRID = {"v0_E": (25.0, 30.0, 1.0, 6), "v0_O": (25.0, 40.0, 1.0, 16),
        "D_O": (-100.0, 100.0, 10.0, 21), "D_obs": (100.0, 250.0, 10.0, 16)}
N_SCENES = 32256
# simulation.tex Sec. 1: (T_on, T_off) [s]
PATTERNS = [(4.0, 0.0), (3.0, 1.0), (2.0, 2.0), (1.0, 3.0), (0.0, 4.0)]


@pytest.fixture(scope="module")
def generated(tmp_path_factory):
    out = tmp_path_factory.mktemp("grid")
    assert gen_grid_jobs.main(["--out", str(out)]) == 0
    return out


def test_scenes_are_every_combination_of_the_grid(generated):
    scenes = json.loads((generated / "scenes.json").read_text())
    assert len(scenes) == N_SCENES
    for key, (first, last, step, count) in GRID.items():
        values = sorted({s[key] for s in scenes})
        assert len(values) == count
        np.testing.assert_allclose(values, first + step * np.arange(count))
        assert values[-1] == last
    combos = {tuple(s[key] for key in GRID) for s in scenes}
    assert len(combos) == N_SCENES
    assert {s["v_obs"] for s in scenes} == {0.0}


def test_one_jobs_file_per_pattern_with_the_same_scenes(generated):
    scenes = json.loads((generated / "scenes.json").read_text())
    files = sorted(generated.glob("jobs_*.json"))
    assert len(files) == len(PATTERNS)
    patterns = []
    for path in files:
        jobs = run_batch.load_jobs(path)
        assert [j["name"] for j in jobs] == [s["scene"] for s in scenes]
        times = {tuple(o for o in j["set"] if o.startswith("communication.")) for j in jobs}
        assert len(times) == 1
        values = dict(o.split("=", 1) for o in times.pop())
        patterns.append((float(values["communication.on_time"]), float(values["communication.off_time"])))
        for job, scene in zip(jobs, scenes):
            scene_set = {o for o in job["set"] if o.startswith("scene.")}
            assert scene_set == {f"scene.{k}={scene[k]!r}" for k in (*GRID, "v_obs")}
    assert sorted(patterns) == sorted(PATTERNS)


def test_corner_scenes_load_into_the_config(generated):
    for path in generated.glob("jobs_*.json"):
        jobs = run_batch.load_jobs(path)
        for job in (jobs[0], jobs[-1]):
            config = load_config(job["set"])
            values = dict(o.split("=", 1) for o in job["set"])
            assert config.scene.D_obs == float(values["scene.D_obs"])
            assert config.communication.on_time == float(values["communication.on_time"])
            assert config.communication.off_time == float(values["communication.off_time"])

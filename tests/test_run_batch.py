"""scripts/run_batch.py: parallel runs reproduce serial runs; reruns skip; bad input stops early."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from coop.config import load_config
from coop.simulation import run_simulation

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import run_batch  # noqa: E402

SHORT = "scene.T_sim=1.0"
JOBS = [{"name": "base", "set": []},
        {"name": "O_ahead", "set": ["scene.D_O=20.0", "scene.v0_O=33.0"]}]


def write_jobs(tmp_path, jobs):
    path = tmp_path / "jobs.json"
    path.write_text(json.dumps(jobs))
    return path


def read_log(out):
    return [json.loads(line) for line in (out / run_batch.LOG_NAME).read_text().splitlines()]


def test_parallel_batch_matches_serial_runs(tmp_path):
    out = tmp_path / "batch"
    code = run_batch.main([str(write_jobs(tmp_path, JOBS)), "--out", str(out),
                           "--workers", "2", "--set", SHORT])
    assert code == 0
    log = read_log(out)
    assert [r["event"] for r in log] == ["start", "job", "job", "end"]
    assert {r["name"] for r in log if r["event"] == "job"} == {"base", "O_ahead"}
    assert not list(out.glob(f"{run_batch.PARTIAL_PREFIX}*"))
    for job in JOBS:
        serial = run_simulation(load_config([SHORT, *job["set"]])).steps.arrays()
        with np.load(out / job["name"] / "steps.npz") as saved:
            for key, value in serial.items():
                np.testing.assert_array_equal(saved[key], value, err_msg=f"{job['name']}:{key}")
        metrics = json.loads((out / job["name"] / "metrics.json").read_text())
        assert metrics["config"]["scene"]["T_sim"] == 1.0


def test_rerun_skips_existing_folders(tmp_path):
    jobs = write_jobs(tmp_path, JOBS[:1])
    out = tmp_path / "batch"
    assert run_batch.main([str(jobs), "--out", str(out), "--workers", "1", "--set", SHORT]) == 0
    before = (out / "base" / "steps.npz").stat().st_mtime_ns
    assert run_batch.main([str(jobs), "--out", str(out), "--workers", "1", "--set", SHORT]) == 0
    assert (out / "base" / "steps.npz").stat().st_mtime_ns == before
    starts = [r for r in read_log(out) if r["event"] == "start"]
    assert [s["skipped_existing"] for s in starts] == [0, 1]
    assert sum(r["event"] == "job" for r in read_log(out)) == 1


@pytest.mark.parametrize("jobs", [
    [{"name": "a", "set": ["scene.no_such_key=1"]}],
    [{"name": "a"}, {"name": "a"}],
    [{"name": "../escape"}],
    [{"name": "a", "extra": 1}],
    [],
])
def test_invalid_jobs_stop_before_any_run(tmp_path, jobs):
    out = tmp_path / "batch"
    with pytest.raises(SystemExit):
        run_batch.main([str(write_jobs(tmp_path, jobs)), "--out", str(out), "--set", SHORT])
    assert not out.exists()

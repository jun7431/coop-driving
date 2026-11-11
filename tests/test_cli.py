"""CLI: the v3 closed-loop run and the self-contained Kit scene."""
import json

import numpy as np
import pytest
from PIL import Image

from coop.cli import main, next_episode_dir
from coop.sim.scenario import save_scenario

SHORT = ["--set", "scene.T_sim=1.0"]


def test_check_prints_initial_state(capsys):
    main(["check"])
    out = capsys.readouterr().out
    assert "E: p_x=0, p_y=0, v=30" in out and "Simulation ready" in out


def test_simulate_writes_outputs_and_figures(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "run"
    main(["simulate", *SHORT, "--gif", "--out", str(out)])
    assert "Saved results" in capsys.readouterr().out
    metrics = json.loads((out / "metrics.json").read_text())
    assert metrics["config"]["scene"]["T_sim"] == 1.0
    assert len(json.loads((out / "cycles.json").read_text())) == 10
    with np.load(out / "steps.npz") as z:
        assert z["E"].shape == (101, 4) and z["planned"].shape == (10, 2, 51, 2)
        assert z["candidates"].shape[:2] == (10, 2) and z["candidates"].shape[3:] == (51, 2)
        cycles = json.loads((out / "cycles.json").read_text())
        for k, cycle in enumerate(cycles):
            if cycle["fallback"]:
                continue
            for j, name in enumerate(("E", "O")):
                for s, cand in enumerate(cycle["candidates"][name]):
                    assert np.isnan(z["candidates"][k, j, s]).any() != cand["feasible"]
                    if cand["label"] == cycle["decision"]["pair"][j]:
                        np.testing.assert_array_equal(z["candidates"][k, j, s], z["planned"][k, j])
    for name in ("scene.png", "states.png", "decisions.png", "episode.gif", "candidates.gif"):
        with Image.open(out / name) as image:
            assert image.width > 0
            image.verify()


@pytest.mark.parametrize("options", [["--set", "typo.key=1"], ["--set", "scene.typo=1"],
                                     ["--set", "scene.v0_E=99"], ["--token", "x"]])
def test_invalid_options_are_rejected_without_outputs(tmp_path, options):
    out = tmp_path / "run"
    with pytest.raises(SystemExit) as error:
        main(["simulate", *options, "--out", str(out)])
    assert error.value.code == 2
    assert not out.exists()


def test_non_empty_output_directory_is_rejected(tmp_path):
    out = tmp_path / "run"
    out.mkdir()
    (out / "keep.txt").write_text("old")
    with pytest.raises(SystemExit) as error:
        main(["simulate", *SHORT, "--out", str(out)])
    assert error.value.code == 2
    assert [p.name for p in out.iterdir()] == ["keep.txt"]


def test_next_episode_dir_numbers_after_the_largest_existing(tmp_path):
    root = tmp_path / "outputs"
    assert next_episode_dir(root) == root / "ep1"
    for name in ("ep1", "ep3", "episode", "ep2x"):
        (root / name).mkdir(parents=True)
    (root / "ep9").write_text("not a directory")
    assert next_episode_dir(root) == root / "ep4"


def test_simulate_without_out_writes_to_next_episode_dir(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    monkeypatch.chdir(tmp_path)
    (tmp_path / "outputs" / "ep1").mkdir(parents=True)
    (tmp_path / "outputs" / "ep1" / "keep.txt").write_text("old")
    main(["simulate", *SHORT])
    capsys.readouterr()
    assert (tmp_path / "outputs" / "ep2" / "metrics.json").exists()
    assert [p.name for p in (tmp_path / "outputs" / "ep1").iterdir()] == ["keep.txt"]


@pytest.mark.parametrize("option", [["--plan"], ["--replan"], ["--demo", "combined"],
                                    ["--action-v1", "0", "0"]])
def test_removed_demo_options_are_rejected(tmp_path, option):
    with pytest.raises(SystemExit) as error:
        main(["simulate", *option, "--out", str(tmp_path / "run")])
    assert error.value.code == 2


def test_unsupported_selection_stops_with_error(tmp_path, capsys):
    out = tmp_path / "run"
    with pytest.raises(SystemExit) as error:
        main(["simulate", "--set", "scene.lane_O=2", "--set", "scene.D_O=20.0", *SHORT,
              "--out", str(out)])
    assert error.value.code == 1
    assert "OAP-OAP" in capsys.readouterr().err
    assert not out.exists()


@pytest.mark.ai_expected
def test_kit_check_and_simulate_remain_compatible(tmp_path, make_env, capsys):
    proc = make_env(steps=5).bank.procs[0]
    data = tmp_path / "data"
    data.mkdir()
    save_scenario(data / "straight.npz", proc.meta, proc.ego_kin, proc.ego_size, proc.route,
                  proc.agents, proc.agents_valid, proc.agents_size, proc.agents_type,
                  proc.lanes, proc.lanes_len, proc.raster, proc.raster_origin, proc.raster_res)
    args = ["--scenario", "kit", "--data", str(data), "--token", "straight"]
    main(["check", *args])
    assert "obs=(1, 271)" in capsys.readouterr().out
    out = tmp_path / "run"
    main(["simulate", *args, "--out", str(out)])
    metadata = json.loads((out / "metrics.json").read_text())
    assert metadata["scenario"] == "kit"
    assert not metadata["metrics"]["collision"]
    assert "score" in metadata["metrics"]  # original Kit-only output is preserved
    with np.load(out / "trajectory.npz", allow_pickle=False) as z:
        assert z.files == ["states"]
        assert z["states"].shape == (5, 4)

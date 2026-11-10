"""CLI integration tests using temporary outputs and a self-contained Kit scene."""
import json

import numpy as np
import pytest
from PIL import Image

from coop.cli import main
from coop.sim.scenario import save_scenario
from coop.v3_scene import DEFAULT_CONFIG


@pytest.mark.ai_expected
def test_v3_cli_records_both_vehicles_inputs_and_renders(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    config = tmp_path / "scene.toml"
    config.write_bytes(DEFAULT_CONFIG.read_bytes())
    main(["check", "--set", "randomization.enabled=false", "--config", str(config), "--set", "v1=0"])
    assert "two independently controlled vehicles" in capsys.readouterr().out
    out = tmp_path / "run"
    main(["simulate", "--set", "randomization.enabled=false", "--config", str(config), "--set", "T_demo=0.2",
          "--action-v2", "-1", "0", "--gif", "--out", str(out)])
    metadata = json.loads((out / "metrics.json").read_text())
    assert metadata["parameters"]["T_demo"] == 0.2
    assert {"score", "return", "progress_ratio"}.isdisjoint(metadata["metrics"])
    with np.load(out / "trajectory.npz", allow_pickle=False) as z:
        assert z["vehicle_ids"].tolist() == ["V1", "V2"]
        assert np.all(z["vehicles"][:, 0, 3] == 30)
        assert z["vehicles"][-1, 1, 3] < 35
        assert np.all(z["inputs"][:, 1, 0] == -6)
        assert len(z["input_time"]) + 1 == len(z["time"])
        assert z["vehicles"][-1, 1, 3] == metadata["final_state"]["vehicles"][1]["v"]
    for name in ("initial_scene.png", "final_scene.png", "episode.gif"):
        with Image.open(out / name) as image:
            assert image.width > 0 and image.height > 0
            image.verify()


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


def test_cli_rejects_unknown_config_without_outputs(tmp_path):
    out = tmp_path / "run"
    with pytest.raises(SystemExit) as error:
        main(["simulate", "--set", "randomization.enabled=false", "--set", "typo=1", "--out", str(out)])
    assert error.value.code == 2
    assert not out.exists()


@pytest.mark.ai_expected
def test_two_second_v2_braking_releases_input_and_continues_to_obstacle(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "run"
    main(["simulate", "--set", "randomization.enabled=false", "--set", "T_demo=15", "--action-v2", "-1", "0",
          "--action-v2-duration", "2", "--out", str(out)])
    metadata = json.loads((out / "metrics.json").read_text())
    assert metadata["input_override_durations"] == {"V1": None, "V2": 2.0}
    assert metadata["metrics"]["duration"] > 2
    assert metadata["metrics"]["collision_pairs"] == [["V1", "accident"]]
    with np.load(out / "trajectory.npz", allow_pickle=False) as z:
        braking = z["input_time"] < 2
        assert np.all(z["inputs"][braking, 1, 0] == -6)
        assert np.all(z["inputs"][~braking, 1] == 0)
        assert np.all(z["inputs"][:, 0] == 0)
        assert np.all(z["vehicles"][:, 0, 3] == 30)
        released = z["time"] >= 2
        np.testing.assert_allclose(z["vehicles"][released, 1, 3], 23, atol=1e-3)
        assert z["vehicles"][-1, 0, 0] >= metadata["initial_state"]["accident"]["s"] - 4.5


@pytest.mark.ai_expected
@pytest.mark.parametrize("vehicle", ["v1", "v2"])
def test_zero_duration_uses_zero_input_immediately(tmp_path, monkeypatch, vehicle):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "run"
    main(["simulate", "--set", "randomization.enabled=false", "--set", "T_demo=0.02", f"--action-{vehicle}", "-1", "0",
          f"--action-{vehicle}-duration", "0", "--out", str(out)])
    with np.load(out / "trajectory.npz", allow_pickle=False) as z:
        assert np.all(z["inputs"] == 0)


@pytest.mark.parametrize("options", [
    ["--action-v2-duration", "2"],
    ["--action-v2", "-1", "0", "--action-v2-duration", "-1"],
    ["--action-v2", "-1", "0", "--action-v2-duration", "nan"],
    ["--action-v2", "-1", "0", "--action-v2-duration", "0.015"],
])
def test_invalid_duration_is_rejected_before_output(tmp_path, options):
    out = tmp_path / "run"
    with pytest.raises(SystemExit) as error:
        main(["simulate", "--set", "randomization.enabled=false", *options, "--out", str(out)])
    assert error.value.code == 2
    assert not out.exists()


@pytest.mark.ai_expected
def test_tracking_cli_saves_references_metrics_and_comparison_plots(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "tracking"
    main(["simulate", "--set", "randomization.enabled=false", "--demo", "combined", "--set", "T_demo=0.2",
          "--set", "tracking.speed_kp=1.5", "--gif", "--out", str(out)])
    metadata = json.loads((out / "metrics.json").read_text())
    assert metadata["tracking_parameters"]["speed_kp"] == 1.5
    metrics = metadata["metrics"]["tracking"]
    assert not metrics["reference_complete"]
    # A short episode may track its current reference well without reaching 20 m/s.
    assert metrics["V2"]["final_speed_error_mps"] > 10
    assert metrics["V2"]["final_reference_speed_error_mps"] < 0.1
    with np.load(out / "trajectory.npz", allow_pickle=False) as z:
        assert z["reference_states"].shape == z["vehicles"].shape
        np.testing.assert_allclose(z["speed_error"], z["vehicles"][:, :, 3] - z["reference_states"][:, :, 3])
        assert z["path_error"].shape == z["vehicles"].shape[:2]
    for name in ("tracking.png", "tracking_errors.png", "episode.gif"):
        with Image.open(out / name) as image:
            image.verify()

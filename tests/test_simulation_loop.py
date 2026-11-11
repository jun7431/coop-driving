"""Closed-loop simulation: properties stated in simulation.tex and scenario.tex Sec. 4."""
import json
import warnings

import numpy as np
import pytest

from coop.config import load_config
from coop.cooperation import UnsupportedSelection
from coop.simulation import run_simulation, save_outputs, summary


@pytest.fixture(scope="module")
def default_run():
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)          # cvxpy "may be inaccurate"
        return run_simulation(load_config())


@pytest.fixture(scope="module")
def fallback_run():
    """S 20 m ahead of E: no candidate of E is feasible, so F is empty at t = 0."""
    return run_simulation(load_config(["scene.D_obs=20.0", "scene.T_sim=8.0"]))


def test_log_layout(default_run):
    config = default_run.config
    a = default_run.steps.arrays()
    n_steps = round(config.scene.T_sim / config.scene.dt_sim)
    assert a["t"].shape == (n_steps + 1,) and a["t"][-1] == pytest.approx(config.scene.T_sim)
    for name in ("E", "O"):
        assert a[name].shape == (n_steps + 1, 4)
    assert a["S"].shape == (n_steps + 1, 3)
    assert a["command_raw"].shape == a["command_clipped"].shape == (n_steps, 2, 2)
    assert a["contact"].shape == (n_steps + 1, 3) and a["road_departure"].shape == (n_steps + 1, 2)
    assert len(default_run.cycles) == round(config.scene.T_sim / config.planner.h)
    for cycle in default_run.cycles:
        assert {"modes", "candidates", "decision", "fallback"} <= cycle.keys()


def test_cycles_start_every_planning_period(default_run):
    h = default_run.config.planner.h
    assert [c["t"] for c in default_run.cycles] == pytest.approx([m * h for m in range(150)])


def test_selected_pair_is_always_collision_free(default_run):
    for cycle in default_run.cycles:
        decision = cycle["decision"]
        assert list(decision["pair"]) in decision["F"]
        modes = cycle["modes"]
        feasible = {n: {c["label"] for c in cycle["candidates"][n] if c["feasible"]} for n in "EO"}
        assert decision["pair"][0] in feasible["E"] and decision["pair"][1] in feasible["O"]
        assert modes["E"] in ("FCP", "OAP") and modes["O"] in ("FCP", "OAP")


def test_no_contact_in_default_scene(default_run):
    """scenario.tex Sec. 4 Commitment: no contact between E, O, S, judged on driven states."""
    a = default_run.steps.arrays()
    assert not a["contact"].any()
    assert not a["road_departure"].any()


def test_mode_switch_when_E_enters_lane_1(default_run):
    """scenario.tex Sec. 3: OAP while S is ahead in lane 2, FCP once p_y^E > W_lane/2."""
    W = default_run.config.scene.W_lane
    E = default_run.steps.arrays()["E"]
    steps = round(default_run.config.planner.h / default_run.config.scene.dt_sim)
    for cycle in default_run.cycles:
        p_y = E[cycle["cycle"] * steps, 1]
        assert cycle["modes"]["E"] == ("FCP" if p_y > W / 2 else "OAP")
        assert cycle["modes"]["O"] == "FCP"


def test_same_configuration_reproduces_the_run(default_run):
    """scenario.tex Sec. 4 Commitment: same config -> same selected pairs and states."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        again = run_simulation(load_config())
    a, b = default_run.steps.arrays(), again.steps.arrays()
    for name in a:
        np.testing.assert_array_equal(a[name], b[name])
    assert [c["decision"]["pair"] for c in default_run.cycles] == [c["decision"]["pair"] for c in again.cycles]


def test_fallback_is_kept_until_the_end(fallback_run):
    """simulation.tex step 4: no more planning; both vehicles brake to rest on the lane
    centre fixed at entry (team Q8) and stay there."""
    cycles = fallback_run.cycles
    assert cycles[0]["decision"]["fallback"] and fallback_run.fallback_time == 0.0
    assert all(c["fallback"] for c in cycles)
    assert all("decision" not in c for c in cycles[1:])               # no planning after entry
    a = fallback_run.steps.arrays()
    scene, P = fallback_run.config.scene, fallback_run.config.planner
    for name, lane in (("E", scene.lane_E), ("O", scene.lane_O)):
        v = a[name][:, 3]
        assert np.all(np.diff(v) <= 1e-9)                               # never speeds up
        stop = getattr(scene, f"v0_{name}") / P.a_x_max
        # At rest: the PD term -k_v v decays the speed toward 0 without crossing it.
        assert np.all(v[a["t"] >= stop + 0.5] <= 1e-9)
        assert np.allclose(a[name][:, 1], scene.lane_center(lane), atol=1e-6)


def test_oap_oap_stops_the_run():
    config = load_config(["scene.lane_O=2", "scene.D_O=20.0", "scene.T_sim=0.1"])
    with pytest.raises(UnsupportedSelection):
        run_simulation(config)


def test_outputs_are_written_to_a_new_directory(default_run, tmp_path):
    out = tmp_path / "run"
    save_outputs(default_run, out)
    metrics = json.loads((out / "metrics.json").read_text())
    assert metrics["summary"] == json.loads(json.dumps(summary(default_run)))
    assert metrics["config"]["scene"]["T_sim"] == 15.0
    assert len(json.loads((out / "cycles.json").read_text())) == 150
    with np.load(out / "steps.npz") as z:
        assert z["E"].shape == default_run.steps.arrays()["E"].shape
    with pytest.raises(FileExistsError):
        save_outputs(default_run, out)

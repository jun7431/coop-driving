"""Independent geometry examples, selection invariants and one-shot execution."""
from dataclasses import replace
import itertools
import json

import numpy as np
from PIL import Image
import pytest
import torch

from coop.cli import main
from coop.feasibility import (RuntimeSafetyMonitor, check_execution, check_trajectories, occupied_lanes,
                                   pair_gap, sat_margin)
from coop.planning import (SelectedReferences, evaluate_messages, plan_once,
                                select_combination, vehicle_cost)
from coop.sim.geometry import obb_overlap
from coop.tracking import TrackingController
from coop.v3_env import V3Env
from coop.v3_rollout import run_simulation
from coop.v3_scene import configure_pipeline


def setup():
    scene, tracking, config = configure_pipeline(["randomization.enabled=false"])
    return scene, tracking, config, V3Env(scene).get_state()


def test_numpy_sat_matches_existing_kit_for_rotated_bodies():
    rng = np.random.default_rng(12)
    a, b = rng.normal(size=(2, 300, 4)) * [5, 3, 2, 0]
    expected = obb_overlap(*torch.tensor(a[:, :3], dtype=torch.float32).T, 4.5, 1.8,
                           *torch.tensor(b[:, :3], dtype=torch.float32).T, 4.5, 1.8).numpy()
    np.testing.assert_array_equal(sat_margin(a, b, (4.5, 1.8), (4.5, 1.8)) <= 0, expected)


@pytest.mark.ai_expected
@pytest.mark.parametrize("violation", ["collision:V1:V2", "collision:V1:accident", "road:V1",
                                       "safety_gap:V1:V2", "acceleration:V1", "lateral_acceleration:V1",
                                       "speed:V1", "curvature:V1"])
def test_constraints_reject_simple_counterexamples(violation):
    scene, _, config, world = setup()
    time = np.linspace(0, 1, 101)
    states = np.tile([[0, 0, 0, 10], [-100, 3.5, 0, 10]], (len(time), 1, 1)).astype(float)
    assert check_trajectories(time, states, world, scene, config).report["feasible"]
    if violation == "collision:V1:V2":
        states[:, 1] = states[:, 0]
    elif violation == "collision:V1:accident":
        states[:, 0, 0] = scene.accident_s
    elif violation == "road:V1":
        states[:, 0, 1] = 5
    elif violation == "safety_gap:V1:V2":
        states[:, 1] = [14, 0, 0, 10]  # disjoint bodies but insufficient headway
    elif violation == "acceleration:V1":
        states[:, 0, 3] = 10 + 4*time
    elif violation == "lateral_acceleration:V1":
        states[:, 0, 0] = 25*np.sin(.4*time)
        states[:, 0, 1] = 25*(1-np.cos(.4*time))
        states[:, 0, 2] = .4*time
    elif violation == "speed:V1":
        states[:, 0, 3] = 36
    else:
        states[:, 0, 2] = 6*time
    checked = check_trajectories(time, states, world, scene, config)
    assert not checked.report["feasible"]
    assert violation in {v["constraint"] for v in checked.report["violations"]}
    assert checked.report["constraints"][violation]["minimum_margin"] < 0


@pytest.mark.ai_expected
def test_first_violation_and_minimum_margin_have_physical_units():
    scene, _, config, world = setup()
    time = np.array([0., 1., 2.])
    states = np.tile([[0, 0, 0, 10], [25, 0, 0, 0]], (3, 1, 1)).astype(float)
    states[:, 0, 0] = [0, 10, 20]
    result = check_trajectories(time, states, world, scene, config)
    gap = result.report["constraints"]["safety_gap:V1:V2"]
    assert gap["first_violation_time"] == 1
    assert gap["minimum_margin"] == pytest.approx(-12.5)
    assert gap["unit"] == "m"
    assert result.report["first_violation_time"] == 1


@pytest.mark.ai_expected
def test_occupied_lanes_include_body_crossing_and_gap_recomputes_follower():
    _, _, config, world = setup()
    a = np.array([[0, d, 0, 10] for d in (0, .85, 1, 2, 3.5)])
    lanes = occupied_lanes(a, (4.5, 1.8), world.road)
    assert lanes[0].tolist() == [False, True, False]
    assert lanes[2].tolist() == [True, True, False]
    assert lanes[-1].tolist() == [True, False, False]
    a = np.array([[0, 0, 0, 10], [10, 0, 0, 10], [20, 0, 0, 10]])
    b = np.array([[20, 0, 0, 5], [10, 0, 0, 5], [0, 0, 0, 5]])
    gap, required, shared = pair_gap(a, b, (4.5, 1.8), (4.5, 1.8), world.road, config)
    np.testing.assert_allclose(gap, [15.5, -4.5, 15.5])
    np.testing.assert_allclose(required, [13, 13, 9])
    assert shared.all()


@pytest.mark.ai_expected
def test_cost_formula_rewards_progress_speed_and_penalizes_comfort_lane_error():
    time = np.array([0., 1., 2.])
    states = np.array([[0, 0, 0, 10], [10, 0, 0, 10], [20, 2, 0, 10]])
    features, cost = vehicle_cost(time, states, np.ones(3)*2, 0, [2, 3, 4, 5])
    assert features == {"progress": 20, "final_speed": 10,
                        "acceleration_squared_integral": 8, "terminal_lane_error_squared": 4}
    assert cost == -40-30+32+20
    faster = states.copy()
    faster[-1, 0] += 1
    faster[-1, 3] += 1
    assert vehicle_cost(time, faster, np.ones(3)*2, 0, [2, 3, 4, 5])[1] < cost
    assert vehicle_cost(time, states, np.zeros(3), 2, [2, 3, 4, 5])[1] < cost


def test_minimum_feasible_cost_lexicographic_ties_and_all_infeasible():
    rows = [
        dict(v1_id="unsafe", v2_id="unsafe", combined_cost=-100, feasible=False),
        dict(v1_id="z", v2_id="a", combined_cost=2, feasible=True),
        dict(v1_id="a", v2_id="z", combined_cost=2+5e-10, feasible=True),
        dict(v1_id="b", v2_id="b", combined_cost=3, feasible=True),
    ]
    for permutation in itertools.permutations(rows):
        assert select_combination(permutation, 1e-9) == ("a", "z")
        assert select_combination(permutation, 0) == ("z", "a")
    assert select_combination([dict(row, feasible=False) for row in rows], 1e-9) is None


@pytest.mark.ai_expected
def test_candidate_count_is_extensible_and_message_order_independent():
    scene, tracking, config, world = setup()
    extra = replace(config.v1_candidates[0], id="third", lane_change_start=1)
    config = replace(config, v1_candidates=(*config.v1_candidates, extra))
    plan = plan_once(scene, tracking, config, world)
    assert len(plan.rows) == 6
    permuted = tuple(replace(m, candidates=tuple(reversed(m.candidates))) for m in reversed(plan.messages))
    again = evaluate_messages(scene, config, world, plan.time, permuted)
    assert again.selected == plan.selected
    assert again.rows == plan.rows
    refs = SelectedReferences(scene, tracking, again)
    assert refs.vehicles[0].states[0, 0] == world.vehicles[0].s
    assert refs.vehicles[1].states[0, 0] == world.vehicles[1].s


@pytest.mark.ai_expected
def test_delayed_candidate_uses_straight_lane_before_start_and_feedback_after():
    scene, tracking, config, world = setup()
    plan = plan_once(scene, tracking, config, world)
    plan.selected = ("yield", "yield")  # deliberate tracking unit test, not a planner selection
    refs = SelectedReferences(scene, tracking, plan)
    start = config.v1_candidates[1].lane_change_start
    assert np.all(refs.vehicles[0].states[refs.vehicles[0].time <= start, 1] == 0)
    controller = TrackingController(refs)
    speed = float(refs.vehicles[0].profile.sample(start-.1)[0])
    car = replace(world.vehicles[0], s=100, v=speed)
    current = replace(world, time=start-.1, vehicles=(car, world.vehicles[1]))
    assert controller(current)[0, 1] == 0  # no lookahead anticipation before delayed start
    assert controller(replace(current, time=start+.1))[0, 1] > 0
    result = run_simulation(V3Env(scene), controller)
    assert np.all(result.arrays["inputs"][result.arrays["input_time"] < start, 0, 1] == 0)
    assert result.final_state.vehicles[0].d == pytest.approx(scene.W, abs=.01)
    assert result.final_state.vehicles[0].v == pytest.approx(config.v1_slow, abs=.001)
    assert not result.metrics["collision"] and not result.metrics["offroad"]


@pytest.mark.ai_expected
def test_runtime_safety_monitor_observes_during_run_and_includes_terminal_state():
    scene, _, config, _ = setup()
    scene = replace(scene, T_demo=.02, lane2=2)
    config = replace(config, min_gap=1000)
    env = V3Env(scene)
    monitor = RuntimeSafetyMonitor(config)
    def controller(state):
        assert monitor.times[-1] == state.time
        assert monitor.first_violations["safety_gap:V1:V2"] == 0
        return np.zeros((2, 2))
    result = run_simulation(env, controller, observer=monitor)
    check_execution(result, scene, config, monitor)
    np.testing.assert_array_equal(monitor.times, result.arrays["time"])
    assert result.metrics["runtime_checks"]["online_safety_monitor"]["sample_count"] == 3


def test_nonfinite_acceleration_is_rejected_instead_of_hidden_as_inactive():
    scene, _, config, world = setup()
    states = np.array([[[0, 0, 0, 10], [-100, 3.5, 0, 10]]])
    with pytest.raises(ValueError, match="acceleration diagnostics"):
        check_trajectories([0], states, world, scene, config, acceleration=np.array([[np.nan, 0]]))


@pytest.mark.ai_expected
def test_planned_and_actual_violations_are_kept_separate():
    scene, tracking, config, _ = setup()
    scene = replace(scene, T_demo=.1)
    env = V3Env(scene)
    result = run_simulation(env, lambda state: [[0, 0], [0, 0]])
    # Different lanes: small normal gap inactive. Make the diagnostic gap huge
    # and move the recorded V2 to the same lane without changing env collision log.
    result.arrays["vehicles"][:, 1, 1] = 0
    check_execution(result, scene, replace(config, min_gap=1000))
    assert not result.metrics["collision"]
    assert not result.metrics["runtime_checks"]["feasible"]
    assert result.metrics["runtime_checks"]["constraints"]["safety_gap:V1:V2"]["first_violation_time"] == 0


@pytest.mark.ai_expected
def test_plan_cli_records_selected_execution_and_images(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path/"mpl"))
    out = tmp_path/"selected"
    main(["simulate", "--set", "randomization.enabled=false", "--plan",
          "--set", "T_demo=0.2", "--set", "planning.horizon=0.2",
          "--gif", "--out", str(out)])
    decision = json.loads((out/"selection.json").read_text())
    metadata = json.loads((out/"metrics.json").read_text())
    assert decision["status"] == "SELECTED"
    assert sum(row["selected"] for row in decision["combinations"]) == 1
    assert metadata["execution_performed"]
    assert metadata["selected_candidates"] == decision["selected"]
    assert "runtime_checks" in metadata["metrics"]
    assert metadata["metrics"]["runtime_checks"]["online_safety_monitor"]["sample_count"] == 21
    with np.load(out/"trajectory.npz") as arrays:
        assert arrays["runtime_pair_gap"].shape == (21, 3)
        assert len(arrays["inputs"]) == 20
    for name in ("candidate_comparison.png", "tracking.png", "gaps.png", "fig_st.png", "episode.gif"):
        with Image.open(out/name) as image:
            image.verify()


def test_all_infeasible_never_steps_or_runs_controller(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path/"mpl"))
    monkeypatch.setattr(V3Env, "step", lambda *args: pytest.fail("infeasible plan must not execute"))
    out = tmp_path/"infeasible"
    main(["simulate", "--set", "randomization.enabled=false", "--plan",
          "--set", "planning.min_gap=10000", "--gif", "--out", str(out)])
    decision = json.loads((out/"selection.json").read_text())
    assert decision["status"] == "INFEASIBLE" and decision["selected"] is None
    assert not any(row["feasible"] for row in decision["combinations"])
    for name in ("metrics.json", "trajectory.npz", "episode.gif"):
        assert not (out/name).exists()
    assert (out/"candidate_comparison.png").exists()


def test_unconstructible_reference_is_rejected_without_substitution():
    scene, tracking, config, _ = setup()
    scene = replace(scene, v1=0)
    env = V3Env(scene)
    config = replace(config, v1_candidates=(replace(config.v1_candidates[0], target_speed=0),))
    result = plan_once(scene, tracking, config, env.get_state())
    assert result.status == "INFEASIBLE"
    assert all(row["violations"][0]["constraint"] == "reference_generation" for row in result.rows)


@pytest.mark.ai_expected
def test_slow_candidate_never_silently_accelerates_from_below_slow_speed():
    scene, tracking, config, _ = setup()
    scene = replace(scene, v2=0)
    result = plan_once(scene, tracking, config, V3Env(scene).get_state())
    v2 = {c.id: c for c in result.messages[1].candidates}
    assert v2["progress"].error is None
    assert np.all(v2["progress"].states[:, 3] == 0)
    assert "cannot accelerate" in v2["yield"].error
    assert all(not row["feasible"] for row in result.rows if row["v2_id"] == "yield")


@pytest.mark.ai_expected
def test_config_can_override_candidates_and_legacy_scene_remains_supported(tmp_path):
    scene, tracking, config = configure_pipeline([
        "randomization.enabled=false", "planning.v1_candidates.1.lane_change_start=6", "planning.v2_slow=0"])
    assert config.v1_candidates[1].lane_change_start == 6
    assert config.v2_slow == 0
    old = tmp_path/"old.toml"
    from coop.v3_scene import DEFAULT_CONFIG
    old.write_text(DEFAULT_CONFIG.read_text().split("[tracking]")[0])
    expected = configure_pipeline(["randomization.enabled=false"])[2]
    assert configure_pipeline(["randomization.enabled=false"], config_path=old)[2] == expected


@pytest.mark.parametrize("override", ["planning.typo=1", "planning.eval_dt=0", "planning.min_gap=-1",
                                       "planning.v1_candidates=[]", "planning.v2_candidates.0.id=\"a b\"",
                                       "planning.v1_candidates.1.decel=0", "planning.v1_candidates.-1.decel=2"])
def test_invalid_planning_configuration_is_rejected(override):
    with pytest.raises(ValueError):
        configure_pipeline(["randomization.enabled=false", override])


@pytest.mark.parametrize("options", [["--action-v1", "0", "0"], ["--set", "T_demo=16"], ["--demo", "combined"]])
def test_plan_cli_rejects_ambiguous_or_unevaluated_execution(tmp_path, options):
    with pytest.raises(SystemExit) as error:
        main(["simulate", "--set", "randomization.enabled=false", "--plan", *options, "--out", str(tmp_path/"run")])
    assert error.value.code == 2
    assert not (tmp_path/"run").exists()

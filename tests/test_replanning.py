"""State/time continuity, nonzero yaw, ongoing actions and failure branches."""
from dataclasses import replace
import json

import numpy as np
from PIL import Image
import pytest

from coop.cli import main
from coop.feasibility import RuntimeSafetyMonitor, check_execution
from coop.replanning import ReplanningController
from coop.replanning_reference import ConnectedSpeedProfile, generate_current_candidates
from coop.planning import evaluation_time
from coop.tracking import SpeedProfile
from coop.v3_env import V3Env
from coop.v3_rollout import SimulationStop, run_simulation
from coop.v3_scene import DEFAULT_CONFIG, configure_all, configure_pipeline, configure_replanning


def make_controller(duration=3, overrides=()):
    scene, tracking, planning, rolling = configure_replanning([
        "randomization.enabled=false", f"T_demo={duration}", *overrides])
    return V3Env(scene), ReplanningController(scene, tracking, planning, rolling)


def run(env, controller):
    monitor = RuntimeSafetyMonitor(controller.planning_config)
    def observe(world):
        monitor(world)
        controller.observe(world)
    result = run_simulation(env, controller, observer=observe)
    controller.compare(result)
    check_execution(result, env.scene, controller.planning_config, monitor)
    return result


def force_infeasible(plan):
    plan.selected = None
    for row in plan.rows:
        row.update(feasible=False, selected=False, first_violation_time=0.)
        row["violations"] = [{"constraint": "synthetic_test_block", "first_violation_time": 0.}]
    return plan


@pytest.mark.ai_expected
def test_reference_starts_at_actual_off_center_pose_yaw_speed_and_acceleration():
    env, controller = make_controller()
    initial = env.get_state()
    cars = (replace(initial.vehicles[0], s=12, d=.4, yaw=.02, v=29),
            replace(initial.vehicles[1], s=-90, d=3.45, yaw=-.005, v=33))
    world = replace(initial, time=2, step=200, vehicles=cars)
    grid = evaluation_time(15, .01)
    a, k = np.array([-.5, -1.]), np.array([.0002, -.0001])
    messages = generate_current_candidates(controller.scene, controller.config, controller.planning_config,
                                            controller.rolling, world, grid, (None, None), None, a, k)
    for i, message in enumerate(messages):
        assert message.sent_at_s == message.received_at_s == 2
        for c in message.candidates:
            assert c.error is None
            np.testing.assert_array_equal(c.states[0], [cars[i].s, cars[i].d, cars[i].yaw, cars[i].v])
            initial_velocity = (c.states[1, :2]-c.states[0, :2])/.01
            np.testing.assert_allclose(initial_velocity, [cars[i].v*np.cos(cars[i].yaw), cars[i].v*np.sin(cars[i].yaw)], atol=.02)
            assert c.acceleration[0] == pytest.approx(a[i])
            assert c.reference.time[0] == 0


@pytest.mark.ai_expected
def test_speed_connection_continues_profile_clock_instead_of_restarting_ramp():
    profile = SpeedProfile(35, 20, 2, 1)
    v, a = profile.sample(3.)
    connected = ConnectedSpeedProfile(profile, 3, float(v)-.01, float(a)+.02, 1)
    assert connected.sample(0)[0] == pytest.approx(float(v)-.01)
    assert connected.sample(0)[1] == pytest.approx(float(a)+.02)
    for t in (1., 2., 6.):
        np.testing.assert_allclose(connected.sample(t), profile.sample(t+3))
    assert connected.duration == pytest.approx(profile.duration-3)


@pytest.mark.ai_expected
def test_replan_mid_lane_change_and_braking_has_no_state_or_clock_reset():
    env, controller = make_controller(duration=4.1)
    result = run(env, controller)
    assert [e["global_time"] for e in controller.history] == [0, 1, 2, 3, 4]
    assert len(result.arrays["inputs"]) == 410
    assert len(result.arrays["vehicles"]) == 411
    np.testing.assert_allclose(np.diff(result.arrays["time"]), .01)
    assert controller.history[1]["current_state"]["vehicles"][0]["yaw"] != 0
    assert controller.history[1]["current_state"]["vehicles"][1]["v"] < 35
    for entry, plan in zip(controller.history, controller.active_plans):
        i = entry["step"]
        for j, ref in enumerate(plan.vehicles):
            np.testing.assert_array_equal(ref.states[0], result.arrays["vehicles"][i, j])
        assert entry["actions_after"][0]["lane_start_global"] == 0
        assert entry["actions_after"][0]["lane_end_global"] == 4
        assert entry["actions_after"][1]["speed_start_global"] == 0
        assert entry["actions_after"][1]["speed_end_global"] == 8.5
    assert not result.metrics["collision"] and not result.metrics["offroad"]
    assert result.metrics["runtime_checks"]["feasible"]
    assert result.metrics["tracking"]["V2"]["max_speed_tracking_error_mps"] < .1


@pytest.mark.ai_expected
def test_nonzero_initial_yaw_executes_without_projection_to_lane_or_zero_yaw():
    env, controller = make_controller(duration=.2, overrides=["yaw1=0.02", "yaw2=-0.005"])
    initial = env.get_state()
    result = run(env, controller)
    assert result.metrics["duration"] == .2
    for i in (0, 1):
        assert controller.active_plans[0].vehicles[i].states[0, 2] == initial.vehicles[i].yaw
    assert result.metrics["runtime_checks"]["feasible"]


@pytest.mark.ai_expected
def test_waiting_lane_change_schedule_is_not_restarted_each_second():
    env, controller = make_controller(duration=6)
    config = controller.planning_config
    controller.planning_config = replace(config, v1_candidates=(config.v1_candidates[1],),
                                          v2_candidates=(config.v2_candidates[1],))
    result = run(env, controller)
    assert result.metrics["duration"] == 6
    for entry in controller.history:
        action = entry["actions_after"][0]
        assert (action["lane_start_global"], action["lane_end_global"]) == (4, 8)
    assert np.all(result.arrays["vehicles"][result.arrays["time"] <= 4, 0, 1] == 0)
    assert np.all(result.arrays["inputs"][result.arrays["input_time"] < 4, 0, 1] == 0)
    assert result.final_state.vehicles[0].d > 1


@pytest.mark.ai_expected
def test_full_15_second_run_steps_once_per_interval_and_refreshes_both_references():
    env, controller = make_controller(duration=15)
    result = run(env, controller)
    assert result.metrics["duration"] == 15
    assert result.metrics["length"] == 1500
    assert result.metrics["replanning"]["decision_count"] == 15
    assert result.metrics["runtime_checks"]["online_safety_monitor"]["sample_count"] == 1501
    assert result.metrics["runtime_checks"]["feasible"]
    assert result.arrays["reference_states"].shape == result.arrays["vehicles"].shape
    for entry, attempt in zip(controller.history, controller.attempts):
        assert attempt.time[0] == 0 and attempt.time[-1] == 15
        for message in attempt.messages:
            assert message.sent_at_s == message.received_at_s == entry["global_time"]
        for row in attempt.rows:
            t = row["first_violation_time"]
            assert row["first_violation_global_time"] == (None if t is None else t+entry["global_time"])
    # Reconstruct the motion model over ALL intervals to catch skipped/doubled inputs.
    state = result.arrays["vehicles"][:-1]
    inputs = result.arrays["inputs"]
    v = np.clip(state[:, :, 3]+inputs[:, :, 0]*.01, 0, env.scene.v_max)
    distance = (state[:, :, 3]+v)*.005
    mid = state[:, :, 2]+.5*inputs[:, :, 1]*distance
    expected = np.stack((state[:, :, 0]+distance*np.cos(mid), state[:, :, 1]+distance*np.sin(mid),
                         state[:, :, 2]+inputs[:, :, 1]*distance, v), axis=-1)
    np.testing.assert_allclose(result.arrays["vehicles"][1:], expected, atol=5e-5)


@pytest.mark.ai_expected
def test_previous_remaining_is_rechecked_and_original_expiry_never_extended(monkeypatch):
    env, controller = make_controller(duration=3.1)
    real = controller._evaluate
    def evaluate(world, horizon, only_specs=None):
        plan = real(world, horizon, only_specs)
        return force_infeasible(plan) if world.time > 0 and only_specs is None else plan
    monkeypatch.setattr(controller, "_evaluate", evaluate)
    result = run(env, controller)
    assert result.metrics["replanning"]["retained_count"] == 3
    assert [entry["status"] for entry in controller.history] == ["SELECTED", "RETAINED", "RETAINED", "RETAINED"]
    for entry, retained in zip(controller.history[1:], controller.continuations[1:]):
        assert retained.selected is not None
        assert retained.time[-1] == 15-entry["global_time"]
        assert entry["valid_until_global"] == 15
        assert entry["previous_remaining_checks"][0]["feasible"]
    assert result.metrics["duration"] == 3.1


@pytest.mark.ai_expected
def test_no_feasible_continuation_stops_before_next_input_without_braking(monkeypatch):
    # Speed-feedback law alone, so V1 holds exactly 30 m/s (team decision 2026-11-10).
    env, controller = make_controller(duration=3, overrides=["tracking.position_kp=0"])
    real = controller._evaluate
    def evaluate(world, horizon, only_specs=None):
        plan = real(world, horizon, only_specs)
        return force_infeasible(plan) if world.time > 0 else plan
    monkeypatch.setattr(controller, "_evaluate", evaluate)
    result = run(env, controller)
    assert controller.failed
    assert result.metrics["duration"] == 1
    assert len(result.arrays["inputs"]) == 100  # no input for [1.00,1.01]
    assert result.final_state.vehicles[0].v == 30
    assert "replanning_failed" in result.metrics["termination_reasons"]
    assert controller.history[-1]["status"] == "FAILED"
    assert result.events[-1]["kind"] == "replanning_failed"


def test_retention_rejects_current_unsafe_pose_instead_of_trusting_old_plan():
    env, controller = make_controller()
    initial = env.get_state()
    controller.start(initial)
    bad = replace(initial, time=1, step=100,
                  vehicles=(replace(initial.vehicles[0], d=6), initial.vehicles[1]))
    with pytest.raises(SimulationStop):
        controller._decide(bad)
    assert controller.continuations[-1] is not None
    assert all(not row["feasible"] for row in controller.continuations[-1].rows)
    assert "road:V1" in {v["constraint"] for row in controller.continuations[-1].rows for v in row["violations"]}


def test_expired_plan_is_not_used_or_extended(monkeypatch):
    env, controller = make_controller()
    world = env.get_state()
    controller.start(world)
    controller.active.valid_until = .5
    real = controller._evaluate
    def evaluate(current, horizon, only_specs=None):
        assert only_specs is None  # an expired plan must never be revalidated/extended
        return force_infeasible(real(current, horizon, only_specs))
    monkeypatch.setattr(controller, "_evaluate", evaluate)
    with pytest.raises(SimulationStop):
        controller._decide(replace(world, time=1, step=100))
    assert controller.continuations[-1] is None


def test_candidate_list_order_does_not_change_replanning_motion():
    env, a = make_controller(duration=1.1)
    first = run(env, a)
    env, b = make_controller(duration=1.1)
    b.planning_config = replace(b.planning_config, v1_candidates=tuple(reversed(b.planning_config.v1_candidates)),
                                v2_candidates=tuple(reversed(b.planning_config.v2_candidates)))
    second = run(env, b)
    np.testing.assert_array_equal(first.arrays["vehicles"], second.arrays["vehicles"])
    assert [row["selected"] for row in a.history] == [row["selected"] for row in b.history]


@pytest.mark.ai_expected
def test_cli_replan_records_history_active_paths_and_gif(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path/"mpl"))
    out = tmp_path/"rolling"
    main(["simulate", "--set", "randomization.enabled=false", "--replan",
          "--set", "T_demo=1.1", "--gif", "--out", str(out)])
    data = json.loads((out/"metrics.json").read_text())
    history = json.loads((out/"replanning_history.json").read_text())["history"]
    assert [entry["global_time"] for entry in history] == [0, 1]
    assert data["metrics"]["replanning"]["status"] == "COMPLETED"
    with np.load(out/"trajectory.npz") as arrays:
        assert arrays["active_plan_index"][99] == 0
        assert arrays["active_plan_index"][100] == 1
        assert "plan_001_path_V1" in arrays.files
        assert arrays["inputs"].shape == (110, 2, 2)
    for file in ("episode.gif", "replanning.png", "inputs.png", "gaps.png", "tracking.png", "fig_st.png"):
        with Image.open(out/file) as image:
            image.verify()
    assert (out/"plans/001/decision_table.csv").exists()
    decision = json.loads((out/"plans/001/selection.json").read_text())
    assert decision["selection_time_s"] == 1
    assert decision["absolute_prediction_interval_s"] == [1, 16]


@pytest.mark.ai_expected
def test_initial_infeasible_cli_saves_failure_without_applying_any_input(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path/"mpl"))
    monkeypatch.setattr(V3Env, "step", lambda *args: pytest.fail("must not step an infeasible replan"))
    out = tmp_path/"failed"
    main(["simulate", "--set", "randomization.enabled=false", "--replan",
          "--set", "planning.min_gap=10000", "--gif", "--out", str(out)])
    data = json.loads((out/"metrics.json").read_text())
    assert data["planning_status"] == "FAILED" and not data["execution_performed"]
    assert data["metrics"]["length"] == 0
    assert data["final_state"]["vehicles"][0]["v"] == 30
    with np.load(out/"trajectory.npz") as arrays:
        assert arrays["inputs"].shape == (0, 2, 2)
        assert arrays["vehicles"].shape == (1, 2, 4)
    with Image.open(out/"fig_st.png") as image:  # single recorded state still renders
        image.verify()


@pytest.mark.parametrize("assignment", ["replanning.period=0", "replanning.horizon=0.5", "replanning.period=0.015",
                                        "replanning.horizon=15.005", "replanning.connection_time=0"])
def test_invalid_replanning_config_rejected_before_outputs(tmp_path, assignment):
    with pytest.raises(SystemExit) as error:
        main(["simulate", "--set", "randomization.enabled=false", "--replan",
              "--set", assignment, "--out", str(tmp_path/"run")])
    assert error.value.code == 2
    assert not (tmp_path/"run").exists()


def test_legacy_config_and_public_configuration_apis_stay_compatible(tmp_path):
    path = tmp_path/"old.toml"
    path.write_text(DEFAULT_CONFIG.read_text().split("[tracking]")[0])
    expected = configure_replanning(["randomization.enabled=false"])[3]
    assert configure_replanning(["randomization.enabled=false"], config_path=path)[3] == expected
    assert len(configure_all(["randomization.enabled=false"])) == 2
    assert len(configure_pipeline(["randomization.enabled=false"])) == 3

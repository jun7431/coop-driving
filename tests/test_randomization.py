"""Initial-condition variation is bounded, reproducible and sampled only once."""
import json

import numpy as np

from coop.cli import main
from coop.planning import plan_once
from coop.replanning import ReplanningController
from coop.v3_env import V3Env
from coop.v3_rollout import run_simulation
from coop.v3_scene import configure, configure_replanning, sample_scene


def randomized_scene(*overrides):
    return configure(["randomization.enabled=true", "randomization.seed=17", *overrides])


def test_same_seed_reproduces_all_initial_conditions():
    baseline = randomized_scene()
    before = baseline.to_dict()
    first, first_seed = sample_scene(baseline)
    second, second_seed = sample_scene(baseline)
    assert first.to_dict() == second.to_dict()
    assert first_seed == second_seed == baseline.randomization.seed
    assert baseline.to_dict() == before


def test_different_seeds_change_initial_conditions():
    first, _ = sample_scene(randomized_scene("randomization.seed=17"))
    second, _ = sample_scene(randomized_scene("randomization.seed=23"))
    assert (first.v1, first.v2, first.s1, first.s2, first.D_acc) != (
        second.v1, second.v2, second.s1, second.s2, second.D_acc)


def test_generated_seed_can_reproduce_initial_conditions():
    actual, seed = sample_scene(randomized_scene('randomization.seed="random"'))
    replay, replay_seed = sample_scene(randomized_scene(f"randomization.seed={seed}"))
    assert isinstance(seed, int) and seed >= 0
    assert replay_seed == seed
    assert (actual.v1, actual.v2, actual.s1, actual.s2, actual.D_acc) == (
        replay.v1, replay.v2, replay.s1, replay.s2, replay.D_acc)


def test_disabling_randomization_restores_exact_baseline():
    baseline = configure(["randomization.enabled=false", "v1=0", "v2=0"])
    actual, seed = sample_scene(baseline)
    assert actual.to_dict() == baseline.to_dict()
    assert seed is None
    initial = V3Env(baseline).get_state()
    assert all(car.v == 0 for car in initial.vehicles)
    assert initial.vehicles[0].s == baseline.s1
    assert initial.vehicles[1].s == baseline.s2
    assert initial.accident.s == baseline.accident_s


def test_variations_follow_configured_ranges_and_relative_accident_distance():
    baseline = randomized_scene("v1=0")
    actual, _ = sample_scene(baseline)
    ranges = baseline.randomization
    for name in ("v1", "v2"):
        speed = getattr(actual, name)
        assert 0 <= speed <= baseline.v_max
        assert abs(speed - getattr(baseline, name)) <= getattr(ranges, f"{name}_speed_range")
    assert abs(actual.s1 - baseline.s1) <= ranges.v1_position_range
    assert abs(actual.s2 - baseline.s2) <= ranges.v2_position_range
    assert abs(actual.D_acc - baseline.D_acc) <= ranges.accident_distance_range
    assert actual.accident_s == actual.s1 + actual.D_acc
    np.testing.assert_allclose(actual.D_2, actual.s1 - actual.s2)


def test_zero_ranges_leave_initial_conditions_unchanged():
    baseline = randomized_scene(*[
        f"randomization.{name}=0" for name in (
            "v1_speed_range", "v2_speed_range", "v1_position_range",
            "v2_position_range", "accident_distance_range")])
    actual, seed = sample_scene(baseline)
    assert (actual.v1, actual.v2, actual.s1, actual.s2, actual.D_acc) == (
        baseline.v1, baseline.v2, baseline.s1, baseline.s2, baseline.D_acc)
    assert seed == baseline.randomization.seed


def test_candidate_evaluation_and_replanning_do_not_resample(monkeypatch):
    scene, tracking, planning, rolling = configure_replanning([
        "randomization.enabled=true", "randomization.seed=17", "T_demo=1.1",
        "planning.horizon=2", "replanning.horizon=2"])
    env = V3Env(scene)
    actual, seed = env.scene, env.randomization_seed
    initial = env.get_state()

    def unexpected_rng(*args, **kwargs):
        raise AssertionError("Only environment initialization may create the RNG")

    monkeypatch.setattr(np.random, "default_rng", unexpected_rng)
    plan = plan_once(actual, tracking, planning, initial)
    for message in plan.messages:
        car = next(car for car in initial.vehicles if car.id == message.sender)
        for candidate in message.candidates:
            if candidate.error is None:
                np.testing.assert_allclose(candidate.states[0], [car.s, car.d, car.yaw, car.v])
    controller = ReplanningController(actual, tracking, planning, rolling)
    result = run_simulation(env, controller, observer=controller.observe)
    assert len(controller.history) > 1
    assert result.initial_state == initial
    assert env.scene == actual
    assert env.base_scene == scene
    assert env.randomization_seed == seed


def test_cli_records_seed_baseline_and_actual_initial_state(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "randomized"
    main(["simulate", "--set", "randomization.enabled=true", "--set", "randomization.seed=17",
          "--set", "T_demo=0.1", "--out", str(out)])
    metadata = json.loads((out / "metrics.json").read_text())
    assert metadata["initialization"]["seed"] == 17
    baseline = metadata["initialization"]["baseline_config"]
    actual = metadata["parameters"]
    assert baseline["randomization"]["seed"] == 17
    assert actual["v1"] != baseline["v1"]
    np.testing.assert_allclose(metadata["initial_state"]["accident"]["s"], actual["s1"] + actual["D_acc"])
    with np.load(out / "trajectory.npz", allow_pickle=False) as arrays:
        for index, car in enumerate(metadata["initial_state"]["vehicles"]):
            expected = [car[key] for key in ("s", "d", "yaw", "v")]
            np.testing.assert_array_equal(arrays["vehicles"][0, index], expected)


def test_infeasible_plan_also_records_initialization(tmp_path, monkeypatch):
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "mpl"))
    out = tmp_path / "infeasible"
    main(["simulate", "--plan", "--set", "randomization.enabled=true", "--set", "randomization.seed=17",
          "--set", "planning.min_gap=10000", "--out", str(out)])
    selection = json.loads((out / "selection.json").read_text())
    initialization = selection["initialization"]
    assert selection["status"] == "INFEASIBLE"
    assert initialization["seed"] == 17
    assert initialization["baseline_config"]["randomization"]["seed"] == 17
    np.testing.assert_allclose(initialization["initial_state"]["vehicles"][0]["s"],
                               initialization["parameters"]["s1"])
    assert not (out / "trajectory.npz").exists()

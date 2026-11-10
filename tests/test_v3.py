"""First-stage contracts: config, independent dynamics, current state and recording."""
from dataclasses import FrozenInstanceError, replace

import numpy as np
import pytest
import torch

from coop.controller import compute_actions
from coop.v3_env import V3Env
from coop.v3_rollout import run_simulation
from coop.v3_scene import DEFAULT_CONFIG, configure


@pytest.mark.ai_expected
def test_default_initial_arrangement_and_zero_input():
    scene = replace(configure(["randomization.enabled=false"]), T_demo=1.0)
    env = V3Env(scene)
    initial = env.get_state()
    assert [(v.s, v.d, v.v) for v in initial.vehicles] == [(0, 0, 30), (-100, 3.5, 35)]
    assert (initial.accident.s, initial.accident.d, initial.accident.v) == (300, 0, 0)
    assert initial.road.lane_centers == (3.5, 0, -3.5)
    assert initial.road.turn_s == 2000
    result = run_simulation(env, compute_actions)
    for i, car in enumerate(initial.vehicles):
        np.testing.assert_allclose(result.arrays["vehicles"][:, i, 0],
                                   car.s + car.v * result.arrays["time"], atol=1e-3)
        assert np.all(result.arrays["vehicles"][:, i, 1] == car.d)
        assert np.all(result.arrays["vehicles"][:, i, 3] == car.v)
    assert not result.metrics["collision"]
    assert not result.metrics["offroad"]
    assert {"score", "return", "progress_ratio"}.isdisjoint(result.metrics)


@pytest.mark.ai_expected
@pytest.mark.parametrize("vehicle", [0, 1], ids=["V1", "V2"])
@pytest.mark.parametrize("channel", [0, 1], ids=["braking", "curvature"])
def test_each_input_changes_only_its_vehicle(vehicle, channel):
    scene = replace(configure(["randomization.enabled=false"]), T_demo=0.2)
    baseline = run_simulation(V3Env(scene), compute_actions)
    u = np.zeros((2, 2))
    u[vehicle, channel] = -0.5 if channel == 0 else 0.02
    result = run_simulation(V3Env(scene), lambda state: u)
    np.testing.assert_array_equal(result.arrays["vehicles"][:, 1 - vehicle],
                                  baseline.arrays["vehicles"][:, 1 - vehicle])
    final = result.final_state.vehicles[vehicle]
    initial = result.initial_state.vehicles[vehicle]
    if channel == 0:
        assert final.v < initial.v
        assert final.s < baseline.final_state.vehicles[vehicle].s
        assert final.d == initial.d
    else:
        assert final.yaw > initial.yaw
        assert final.d > initial.d
        assert final.v == initial.v


def test_both_vehicle_equations_match_original_kit(make_env, sim_cfg):
    scene = replace(configure(["randomization.enabled=false"]), v1=8.0, v2=8.0, dt_sim=sim_cfg.dt, T_demo=1.0,
                    v_max=sim_cfg.action.v_max)
    env = V3Env(scene)
    refs = [make_env(), make_env()]
    starts = env.get_state().vehicles
    actions = torch.tensor([[0.2, 0.02], [-0.3, -0.01]])
    for _ in range(8):
        result = env.step(actions)
        for i, ref in enumerate(refs):
            ref.step(actions[i:i + 1])
            car = result.state.vehicles[i]
            actual = [car.s - starts[i].s, car.d - starts[i].d, car.yaw, car.v]
            expected = [float(getattr(ref, name)[0]) for name in ("x", "y", "yaw", "v")]
            np.testing.assert_allclose(actual, expected, atol=2e-5, rtol=1e-5)


@pytest.mark.ai_expected
def test_stopped_vehicles_remain_stopped_then_can_accelerate():
    scene = configure(["randomization.enabled=false", "v1=0", "v2=0", "T_demo=0.1"])
    env = V3Env(scene)
    initial = env.get_state().vehicles
    stopped = env.step([[0, 0], [-1, 0]])
    assert stopped.state.vehicles == initial
    assert stopped.inputs[1, 0] == -scene.accel_scale
    assert stopped.effective_acceleration[1] == 0
    moving = env.step([[0, 0], [1, 0]])
    assert moving.state.vehicles[0] == initial[0]
    assert moving.state.vehicles[1].v > 0
    assert moving.state.vehicles[1].s > initial[1].s


@pytest.mark.ai_expected
def test_config_file_overrides_positions_lanes_and_zero_speed(tmp_path):
    config = tmp_path / "scene.toml"
    config.write_text(DEFAULT_CONFIG.read_text().replace("v1 = 30.0", "v1 = 0.0")
                      .replace("s1 = 0.0", "s1 = 10.0").replace("lane1 = 2", "lane1 = 3"))
    scene = configure(["randomization.enabled=false", "v2=0", "D_2=-40", "lane2=2", "accident_lane=1",
                       "D_acc=400", "D_turn=2500", "W=4"], config)
    state = V3Env(scene).get_state()
    assert [(v.s, v.d, v.v) for v in state.vehicles] == [(10, -4, 0), (50, 0, 0)]
    assert (state.accident.s, state.accident.d) == (410, 4)
    assert state.road.turn_s == 2510


@pytest.mark.parametrize("override", ["v1=-1", "v2=36", "lane2=1.5", "lane1=4",
                                     "dt_sim=0", "T_demo=0.015", "v1=nan",
                                     "W=true", "terminate_on_collision=1", "unknown=1"])
def test_invalid_config_is_rejected(override):
    with pytest.raises(ValueError):
        configure(["randomization.enabled=false", override])


def test_explicit_config_cannot_silently_drop_settings(tmp_path):
    path = tmp_path / "incomplete.toml"
    path.write_text("v1 = 0.0\n")
    with pytest.raises(ValueError, match="missing keys"):
        configure(["randomization.enabled=false"], config_path=path)


@pytest.mark.ai_expected
def test_current_snapshot_is_immutable_and_has_no_future_log():
    env = V3Env(configure(["randomization.enabled=false"]))
    before = env.get_state()
    assert set(before.to_dict()) == {"step", "time", "vehicles", "accident", "road"}
    assert before.vehicles[1].s == -100  # no legacy 60 m observation cutoff
    assert before.accident.s == 300
    with pytest.raises(FrozenInstanceError):
        before.vehicles[1].v = 0
    copy = before.to_dict()
    copy["vehicles"][1]["v"] = 0
    result = env.step([[0, 0], [-1, 0]])
    assert before.vehicles[1].v == 35
    assert result.state.vehicles[1].v < 35
    assert env.get_state() == result.state


@pytest.mark.parametrize("actions", [[[0, 0]], [[0, 0], [float("nan"), 0]]])
def test_invalid_actions_do_not_change_state(actions):
    env = V3Env(configure(["randomization.enabled=false"]))
    before = env.get_state()
    with pytest.raises(ValueError, match="finite.*2, 2"):
        env.step(actions)
    assert env.get_state() == before


@pytest.mark.ai_expected
def test_recorded_inputs_align_with_actual_state_changes_and_speed_clipping():
    scene = replace(configure(["randomization.enabled=false"]), v1=0.0, v2=0.1, T_demo=0.1)
    result = run_simulation(V3Env(scene), lambda state: [[0, 0], [-2, 0]])
    arrays = result.arrays
    n = result.metrics["length"]
    assert arrays["vehicles"].shape == (n + 1, 2, 4)
    assert arrays["inputs"].shape == (n, 2, 2)
    np.testing.assert_array_equal(arrays["input_time"], arrays["time"][:-1])
    assert np.all(arrays["requested_actions"][:, 1, 0] == -2)
    assert np.all(arrays["actions"][:, 1, 0] == -1)
    assert np.all(arrays["inputs"][:, 1, 0] == -scene.accel_scale)
    assert arrays["vehicles"][-1, 1, 3] == 0
    assert arrays["effective_acceleration"][-1, 1] == 0
    np.testing.assert_allclose(arrays["effective_acceleration"],
                               np.diff(arrays["vehicles"][:, :, 3], axis=0) / scene.dt_sim)
    np.testing.assert_array_equal(arrays["states"], arrays["vehicles"][:, 0])
    np.testing.assert_allclose(arrays["V2"][:, 3], arrays["vehicles"][:, 1, 3])


def test_v2_contact_with_accident_is_detected():
    scene = configure(["randomization.enabled=false", "lane2=2", "D_2=-290", "dt_sim=0.1", "T_demo=1"])
    result = run_simulation(V3Env(scene), compute_actions)
    assert result.metrics["collision_pairs"] == [["V2", "accident"]]
    assert result.metrics["termination_reasons"] == ["collision"]
    assert result.events[0]["actors"] == ["V2", "accident"]


def test_v2_offroad_is_detected():
    result = run_simulation(V3Env(configure(["randomization.enabled=false", "yaw2=0.2", "T_demo=1"])), compute_actions)
    assert result.metrics["offroad_vehicles"] == ["V2"]
    assert result.metrics["termination_reasons"] == ["offroad"]


@pytest.mark.ai_expected
def test_initial_contact_produces_one_state_and_no_fabricated_input():
    env = V3Env(configure(["randomization.enabled=false", "D_2=0", "lane2=2", "v1=0", "v2=0"]))
    result = run_simulation(env, lambda state: pytest.fail("controller must not run after initial termination"))
    assert result.metrics["length"] == 0
    assert result.metrics["collision_pairs"] == [["V1", "V2"]]
    assert result.arrays["vehicles"].shape == (1, 2, 4)
    assert result.arrays["inputs"].shape == (0, 2, 2)
    with pytest.raises(RuntimeError, match="ended"):
        env.step([[0, 0], [0, 0]])

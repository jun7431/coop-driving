"""Scene: initial state, current lane, randomized initial conditions and a stopped vehicle
(scenario.tex, simulation.tex)."""
import math

import pytest

from coop.config import load_config
from coop.scene import VehicleState, current_lane, initial_state, sample_scene
from coop.vehicle import step_vehicle


@pytest.fixture
def config():
    return load_config()


def test_initial_state_matches_scenario(config):
    world = initial_state(config.scene)
    W = config.scene.W_lane
    assert (world.E.p_x, world.E.p_y, world.E.psi, world.E.v) == (0, 0, 0, 30)
    assert (world.O.p_x, world.O.p_y, world.O.psi, world.O.v) == (-100, W, 0, 35)
    assert (world.S.p_x, world.S.p_y, world.S.v_x) == (400, 0, 0)


def test_current_lane_switches_after_half_lane(config):
    scene = config.scene
    half = scene.W_lane / 2
    assert current_lane(half, scene) == 2
    assert current_lane(math.nextafter(half, 10), scene) == 1
    assert current_lane(-math.nextafter(half, 10), scene) == 3
    assert current_lane(10 * scene.W_lane, scene) == 1


def test_randomization_off_by_default_keeps_defaults(config):
    scene, seed = sample_scene(config)
    assert seed is None and scene == config.scene


def test_randomization_with_seed_is_reproducible_and_bounded():
    config = load_config(["randomization.enabled=true", "randomization.seed=7"])
    first, seed = sample_scene(config)
    second, _ = sample_scene(config)
    assert seed == 7 and first == second
    base, rand = config.scene, config.randomization
    assert abs(first.v0_E - base.v0_E) <= rand.v_E_range
    assert abs(first.v0_O - base.v0_O) <= rand.v_O_range
    assert abs(first.D_obs - base.D_obs) <= rand.D_obs_range
    assert abs(first.D_O - base.D_O) <= rand.p_E_range + rand.p_O_range
    assert 0 <= first.v0_O <= base.v_max


def test_random_seed_is_recorded():
    config = load_config(["randomization.enabled=true"])
    scene, seed = sample_scene(config)
    assert isinstance(seed, int)
    again, _ = sample_scene(load_config(["randomization.enabled=true", f"randomization.seed={seed}"]))
    assert again == scene


def test_stopped_vehicle_stays_then_can_accelerate(config):
    """Carried over from the removed V3Env tests."""
    veh = config.vehicle
    state = VehicleState(5.0, 0.0, 0.0, 0.0)
    for _ in range(10):
        state = step_vehicle(state, 0.0, 0.1, 0.01, 40.0, veh)
    assert (state.p_x, state.p_y, state.psi, state.v) == (5.0, 0.0, 0.0, 0.0)
    for _ in range(10):
        state = step_vehicle(state, 2.0, 0.0, 0.01, 40.0, veh)
    assert state.v == pytest.approx(0.2) and state.p_x > 5.0

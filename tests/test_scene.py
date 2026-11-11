"""Scene, mode selection, vehicle model and run checks (scenario.tex, simulation.tex)."""
import math
from dataclasses import replace

import pytest

from coop.config import load_config
from coop.scene import (
    Mode,
    ObstacleState,
    VehicleState,
    WorldState,
    contacts,
    current_lane,
    initial_state,
    is_ahead,
    planning_mode,
    road_departures,
    sample_scene,
)
from coop.vehicle import physical_inputs, step_obstacle, step_vehicle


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


def test_mode_selection_in_default_scene(config):
    scene = config.scene
    world = initial_state(scene)
    # scenario.tex Sec. 3: E has S ahead (OAP), O has nothing ahead in lane 1 (FCP).
    assert planning_mode(world.E, [world.S], scene) is Mode.OAP
    assert planning_mode(world.O, [world.S], scene) is Mode.FCP
    # Once E is a lane-1 vehicle it plans in FCP.
    crossed = replace(world.E, p_y=scene.W_lane / 2 + 1e-6)
    assert planning_mode(crossed, [world.S], scene) is Mode.FCP
    # S behind is not "ahead".
    past = replace(world.E, p_x=world.S.p_x + 1.0)
    assert not is_ahead(past, world.S, scene)


def test_vehicle_step_matches_midpoint_formula():
    state = VehicleState(1.0, 2.0, 0.1, 20.0)
    a, kappa, dt = 1.5, 0.01, 0.01
    nxt = step_vehicle(state, a, kappa, dt, v_max=40.0)
    v_next = 20.0 + a * dt
    d = 0.5 * (20.0 + v_next) * dt
    mid = 0.1 + 0.5 * kappa * d
    assert nxt.v == pytest.approx(v_next)
    assert nxt.p_x == pytest.approx(1.0 + d * math.cos(mid))
    assert nxt.p_y == pytest.approx(2.0 + d * math.sin(mid))
    assert nxt.psi == pytest.approx(0.1 + kappa * d)


def test_vehicle_speed_stays_in_bounds():
    assert step_vehicle(VehicleState(0, 0, 0, 0.01), -6.0, 0.0, 0.01, 40.0).v == 0.0
    assert step_vehicle(VehicleState(0, 0, 0, 39.99), 6.0, 0.0, 0.01, 40.0).v == 40.0


def test_inputs_are_clipped_and_scaled(config):
    assert physical_inputs([2.0, -3.0], config.controller) == (6.0, -0.25)
    with pytest.raises(ValueError):
        physical_inputs([float("nan"), 0.0], config.controller)


def test_obstacle_moves_at_constant_speed():
    assert step_obstacle(ObstacleState(10.0, 0.0, 5.0), 0.1).p_x == pytest.approx(10.5)


def test_contact_uses_closed_rectangles_without_margin(config):
    scene = config.scene
    E = VehicleState(0.0, 0.0, 0.0, 0.0)
    S = ObstacleState(400.0, 0.0, 0.0)
    touching = WorldState(0.0, E, VehicleState(scene.L_E, 0.0, 0.0, 0.0), S)  # |dx| = (L+L)/2
    assert contacts(touching, scene) == [("E", "O")]
    apart = WorldState(0.0, E, VehicleState(scene.L_E + 1e-9, 0.0, 0.0, 0.0), S)
    assert contacts(apart, scene) == []
    side = WorldState(0.0, E, VehicleState(0.0, scene.W_E + 1e-9, 0.0, 0.0), S)
    assert contacts(side, scene) == []


def test_road_departure_uses_body_edge(config):
    scene = config.scene
    limit = 1.5 * scene.W_lane - scene.W_E / 2
    S = ObstacleState(400.0, 0.0, 0.0)
    inside = WorldState(0.0, VehicleState(0, limit, 0, 0), VehicleState(-100, -limit, 0, 0), S)
    assert road_departures(inside, scene) == []
    outside = WorldState(0.0, VehicleState(0, limit + 1e-9, 0, 0), VehicleState(-100, 0, 0, 0), S)
    assert road_departures(outside, scene) == ["E"]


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


def test_stopped_vehicle_stays_then_can_accelerate():
    """Carried over from the removed V3Env tests."""
    state = VehicleState(5.0, 0.0, 0.0, 0.0)
    for _ in range(10):
        state = step_vehicle(state, 0.0, 0.1, 0.01, 40.0)
    assert (state.p_x, state.p_y, state.psi, state.v) == (5.0, 0.0, 0.0, 0.0)
    for _ in range(10):
        state = step_vehicle(state, 2.0, 0.0, 0.01, 40.0)
    assert state.v == pytest.approx(0.2) and state.p_x > 5.0

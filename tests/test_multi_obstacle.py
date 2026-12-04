"""Several non-communicating vehicles (team request, not yet in scenario.tex): properties
of scenario.tex, simulation.tex, ocp_lane_keeping.tex and ocp_lane_change.tex that must
hold for every obstacle, checked at unit level."""
import itertools

import numpy as np
import pytest

from coop.config import load_config
from coop.scene import (
    Mode,
    ObstacleState,
    VehicleState,
    WorldState,
    contact_pairs,
    contacts,
    initial_state,
    obstacle_names,
    planning_mode,
    sample_scene,
)
from coop.simulation import Planners, leading_obstacle

TOL = 1e-6
LANES = (1, 2, 3)
SIGMA = {"L": +1, "R": -1}
# (candidate, current lane of the vehicle): every lane change that exists on three lanes.
LANE_CHANGES = [("L", 2), ("R", 2), ("R", 1), ("L", 3)]
EXTRAS = ("scene.extra_obstacles=[{lane=3,D=60.0,v=0.0},{lane=1,D=-50.0,v=25.0},"
          "{lane=2,D=250.0,v=10.0}]")


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def multi():
    """Default scene plus three extra obstacles, one in each lane."""
    return load_config([EXTRAS])


@pytest.fixture(scope="module")
def planners(config):
    return Planners(config)


def lane_centre(scene, lane):
    """scenario.tex Sec. 1: p_y^{lane,n} = (2 - n) W_lane."""
    return (2 - lane) * scene.W_lane


def by_label(candidates):
    return {c.label: c for c in candidates}


def lane_change_scene(config, label, lane):
    """Vehicle in ``lane`` at v_x^steady, a stopped centre-lane obstacle ahead and two
    target-lane obstacles; the three overlap windows are non-empty and not nested."""
    scene = config.scene
    p_cen, p_tar = lane_centre(scene, lane), lane_centre(scene, lane - SIGMA[label])
    vehicle = VehicleState(0.0, p_cen, 0.0, config.planner.v_x_steady)
    # Placed for d_x^margin = 30 m (simulation.tex Sec. 3): the three windows start at k = 44, 0 and 4.
    centre = [ObstacleState(165.0, p_cen, 0.0)]
    targets = [ObstacleState(-30.0, p_tar, 25.5), ObstacleState(45.0, p_tar, 0.0)]
    return vehicle, centre, targets, p_cen, p_tar


def overlap_window(p_ego, obstacle, L_ego, L_obs, planner):
    """ocp_lane_change.tex Sec. 3: K_j = {k_1..k_2} between the first and the last k with
    |p_x,k^ego - p_x,k^(j)| <= (L_ego + L_j) / 2 + d_x^margin; empty if there is none."""
    p_obs = obstacle.p_x + obstacle.v_x * planner.h * np.arange(planner.N + 1)
    raw = np.flatnonzero(np.abs(p_ego - p_obs) <= (L_ego + L_obs) / 2 + planner.d_x_margin)
    return range(0) if raw.size == 0 else range(int(raw[0]), int(raw[-1]) + 1)


def test_initial_state_places_extra_obstacles(config, multi):
    """scenario.tex Sec. 1-2: lane centres (2 - n) W_lane, psi = 0; team: S, then S1..Sn in config order."""
    scene = multi.scene
    world = initial_state(scene)
    assert [(o.lane, o.D, o.v) for o in scene.extra_obstacles] == [
        (3, 60.0, 0.0), (1, -50.0, 25.0), (2, 250.0, 10.0)]
    assert len(world.extras) == len(scene.extra_obstacles)
    for state, extra in zip(world.extras, scene.extra_obstacles):
        assert (state.p_x, state.p_y, state.v_x) == (extra.D, (2 - extra.lane) * scene.W_lane, extra.v)
    assert world.obstacles == (world.S, *world.extras)
    assert obstacle_names(len(world.extras)) == ("S", "S1", "S2", "S3")
    # E, O and S start as in the scene without extra obstacles.
    base = initial_state(config.scene)
    assert base.extras == () and base.obstacles == (base.S,) and obstacle_names(0) == ("S",)
    assert (world.E, world.O, world.S) == (base.E, base.O, base.S)


def test_extra_obstacles_are_not_randomized():
    """Team decision: the randomized initial conditions leave the extra obstacles as configured."""
    config = load_config([EXTRAS, "randomization.enabled=true", "randomization.seed=7"])
    sampled, seed = sample_scene(config)
    assert seed == 7 and sampled != config.scene          # the draw did change the scene
    assert sampled.extra_obstacles == config.scene.extra_obstacles
    assert initial_state(sampled).extras == initial_state(config.scene).extras


def test_mode_is_oap_iff_some_obstacle_is_ahead_in_the_current_lane(config, multi):
    """scenario.tex Sec. 3: OAP iff some non-communicating vehicle is in the same current lane with a larger p_x."""
    scene = config.scene
    places = [(lane, side) for lane in LANES for side in (+1, -1)]     # side +1: larger p_x
    for own_lane in LANES:
        vehicle = VehicleState(50.0, lane_centre(scene, own_lane), 0.0, 30.0)
        for size in range(len(places) + 1):
            for chosen in itertools.combinations(places, size):
                obstacles = [ObstacleState(vehicle.p_x + side * 20.0 * (i + 1), lane_centre(scene, lane), 10.0)
                             for i, (lane, side) in enumerate(chosen)]
                expected = Mode.OAP if (own_lane, +1) in chosen else Mode.FCP
                assert planning_mode(vehicle, obstacles, scene, config.planner.delta_lane) is expected
    # Through the scene: S1 (lane 3) and S3 (lane 2) leave O in FCP; S2 (lane 1) is ahead of O and behind E.
    world = initial_state(multi.scene)
    S, S1, S2, S3 = world.obstacles
    assert planning_mode(world.O, (S, S1, S3), multi.scene, multi.planner.delta_lane) is Mode.FCP
    assert planning_mode(world.O, world.obstacles, multi.scene, multi.planner.delta_lane) is Mode.OAP
    assert planning_mode(world.E, world.obstacles, multi.scene, multi.planner.delta_lane) is Mode.OAP


def test_contact_is_checked_against_every_obstacle():
    """simulation.tex Sec. 2 (Contact): closed L_i x W_i bodies; team: E and O against every obstacle (L_S x W_S), never obstacle against obstacle."""
    scene = load_config(["scene.L_S=7.0", "scene.W_S=3.0"]).scene      # unlike E and O
    W = scene.W_lane
    assert contact_pairs(0) == (("E", "O"), ("E", "S"), ("O", "S"))
    assert contact_pairs(2) == (("E", "O"), ("E", "S"), ("O", "S"),
                                ("E", "S1"), ("O", "S1"), ("E", "S2"), ("O", "S2"))
    E, O = VehicleState(0.0, 0.0, 0.0, 0.0), VehicleState(-100.0, W, 0.0, 0.0)
    S, S1, S2 = ObstacleState(400.0, 0.0, 0.0), ObstacleState(200.0, -W, 0.0), ObstacleState(300.0, W, 0.0)
    assert contacts(WorldState(0.0, E, O, S, (S1, S2)), scene) == []
    # E and S2 touch end to end, |dx| = (L_E + L_S) / 2; O and S1 side by side, |dy| = (W_O + W_S) / 2.
    reach_x, reach_y = (scene.L_E + scene.L_S) / 2, (scene.W_O + scene.W_S) / 2
    for gap, hit in ((0.0, True), (1e-9, False)):
        ahead = ObstacleState(E.p_x + reach_x + gap, E.p_y, 0.0)
        assert contacts(WorldState(0.0, E, O, S, (S1, ahead)), scene) == ([("E", "S2")] if hit else [])
        beside = ObstacleState(O.p_x, O.p_y - reach_y - gap, 0.0)
        assert contacts(WorldState(0.0, E, O, S, (beside, S2)), scene) == ([("O", "S1")] if hit else [])
    # Several contacts come in contact_pairs order.
    on_E, on_O = ObstacleState(E.p_x, E.p_y, 0.0), ObstacleState(O.p_x, O.p_y, 0.0)
    assert contacts(WorldState(0.0, E, O, on_E, (on_O, on_E)), scene) == [("E", "S"), ("O", "S1"), ("E", "S2")]
    # Obstacles on top of each other are not a recorded pair.
    assert contacts(WorldState(0.0, E, O, S, (S, S)), scene) == []


def test_lane_keeping_lead_is_the_nearest_obstacle_ahead(config, planners):
    """Team Q10, ocp_lane_keeping.tex Sec. 2: K keeps p_x,k^obs - p_x,k >= d_safe, k = 0..N-1, to the nearest obstacle ahead in the current lane."""
    scene, P = config.scene, config.planner
    W = scene.W_lane
    vehicle = VehicleState(0.0, 0.0, 0.0, P.v_x_steady)
    nearest, in_lane_1 = ObstacleState(60.0, 0.0, 20.0), ObstacleState(40.0, W, 20.0)
    obstacles = [ObstacleState(200.0, 0.0, 30.0),      # same lane, farther ahead
                 in_lane_1,                            # nearer, but in lane 1
                 nearest,
                 ObstacleState(-20.0, 0.0, 25.0),      # nearer, but behind
                 ObstacleState(30.0, -W, 0.0)]         # nearer, but in lane 3
    for order in itertools.permutations(obstacles):
        assert leading_obstacle(vehicle, order, config) == nearest
    assert leading_obstacle(VehicleState(-100.0, W, 0.0, P.v_x_steady), obstacles, config) == in_lane_1

    mode, candidates = planners.plan("E", vehicle, obstacles)
    keep = by_label(candidates)["K"]
    assert mode is Mode.OAP and keep.feasible
    t = P.h * np.arange(P.N)                            # k = 0..N-1
    p_obs = nearest.p_x + nearest.v_x * t
    # Cruising at v_x^steady would end closer than d_safe, so this lead does constrain K.
    assert p_obs[-1] - (vehicle.p_x + P.v_x_steady * t[-1]) < P.d_safe
    assert np.all(p_obs - keep.trajectory.p_x[:-1] >= P.d_safe - TOL)


@pytest.mark.parametrize("label, lane", LANE_CHANGES)
def test_lane_change_separates_from_every_centre_and_target_obstacle(config, planners, label, lane):
    """ocp_lane_change.tex Sec. 3-4, team Q11: lateral separation >= d_2 from every centre and target obstacle j for k in K_j."""
    scene, P = config.scene, config.planner
    sigma = SIGMA[label]
    vehicle, centre, targets, p_cen, p_tar = lane_change_scene(config, label, lane)
    mode, candidates = planners.plan("E", vehicle, [targets[0], *centre, targets[1]])
    candidate = by_label(candidates)[label]
    assert mode is Mode.OAP and candidate.feasible
    p_y = candidate.trajectory.p_y
    # Sec. 2 with v_x,0 = v_x^steady: constant-speed cruise.
    p_ego = vehicle.p_x + P.v_x_steady * P.h * np.arange(P.N + 1)
    np.testing.assert_allclose(candidate.trajectory.p_x, p_ego, atol=TOL)
    tol = config.solver.constraint_tol
    for obstacles, separation in ((centre, sigma * (p_y - p_cen)), (targets, sigma * (p_tar - p_y))):
        for obstacle in obstacles:
            window = overlap_window(p_ego, obstacle, scene.L_E, scene.L_S, P)
            assert len(window) > 0                      # the obstacle does constrain the candidate
            assert np.all(separation[list(window)] >= P.d_2 - tol)


@pytest.mark.parametrize("label, lane", LANE_CHANGES)
def test_obstacles_in_other_lanes_do_not_change_lane_change_candidates(config, planners, label, lane):
    """ocp_lane_change.tex Sec. 1: obstacles in a lane that is neither centre nor target are not considered."""
    scene = config.scene
    vehicle, centre, targets, _, p_tar = lane_change_scene(config, label, lane)
    (other_lane,) = set(LANES) - {lane, lane - SIGMA[label]}
    p_other = lane_centre(scene, other_lane)
    # Alongside and just ahead: either would block a lane change into its own lane.
    ignored = [ObstacleState(vehicle.p_x, p_other, vehicle.v), ObstacleState(vehicle.p_x + 20.0, p_other, 20.0)]
    # A target-lane obstacle alongside for the whole horizon leaves no lane change (d_2 > eps_y).
    blocked = [*centre, ObstacleState(vehicle.p_x, p_tar, vehicle.v)]
    for base, feasible in (([*centre, *targets], True), (blocked, False)):
        alone = by_label(planners.plan("E", vehicle, base)[1])[label]
        crowded = by_label(planners.plan("E", vehicle, [ignored[0], *base, ignored[1]])[1])[label]
        assert alone.feasible is feasible and crowded.feasible is feasible
        if feasible:
            for name in ("p_x", "p_y", "v_x", "a_x", "v_y", "a_y"):
                np.testing.assert_allclose(getattr(crowded.trajectory, name),
                                           getattr(alone.trajectory, name), atol=TOL)
            assert crowded.cost == pytest.approx(alone.cost, abs=TOL)

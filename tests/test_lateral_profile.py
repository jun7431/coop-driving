"""lateral_profile.tex: common cubic lateral profile of FCP and lane keeping."""
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import Obstacle
from coop.planners.fcp import FcpPlanner
from coop.planners.lane_keeping import LaneKeepingPlanner
from coop.planners.lateral import (
    cubic_coefficients, evaluate, is_feasible, lateral_profile, road_half_width, settling_times,
)
from coop.scene import Mode, ObstacleState, VehicleState
from coop.simulation import Planners


@pytest.fixture(scope="module")
def config():
    return load_config()


def profile(config, p_y0, v_y0, p_cen, width=None):
    width = config.scene.W_E if width is None else width
    return lateral_profile(p_y0, v_y0, p_cen, width, config.scene, config.planner,
                           config.solver.constraint_tol)


INITIAL = [(0.0, 0.0, 0.0), (1.2, 0.0, 0.0), (-1.7, 0.0, 0.0), (1.0, 0.9, 0.0),
           (3.0, -1.4, 3.6), (-0.3, 0.4, 0.0), (-2.0, -1.0, -3.6), (0.1, 1.5, 0.0)]


@pytest.mark.parametrize("p_y0, v_y0, p_cen", INITIAL)
def test_boundary_conditions_and_hold(config, p_y0, v_y0, p_cen):
    """Sec. 1 and 3: p_y(0), v_y(0) from the selected state; centre at rest from T_y* on."""
    P = config.planner
    lat = profile(config, p_y0, v_y0, p_cen)
    assert lat is not None
    p, v, a = evaluate(lat.coefficients, [0.0, lat.T_y])
    assert (p[0], v[0]) == (p_y0, v_y0)
    assert p[1] == pytest.approx(p_cen, abs=1e-9) and v[1] == pytest.approx(0.0, abs=1e-9)
    assert lat.p_y[0] == p_y0 and lat.v_y[0] == v_y0
    t = P.h * np.arange(P.N + 1)
    after = t > lat.T_y
    assert np.all(lat.p_y[after] == p_cen) and np.all(lat.v_y[after] == 0.0)
    assert np.all(lat.a_y[after[:-1]] == 0.0)
    p_s, v_s, _ = evaluate(lat.coefficients, t[~after])               # samples t = k h
    np.testing.assert_allclose(lat.p_y[~after], p_s, atol=1e-12)
    np.testing.assert_allclose(lat.v_y[~after], v_s, atol=1e-12)
    assert lat.p_y.shape == lat.v_y.shape == (P.N + 1,) and lat.a_y.shape == (P.N,)


@pytest.mark.parametrize("p_y0, v_y0, p_cen", INITIAL)
def test_selected_time_is_the_first_feasible_and_bounds_hold_densely(config, p_y0, v_y0, p_cen):
    """Sec. 2-3: T_y* = min feasible T_y; the bounds hold on all of [0, T_y*]."""
    P, scene, tol = config.planner, config.scene, config.solver.constraint_tol
    lat = profile(config, p_y0, v_y0, p_cen)
    times = settling_times(P)
    assert lat.T_y in times
    for T in times[times < lat.T_y - 1e-12]:
        c = cubic_coefficients(p_y0, v_y0, p_cen, float(T))
        assert not is_feasible(c, float(T), scene.W_E, scene, P, tol)
    p, v, a = evaluate(lat.coefficients, np.linspace(0.0, lat.T_y, 20001))
    assert np.all(np.abs(p) <= road_half_width(scene.W_E, scene) + tol)
    assert np.all(np.abs(v) <= P.v_y_max + tol) and np.all(np.abs(a) <= P.a_y_max + tol)


@pytest.mark.parametrize("seed", range(5))
def test_interior_extrema_are_checked(config, seed):
    """Sec. 2: the endpoint-plus-extrema test agrees with dense sampling of [0, T_y]."""
    P, scene = config.planner, config.scene
    rng = np.random.default_rng(seed)
    b = road_half_width(scene.W_E, scene)
    for _ in range(200):
        p_y0, v_y0 = rng.uniform(-b, b), rng.uniform(-P.v_y_max, P.v_y_max)
        p_cen, T = rng.choice([-3.6, 0.0, 3.6]), rng.uniform(P.T_y_min, P.T_y_max)
        c = cubic_coefficients(p_y0, v_y0, p_cen, T)
        p, v, a = evaluate(c, np.linspace(0.0, T, 20001))
        dense = (np.all(np.abs(p) <= b) and np.all(np.abs(v) <= P.v_y_max)
                 and np.all(np.abs(a) <= P.a_y_max))
        if dense:
            assert is_feasible(c, T, scene.W_E, scene, P, 0.0)
        else:                                       # violated by more than the sampling error
            margin = max(np.max(np.abs(p)) - b, np.max(np.abs(v)) - P.v_y_max,
                         np.max(np.abs(a)) - P.a_y_max)
            if margin > 1e-6:
                assert not is_feasible(c, T, scene.W_E, scene, P, 0.0)


def test_settling_times_follow_config(config):
    """Sec. 3: T_y^min + j dT_y <= T_y^max, with T_y^max = N h and dT_y = h."""
    times = settling_times(config.planner)
    assert len(times) == 91 and times[0] == 1.0 and times[-1] == pytest.approx(10.0)
    short = load_config(["planner.N=30", "planner.k_target=20"])
    assert settling_times(short.planner)[-1] == pytest.approx(3.0)


def test_initial_state_is_not_clipped_and_tolerance_applies(config):
    """Sec. 1: no clipping; Sec. 2 with solver.constraint_tol (team 2026-12-04)."""
    P, tol = config.planner, config.solver.constraint_tol
    assert profile(config, 0.0, P.v_y_max + 0.5 * tol, 0.0) is not None
    assert profile(config, 0.0, P.v_y_max + 2 * tol, 0.0) is None
    assert profile(config, 0.0, -P.v_y_max - 2 * tol, 0.0) is None


def test_infeasible_profile_discards_all_fcp_candidates_and_k(config):
    """fcp.tex Sec. 2 and ocp_lane_keeping.tex Sec. 2: no feasible T_y discards the candidates."""
    assert profile(config, 0.0, 3.0, 0.0) is None
    fcp = FcpPlanner(config).plan(0.0, 30.0, 0.0, 0.0, None)
    assert len(fcp) == 7 and not any(c.feasible for c in fcp)
    assert {c.reason for c in fcp} == {"lateral profile infeasible"}
    k = LaneKeepingPlanner(config).plan(0.0, 30.0, 0.0, 0.0, Obstacle(400.0, 0.0, 0.0, 5.0), None)
    assert not k.feasible and k.reason == "lateral profile infeasible"


def test_planners_build_one_profile_from_the_selected_state(config):
    """simulation.tex Sec. 1 step 3: one common profile from (p~_y0, v~_y0) to the current
    lane centre; all FCP candidates share it, and LK uses it in OAP mode."""
    planners = Planners(config)
    state = VehicleState(0.0, 0.9, 0.0, 30.0, v_x=30.0, v_y=0.6)    # lane 2, left of centre
    initial = {"p_x": 0.0, "v_x": 30.0, "p_y": 1.0, "v_y": 0.5}      # selected initial state
    expected = profile(config, 1.0, 0.5, 0.0)
    mode, cands = planners.plan("E", state, [ObstacleState(-500.0, 0.0, 0.0)], initial)
    assert mode is Mode.FCP
    feasible = [c for c in cands if c.feasible]
    assert len(feasible) > 1
    for c in feasible:
        np.testing.assert_array_equal(c.trajectory.p_y, expected.p_y)
        np.testing.assert_array_equal(c.trajectory.v_y, expected.v_y)
        assert c.cost_terms["T_y"] == expected.T_y
    mode, cands = planners.plan("E", state, [ObstacleState(200.0, 0.0, 20.0)], initial)
    assert mode is Mode.OAP
    k = next(c for c in cands if c.label == "K")
    assert k.feasible
    np.testing.assert_array_equal(k.trajectory.p_y, expected.p_y)
    np.testing.assert_array_equal(k.trajectory.v_y, expected.v_y)


def test_infeasible_selected_state_discards_fcp_in_the_loop_planner(config):
    planners = Planners(config)
    state = VehicleState(0.0, 0.0, 0.0, 30.0, v_x=30.0, v_y=0.0)
    initial = {"p_x": 0.0, "v_x": 30.0, "p_y": 0.0, "v_y": config.planner.v_y_max + 0.1}
    mode, cands = planners.plan("E", state, [ObstacleState(-500.0, 0.0, 0.0)], initial)
    assert mode is Mode.FCP and not any(c.feasible for c in cands)

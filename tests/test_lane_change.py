"""Lane-change QP: properties stated in ocp_lane_change.tex."""
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import Obstacle, integrate
from coop.planners.lane_change import (
    LaneChangePlanner,
    longitudinal_profile,
    overlap_window,
)

TOL = 1e-6
W = 3.6
L_EGO = 5.0


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def planner(config):
    return LaneChangePlanner(config)


def plan(planner, obstacles, p_y0=0.0, v_y0=0.0, v_x0=30.0, p_y_des=W):
    return {c.label: c for c in planner.plan(0.0, v_x0, p_y0, v_y0, p_y_des, L_EGO, obstacles)}


def check_constraints(config, c, p_min, p_max, p_target):
    P = config.planner
    T = c.trajectory
    p, v = integrate(T.p_y[0], T.v_y[0], T.a_y, P.h)
    np.testing.assert_allclose(T.p_y, p, atol=1e-9)
    np.testing.assert_allclose(T.v_y, v, atol=1e-9)
    assert np.all(T.p_y >= p_min - TOL) and np.all(T.p_y <= p_max + TOL)
    assert np.all(np.abs(T.v_y) <= P.v_y_max + TOL)
    assert np.all(np.abs(T.a_y) <= P.a_y_max + TOL)
    assert abs(T.p_y[-1] - p_target) <= P.eps_y + TOL
    assert abs(T.v_y[-1]) <= TOL


def test_default_scene_first_decision(config, planner):
    """scenario.tex Sec. 3: at t=0 the windows of L and R are empty; lane costs
    are <= eps_y (L) and 2 W_lane (R) for p_y_des = lane 1."""
    c = plan(planner, [Obstacle(400.0, 0.0, 0.0, 5.0)])
    d_1 = config.planner.d_1
    assert c["L"].feasible and c["R"].feasible
    assert c["L"].cost_terms["windows"] == [[None], []]
    assert c["R"].cost_terms["windows"] == [[None], []]
    check_constraints(config, c["L"], -W / 2, W + d_1, W)
    check_constraints(config, c["R"], -W - d_1, W / 2, -W)
    assert c["L"].cost_terms["C_lane"] <= config.planner.eps_y + TOL
    assert c["R"].cost_terms["C_lane"] == pytest.approx(2 * W, abs=config.planner.eps_y + TOL)


def test_cost_formula(config, planner):
    w = config.cost
    for c in plan(planner, []).values():
        T = c.trajectory
        s = np.maximum(np.abs(T.a_y) - config.planner.a_y_soft, 0.0)
        j_opt = w.r_a * np.sum(T.a_y ** 2) + w.r_s * np.sum(s ** 2)
        progress = (T.p_x[-1] - T.p_x[0]) + w.T_term * T.v_x[-1]
        lane = abs(W - T.p_y[-1])
        assert c.cost == pytest.approx(j_opt - w.w_p * progress + w.w_l * lane, abs=1e-5)


@pytest.mark.parametrize("v_x0", [25.0, 30.0, 33.0])
def test_longitudinal_profile(config, v_x0):
    P = config.planner
    p, v, a = longitudinal_profile(10.0, v_x0, P.v_x_steady, P.a_x_set, P.N, P.h)
    t = P.h * np.arange(P.N + 1)
    t_s = abs(P.v_x_steady - v_x0) / P.a_x_set
    expected_v = np.where(t < t_s, v_x0 + np.sign(P.v_x_steady - v_x0) * P.a_x_set * t, P.v_x_steady)
    np.testing.assert_allclose(v, expected_v, atol=1e-12)
    assert p[0] == 10.0 and np.all(np.diff(p) > 0)
    np.testing.assert_allclose(a, np.diff(v) / P.h)
    assert np.all(np.abs(a) <= P.a_x_set + 1e-12)


def test_overlap_window_spans_first_to_last_overlap(config):
    P = config.planner
    p_ego = 30.0 * P.h * np.arange(P.N + 1)
    window = overlap_window(p_ego, Obstacle(60.0, 0.0, 0.0, 5.0), L_EGO, P.d_x_margin, P.N, P.h)
    # ocp_lane_change.tex Sec. 3: |30 t - 60| <= (L_ego + L_j)/2 + d_x^margin = d
    #   <=>  (60 - d)/30 <= t <= (60 + d)/30, with t = k h inside the horizon
    d = (L_EGO + 5.0) / 2 + P.d_x_margin
    first = max(0, int(np.ceil((60.0 - d) / (30.0 * P.h) - 1e-9)))
    last = min(P.N, int(np.floor((60.0 + d) / (30.0 * P.h) + 1e-9)))
    assert (window.start, window.stop - 1) == (first, last)
    assert not overlap_window(p_ego, Obstacle(400.0, 0.0, 0.0, 5.0), L_EGO, P.d_x_margin, P.N, P.h)


def test_centre_obstacle_forces_separation_in_window(config, planner):
    P = config.planner
    c = plan(planner, [Obstacle(110.0, 0.0, 0.0, 5.0)])["L"]
    assert c.feasible
    (k1, k2), = c.cost_terms["windows"][0]
    assert k1 > 0
    assert np.all(c.trajectory.p_y[k1:k2 + 1] >= P.d_2 - TOL)          # sigma = +1
    check_constraints(config, c, -W / 2, W + P.d_1, W)


def test_obstacle_too_close_makes_both_infeasible(planner):
    c = plan(planner, [Obstacle(60.0, 0.0, 0.0, 5.0)])
    assert not c["L"].feasible and not c["R"].feasible


def test_target_lane_obstacle_alongside_blocks_that_side_only(config, planner):
    c = plan(planner, [Obstacle(-5.0, W, 30.0, 5.0)])                  # beside E in lane 1
    assert not c["L"].feasible
    assert c["R"].feasible


def test_obstacles_in_other_lanes_are_ignored(planner):
    base = plan(planner, [])
    other = plan(planner, [Obstacle(0.0, -W, 30.0, 5.0)])              # lane 3, beside E
    assert other["L"].cost == pytest.approx(base["L"].cost, abs=1e-9)
    assert other["L"].cost_terms["windows"] == [[], []]


def test_measured_position_in_current_lane_is_not_projected(planner):
    """Corridor reaches the current-lane edge (Sec. 1), so p_y0 inside the lane is kept,
    also in the middle of a lane change."""
    for p_y0 in (-0.01, 1.0, W / 2):
        for c in plan(planner, [], p_y0=p_y0).values():
            assert c.feasible and c.trajectory.p_y[0] == p_y0


def test_lateral_speed_is_projected(config, planner):
    P = config.planner
    c = plan(planner, [], v_y0=2.0)["L"]
    assert c.feasible and c.trajectory.v_y[0] == P.v_y_max
    c = plan(planner, [], v_y0=-2.0)["L"]
    assert c.feasible and c.trajectory.v_y[0] == -P.v_y_max
    # Moving right at -v_y_max needs v^2 / (2 a_y_max) = 0.375 m to stop above -W/2.
    assert not plan(planner, [], p_y0=-1.5, v_y0=-2.0)["L"].feasible


def test_missing_target_lane_is_not_generated(planner):
    left_lane = plan(planner, [], p_y0=W)
    assert not left_lane["L"].feasible and left_lane["L"].reason == "no target lane"
    assert left_lane["R"].feasible
    right_lane = plan(planner, [], p_y0=-W)
    assert not right_lane["R"].feasible and right_lane["R"].reason == "no target lane"


def test_current_lane_comes_from_the_measured_position(planner):
    """Team 2026-12-03: the current lane (and so the target lane) is set by the measured p_y,
    while the QP starts from the selected p_y0. Lane 2 is |p_y| < W/2."""
    measured, selected = W / 2 - 0.1, W / 2 + 0.1
    by_measured = {c.label: c for c in planner.plan(0.0, 30.0, selected, 0.0, W, L_EGO, [],
                                                    lane_p_y=measured)}
    assert by_measured["L"].feasible and by_measured["L"].trajectory.p_y[0] == selected
    by_selected = plan(planner, [], p_y0=selected)
    assert by_selected["L"].reason == "no target lane"        # selected p_y0 alone: lane 1


def test_window_includes_a_sample_on_the_boundary_despite_rounding(config):
    """Sec. 4 (|dx| <= d_safe) with planner.window_tol (team 2026-12-03): a sample whose computed
    distance exceeds d_safe only by rounding error is inside the window."""
    P = config.planner
    d_safe = (L_EGO + 5.0) / 2 + P.d_x_margin
    p_ego = 30.0 * P.h * np.arange(P.N + 1)
    p_obs = p_ego[15] + d_safe + 1e-12               # on the boundary up to rounding at k = 15
    obstacle = Obstacle(p_obs, 0.0, 0.0, 5.0)
    assert overlap_window(p_ego, obstacle, L_EGO, P.d_x_margin, P.N, P.h).start == 16
    window = overlap_window(p_ego, obstacle, L_EGO, P.d_x_margin, P.N, P.h, P.window_tol)
    assert window.start == 15


def test_boundary_coincidence_does_not_break_an_ongoing_lane_change():
    """Grid case B (outputs/grid_my075): E at 32 m/s reaches the S window boundary exactly at
    t = 2.1 s; the window must not grow between cycles, so the lane change completes."""
    from coop.simulation import run_simulation, summary
    # Regression of a scene found with the earlier 10 m longitudinal margins: kept at those values.
    result = run_simulation(load_config(["scene.D_obs=80", "scene.v0_E=32", "selection.m_x=10.0",
                                         "planner.d_x_margin=10.0"]), clock=lambda: 0.0)
    assert result.fallback_time is None
    assert all(t is None for t in summary(result)["first_contact"].values())

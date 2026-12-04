"""Lane-keeping QCQP/SOCP: properties stated in ocp_lane_keeping.tex."""
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import Obstacle, integrate
from coop.planners.lane_keeping import LaneKeepingPlanner
from coop.planners.lateral import lateral_profile

TOL = 1e-6
W = 3.6


def at_centre(config, p_y):
    """lateral_profile.tex: starting at the lane centre at rest, the profile holds the centre."""
    return lateral_profile(p_y, 0.0, p_y, config.scene.W_E, config.scene, config.planner,
                           config.solver.constraint_tol)


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def planner(config):
    return LaneKeepingPlanner(config)


@pytest.fixture(scope="module")
def short():
    """Short horizon (1 s), where the terminal braking condition decides feasibility."""
    config = load_config(["planner.N=10", "planner.k_target=5"])
    return config, LaneKeepingPlanner(config)


def check_constraints(config, c, obstacle, v_x0):
    P = config.planner
    T = c.trajectory
    p, v = integrate(0.0, v_x0, T.a_x, P.h)
    np.testing.assert_allclose(T.p_x, p, atol=1e-9)
    np.testing.assert_allclose(T.v_x, v, atol=1e-9)
    assert T.v_x[0] == v_x0
    assert np.all(T.v_x >= -TOL) and np.all(T.v_x <= P.v_x_steady + TOL)
    assert np.all(np.abs(T.a_x) <= P.a_x_max + TOL)
    p_obs = obstacle.predict(P.N, P.h)
    assert np.all(p_obs[:-1] - T.p_x[:-1] >= P.d_safe - TOL)           # gap, k = 0..N-1
    u = max(T.v_x[-1] - obstacle.v_x, 0.0)                             # smallest admissible u_N
    a_brake = c.cost_terms["a_brake"]
    assert u ** 2 <= 2 * a_brake * (p_obs[-1] - T.p_x[-1] - P.d_safe) + TOL
    assert np.all(T.p_y == 0.0) and np.all(T.v_y == 0.0)              # lane centre fixed


def test_default_scene_first_decision(config, planner):
    """scenario.tex Sec. 3: at t=0 the terminal braking condition holds with a_x_soft."""
    S = Obstacle(400.0, 0.0, 0.0, 5.0)
    c = planner.plan(0.0, 30.0, 0.0, W, S, at_centre(config, 0.0))
    assert c.feasible and c.cost_terms["j"] == 0
    assert c.cost_terms["a_brake"] == config.planner.a_x_soft
    check_constraints(config, c, S, 30.0)


@pytest.mark.parametrize("distance, v_obs", [(200.0, 0.0), (120.0, 0.0), (60.0, 20.0), (40.0, 28.0)])
def test_feasible_candidates_satisfy_all_constraints(config, planner, distance, v_obs):
    S = Obstacle(distance, 0.0, v_obs, 5.0)
    c = planner.plan(0.0, 30.0, 0.0, W, S, at_centre(config, 0.0))
    assert c.feasible
    check_constraints(config, c, S, 30.0)


def test_brake_levels(config, planner):
    P = config.planner
    assert planner.brake_levels() == [2.0, 3.0, 4.0, 5.0, 6.0]
    odd = LaneKeepingPlanner(load_config(["planner.delta_a_x=1.5"]))
    assert odd.brake_levels() == [2.0, 3.5, 5.0, P.a_x_max]


@pytest.mark.parametrize("distance", [90.0, 100.0, 114.0])
def test_brake_parameter_is_the_smallest_feasible_level(short, distance):
    """Sec. 3: increase j until feasible; lower levels must have been infeasible."""
    config, planner = short
    S = Obstacle(distance, 0.0, 0.0, 5.0)
    c = planner.plan(0.0, 30.0, 0.0, W, S, at_centre(config, 0.0))
    assert c.feasible and c.cost_terms["j"] > 0
    check_constraints(config, c, S, 30.0)
    for level in planner.brake_levels():
        if level >= c.cost_terms["a_brake"]:
            break
        assert not planner.solve_with(level, 0.0, 30.0, S)[0]


def test_infeasible_at_max_braking_is_discarded(config, planner, short):
    # Stopping from 30 m/s at a_x_max needs 75 m plus d_safe = 90 m > 80 m.
    c = planner.plan(0.0, 30.0, 0.0, W, Obstacle(80.0, 0.0, 0.0, 5.0), at_centre(config, 0.0))
    assert not c.feasible
    assert [level for level, _ in c.cost_terms["tried"]] == planner.brake_levels()
    # Already inside d_safe at k = 0.
    assert not planner.plan(0.0, 30.0, 0.0, W, Obstacle(10.0, 0.0, 30.0, 5.0),
                            at_centre(config, 0.0)).feasible
    short_config, planner_short = short
    assert not planner_short.plan(0.0, 30.0, 0.0, W, Obstacle(80.0, 0.0, 0.0, 5.0),
                                  at_centre(short_config, 0.0)).feasible


def test_initial_speed_is_projected(config, planner):
    S = Obstacle(400.0, 0.0, 0.0, 5.0)
    c = planner.plan(0.0, 30.4, 0.0, W, S, at_centre(config, 0.0))
    assert c.feasible and c.trajectory.v_x[0] == config.planner.v_x_steady
    assert planner.plan(0.0, 25.0, 0.0, W, S, at_centre(config, 0.0)).trajectory.v_x[0] == 25.0


def test_cost_is_objective_plus_lane_term(config, planner):
    w = config.cost
    c = planner.plan(0.0, 30.0, 0.0, W, Obstacle(150.0, 0.0, 0.0, 5.0), at_centre(config, 0.0))
    T = c.trajectory
    s = np.maximum(np.abs(T.a_x) - config.planner.a_x_soft, 0.0)
    j_opt = (-w.w_p * ((T.p_x[-1] - T.p_x[0]) + w.T_term * T.v_x[-1])
             + w.r_a * np.sum(T.a_x ** 2) + w.r_s * np.sum(s ** 2))
    assert c.cost_terms["J_opt"] == pytest.approx(j_opt, abs=1e-5)
    assert c.cost == pytest.approx(j_opt + w.w_l * W, abs=1e-5)
    assert c.cost_terms["C_lane"] == W


def test_negative_initial_speed_is_clipped_to_zero(config, planner):
    """ocp_lane_keeping.tex Sec. 2: v_x,0 = max(0, min(v~_x,0, v_x_steady))."""
    c = planner.plan(0.0, -0.5, 0.0, W, Obstacle(400.0, 0.0, 0.0, 5.0), at_centre(config, 0.0))
    assert c.feasible and c.trajectory.v_x[0] == 0.0

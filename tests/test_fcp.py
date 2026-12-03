"""Free-cruise planning: properties stated in fcp.tex."""
import cvxpy as cp
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import accept, integrate
from coop.planners.fcp import FcpPlanner

TOL = 1e-6


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def planner(config):
    return FcpPlanner(config)


def by_label(candidates):
    return {c.label: c for c in candidates}


@pytest.mark.parametrize("v0", [0.0, 2.0, 20.0, 35.0, 38.0, 40.0])
def test_feasible_candidates_satisfy_all_constraints(config, planner, v0):
    P = config.planner
    for c in planner.plan(-100.0, v0, 3.6, 3.6):
        if not c.feasible:
            continue
        T = c.trajectory
        p, v = integrate(-100.0, v0, T.a_x, P.h)
        np.testing.assert_allclose(T.p_x, p, atol=1e-9)          # dynamics
        np.testing.assert_allclose(T.v_x, v, atol=1e-9)
        assert T.p_x[0] == -100.0 and T.v_x[0] == v0              # initial state
        assert np.all(T.v_x >= -TOL) and np.all(T.v_x <= P.v_x_max + TOL)
        assert np.all(np.abs(T.a_x) <= P.a_x_max + TOL)
        np.testing.assert_allclose(T.v_x[P.k_target:], c.cost_terms["v_tar"], atol=TOL)
        assert np.all(T.p_y == 3.6) and np.all(T.v_y == 0)        # fixed lateral position
        sign = {"A": T.a_x >= -TOL, "C": T.a_x == 0, "D": T.a_x <= TOL}[c.label]
        assert np.all(sign)


def test_target_speeds(config, planner):
    P = config.planner
    c = by_label(planner.plan(0.0, 30.0, 0.0, 0.0))
    assert c["A"].cost_terms["v_tar"] == 30.0 + P.delta_v_A
    assert c["C"].cost_terms["v_tar"] == 30.0
    assert c["D"].cost_terms["v_tar"] == 30.0 - P.delta_v_D


def test_unreachable_targets_are_discarded(config, planner):
    P = config.planner
    # A above the hard speed bound, D below zero.
    high = by_label(planner.plan(0.0, P.v_x_max - P.delta_v_A + 0.5, 0.0, 0.0))
    assert not high["A"].feasible and high["C"].feasible and high["D"].feasible
    low = by_label(planner.plan(0.0, P.delta_v_D - 0.5, 0.0, 0.0))
    assert not low["D"].feasible and low["C"].feasible and low["A"].feasible
    # Target not reachable by k_target under a_x_max.
    quick = FcpPlanner(load_config(["planner.k_target=1"]))
    c = by_label(quick.plan(0.0, 30.0, 0.0, 0.0))
    assert not c["A"].feasible and not c["D"].feasible and c["C"].feasible


def test_constant_speed_candidate_is_exact(config, planner):
    P = config.planner
    C = by_label(planner.plan(5.0, 30.0, 0.0, 0.0))["C"]
    assert np.all(C.trajectory.a_x == 0) and np.all(C.trajectory.v_x == 30.0)
    np.testing.assert_allclose(C.trajectory.p_x, 5.0 + 30.0 * P.h * np.arange(P.N + 1))


def test_cost_is_qp_objective_plus_lane_term(config, planner):
    w, P = config.cost, config.planner
    for c in planner.plan(0.0, 30.0, 0.0, 3.6):
        T = c.trajectory
        s = np.maximum(np.abs(T.a_x) - P.a_x_soft, 0.0)
        j_opt = (-w.w_p * ((T.p_x[-1] - T.p_x[0]) + w.T_term * T.v_x[-1])
                 + w.r_a * np.sum(T.a_x ** 2) + w.r_s * np.sum(s ** 2))
        assert c.cost_terms["J_opt"] == pytest.approx(j_opt, abs=1e-5)
        assert c.cost == pytest.approx(j_opt + w.w_l * 3.6, abs=1e-5)


def test_solution_is_no_worse_than_a_feasible_ramp(config, planner):
    """The QP optimum must not cost more than a hand-built feasible trajectory."""
    P, w = config.planner, config.cost
    for label, dv in (("A", P.delta_v_A), ("D", -P.delta_v_D)):
        c = by_label(planner.plan(0.0, 30.0, 0.0, 0.0))[label]
        a = np.zeros(P.N)
        a[:P.k_target] = dv / (P.k_target * P.h)              # constant ramp, within a_x_soft
        p, v = integrate(0.0, 30.0, a, P.h)
        ramp = (-w.w_p * ((p[-1] - p[0]) + w.T_term * v[-1]) + w.r_a * np.sum(a ** 2))
        assert c.cost_terms["J_opt"] <= ramp + 1e-6


def test_solver_status_rule(config):
    solver = config.solver
    assert accept(cp.OPTIMAL, 0.0, solver)[0]
    assert accept(cp.OPTIMAL_INACCURATE, 0.0, solver)[0]
    assert not accept(cp.OPTIMAL_INACCURATE, 10 * solver.constraint_tol, solver)[0]
    assert not accept(cp.OPTIMAL, 10 * solver.constraint_tol, solver)[0]
    assert not accept(cp.INFEASIBLE, 0.0, solver)[0]
    strict = load_config(["solver.accept_inaccurate=false"]).solver
    assert not accept(cp.OPTIMAL_INACCURATE, 0.0, strict)[0]


def test_selected_initial_speed_is_clipped(config, planner):
    """fcp.tex Sec. 2: v_x,0 = max(0, min(v~_x,0, v_x_max)) for every candidate."""
    P = config.planner
    high = by_label(planner.plan(0.0, P.v_x_max + 1.0, 0.0, 0.0))
    assert high["C"].feasible and high["C"].trajectory.v_x[0] == P.v_x_max
    low = by_label(planner.plan(0.0, -0.5, 0.0, 0.0))
    assert low["C"].feasible and low["C"].trajectory.v_x[0] == 0.0

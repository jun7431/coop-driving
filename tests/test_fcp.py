"""Free-cruise planning: properties stated in fcp.tex."""
import cvxpy as cp
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import accept, integrate
from coop.planners.fcp import FcpPlanner, fcp_index
from coop.planners.lateral import lateral_profile

TOL = 1e-6


@pytest.fixture(scope="module")
def config():
    return load_config()


@pytest.fixture(scope="module")
def planner(config):
    return FcpPlanner(config)


def at_centre(config, p_y):
    """lateral_profile.tex: starting at the lane centre at rest, the profile holds the centre."""
    return lateral_profile(p_y, 0.0, p_y, config.scene.W_E, config.scene, config.planner,
                           config.solver.constraint_tol)


def by_label(candidates):
    return {c.label: c for c in candidates}


@pytest.mark.parametrize("v0", [0.0, 2.0, 20.0, 35.0, 38.0, 40.0])
def test_feasible_candidates_satisfy_all_constraints(config, planner, v0):
    P = config.planner
    for c in planner.plan(-100.0, v0, 3.6, 3.6, at_centre(config, 3.6)):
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
        j = fcp_index(c.label)
        sign = T.a_x >= -TOL if j > 0 else (T.a_x == 0 if j == 0 else T.a_x <= TOL)
        assert np.all(sign)


def test_seven_candidates_with_target_speeds(config, planner):
    """fcp.tex Sec. 1-2: j = -3..3, v_x^tar,j = v_x,0 + j delta_v."""
    P = config.planner
    assert P.fcp_j_max == 3 and P.delta_v == 3.0
    c = by_label(planner.plan(0.0, 20.0, 0.0, 0.0, at_centre(config, 0.0)))
    assert list(c) == ["-3", "-2", "-1", "0", "+1", "+2", "+3"]
    for label, cand in c.items():
        assert cand.feasible
        assert cand.cost_terms["v_tar"] == 20.0 + fcp_index(label) * P.delta_v


def test_out_of_range_targets_are_discarded_before_solving(config, planner, monkeypatch):
    """fcp.tex Sec. 4: discard unless 0 <= v_tar <= v_x_max; such candidates are not solved."""
    P = config.planner
    solved = []
    import coop.planners.fcp as fcp_module
    real = fcp_module.solve
    monkeypatch.setattr(fcp_module, "solve", lambda problem, solver: solved.append(1) or real(problem, solver))
    v0 = P.v_x_max - 2 * P.delta_v + 0.5            # +2 and +3 exceed v_x_max
    high = by_label(planner.plan(0.0, v0, 0.0, 0.0, at_centre(config, 0.0)))
    assert [l for l, c in high.items() if not c.feasible] == ["+2", "+3"]
    assert all(high[l].status == "discarded" for l in ("+2", "+3"))
    assert len(solved) == 4                         # -3, -2, -1, +1; j = 0 is built directly
    solved.clear()
    low = by_label(planner.plan(0.0, P.delta_v - 0.5, 0.0, 0.0, at_centre(config, 0.0)))   # -1, -2, -3 below zero
    assert [l for l, c in low.items() if not c.feasible] == ["-3", "-2", "-1"]
    assert all(low[l].status == "discarded" for l in ("-3", "-2", "-1"))
    assert len(solved) == 3
    edge = by_label(planner.plan(0.0, P.v_x_max - P.delta_v, 0.0, 0.0, at_centre(config, 0.0)))   # v_tar = v_x_max is kept
    assert edge["+1"].feasible and not edge["+2"].feasible


def test_unreachable_targets_are_discarded_before_solving(config):
    """fcp.tex Sec. 4: discard unless |j delta_v| <= a_x_max k_target h."""
    P = config.planner
    k = 2                                           # a_x_max k h = 1.2 < delta_v
    quick_config = load_config([f"planner.k_target={k}"])
    quick = FcpPlanner(quick_config)
    c = by_label(quick.plan(0.0, 20.0, 0.0, 0.0, at_centre(quick_config, 0.0)))
    assert [l for l, x in c.items() if x.feasible] == ["0"]
    assert all(x.status == "discarded" for l, x in c.items() if l != "0")
    # |j delta_v| equal to the bound is kept.
    k = 5                                           # a_x_max k h = 3.0 = delta_v
    edge = FcpPlanner(load_config([f"planner.k_target={k}"]))
    assert edge.pre_solve_reason("+1", 20.0) == "" and edge.pre_solve_reason("-1", 20.0) == ""
    assert edge.pre_solve_reason("+2", 20.0) != "" and edge.pre_solve_reason("-2", 20.0) != ""


def test_candidate_range_follows_config():
    config = load_config(["planner.fcp_j_max=1", "planner.delta_v=2.0"])
    c = by_label(FcpPlanner(config).plan(0.0, 20.0, 0.0, 0.0, at_centre(config, 0.0)))
    assert [(l, x.cost_terms["v_tar"]) for l, x in c.items()] == [("-1", 18.0), ("0", 20.0), ("+1", 22.0)]


def test_constant_speed_candidate_is_exact(config, planner):
    P = config.planner
    C = by_label(planner.plan(5.0, 30.0, 0.0, 0.0, at_centre(config, 0.0)))["0"]
    assert np.all(C.trajectory.a_x == 0) and np.all(C.trajectory.v_x == 30.0)
    np.testing.assert_allclose(C.trajectory.p_x, 5.0 + 30.0 * P.h * np.arange(P.N + 1))


def test_cost_is_qp_objective_plus_lane_term(config, planner):
    w, P = config.cost, config.planner
    for c in planner.plan(0.0, 30.0, 0.0, 3.6, at_centre(config, 0.0)):
        T = c.trajectory
        s = np.maximum(np.abs(T.a_x) - P.a_x_soft, 0.0)
        j_opt = (-w.w_p * ((T.p_x[-1] - T.p_x[0]) + w.T_term * T.v_x[-1])
                 + w.r_a * np.sum(T.a_x ** 2) + w.r_s * np.sum(s ** 2))
        assert c.cost_terms["J_opt"] == pytest.approx(j_opt, abs=1e-5)
        assert c.cost == pytest.approx(j_opt + w.w_l * 3.6, abs=1e-5)


def test_solution_is_no_worse_than_a_feasible_ramp(config, planner):
    """The QP optimum must not cost more than a hand-built feasible trajectory."""
    P, w = config.planner, config.cost
    for label in ("-3", "-2", "-1", "+1", "+2", "+3"):
        c = by_label(planner.plan(0.0, 30.0, 0.0, 0.0, at_centre(config, 0.0)))[label]
        a = np.zeros(P.N)
        a[:P.k_target] = fcp_index(label) * P.delta_v / (P.k_target * P.h)   # constant ramp
        p, v = integrate(0.0, 30.0, a, P.h)
        s = np.maximum(np.abs(a) - P.a_x_soft, 0.0)                         # slack above a_x_soft
        ramp = (-w.w_p * ((p[-1] - p[0]) + w.T_term * v[-1]) + w.r_a * np.sum(a ** 2)
                + w.r_s * np.sum(s ** 2))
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
    high = by_label(planner.plan(0.0, P.v_x_max + 1.0, 0.0, 0.0, at_centre(config, 0.0)))
    assert high["0"].feasible and high["0"].trajectory.v_x[0] == P.v_x_max
    low = by_label(planner.plan(0.0, -0.5, 0.0, 0.0, at_centre(config, 0.0)))
    assert low["0"].feasible and low["0"].trajectory.v_x[0] == 0.0

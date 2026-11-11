"""Cooperative selection: properties stated in cooperative_decision_making.tex."""
import itertools

import numpy as np
import pytest

from coop.config import load_config
from coop.cooperation import (
    UnsupportedSelection,
    VehiclePlan,
    collision_free,
    select_pair,
)
from coop.planners.common import Candidate, Trajectory
from coop.scene import Mode

N, H = 50, 0.1


@pytest.fixture(scope="module")
def sel():
    return load_config().selection


def straight(p_x0, v, p_y):
    k = np.arange(N + 1)
    return Trajectory(H, p_x0 + v * H * k, np.full(N + 1, float(p_y)), np.full(N + 1, float(v)),
                      np.zeros(N), np.zeros(N + 1), np.zeros(N))


def cand(label, cost, p_x0=0.0, v=30.0, p_y=0.0):
    return Candidate(label, True, straight(p_x0, v, p_y), cost)


def plan(name, mode, cands, p_x=0.0):
    return VehiclePlan(name, mode, p_x, 5.0, 2.0, tuple(cands))


def far_apart(mode_E, mode_O, costs_E, costs_O, x_E=0.0, x_O=-1000.0):
    """Candidates that never collide, with given costs."""
    E = plan("E", mode_E, [cand(l, c, x_E) for l, c in costs_E.items()], x_E)
    O = plan("O", mode_O, [cand(l, c, x_O, p_y=3.6) for l, c in costs_O.items()], x_O)
    return E, O


def test_collision_test_uses_closed_boxes_with_margins(sel):
    d_x, d_y = 5.0 + sel.m_x, 2.0 + sel.m_y
    a = cand("C", 0.0)
    assert not collision_free(a, cand("C", 0.0, p_x0=d_x), d_x, d_y)            # |dx| = d_x counts
    assert collision_free(a, cand("C", 0.0, p_x0=d_x + 1e-9), d_x, d_y)
    assert collision_free(a, cand("C", 0.0, p_y=d_y + 1e-9), d_x, d_y)
    # A single colliding step anywhere in k = 0..N makes the pair infeasible.
    b = cand("C", 0.0, p_x0=-d_x - 20.0, v=30.0 + 20.0 / (N * H))
    assert not collision_free(a, b, d_x, d_y)


def test_colliding_pairs_are_never_selected(sel):
    # O's cheapest candidate rides beside E's cheapest one; every other pair is apart.
    E = plan("E", Mode.OAP, [cand("K", -100.0), cand("L", 0.0, p_y=20.0), cand("R", 5.0, p_y=-20.0)])
    O = plan("O", Mode.FCP, [cand("C", -100.0, p_y=1.0), cand("A", 0.0, p_x0=-500.0),
                             cand("D", 1.0, p_x0=-900.0)], -500.0)
    d = select_pair(E, O, sel)
    assert ("K", "C") not in d.feasible_pairs
    assert len(d.feasible_pairs) == 8
    assert d.pair in d.feasible_pairs
    assert d.pair == min(d.feasible_pairs, key=d.joint_costs.get)


def test_lowest_joint_cost_is_selected(sel):
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 1.0, "R": 3.0, "K": 2.0}, {"A": 5.0, "C": 0.5, "D": 4.0})
    d = select_pair(E, O, sel)
    assert d.pair == ("L", "C") and not d.tie_broken and not d.fallback
    assert len(d.feasible_pairs) == 9
    assert d.joint_costs[("L", "C")] == 1.5


def test_infeasible_candidates_are_not_considered(sel):
    E = plan("E", Mode.OAP, [cand("K", 0.0), Candidate("L", False, reason="x")])
    O = plan("O", Mode.FCP, [cand("C", 0.0, -1000.0, p_y=3.6)], -1000.0)
    assert select_pair(E, O, sel).feasible_pairs == (("K", "C"),)


def test_empty_feasible_set_gives_fallback(sel):
    E = plan("E", Mode.OAP, [cand("K", 0.0)])
    O = plan("O", Mode.FCP, [cand("C", 0.0, p_x0=1.0)])
    d = select_pair(E, O, sel)
    assert d.fallback and d.pair is None and d.feasible_pairs == ()
    assert select_pair(plan("E", Mode.OAP, []), O, sel).fallback


@pytest.mark.parametrize("oap_is_E", [True, False])
def test_fcp_oap_tie_breaking_preferences(sel, oap_is_E):
    """OAP: K > R > L; FCP: D > C > A."""
    oap = {"L": 0.0, "R": 0.0, "K": 0.0}
    fcp = {"A": 0.0, "C": 0.0, "D": 0.0}
    if oap_is_E:
        E, O = far_apart(Mode.OAP, Mode.FCP, oap, fcp)
        assert select_pair(E, O, sel).pair == ("K", "D")
        E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "R": 0.0}, {"A": 0.0, "C": 0.0})
        assert select_pair(E, O, sel).pair == ("R", "C")
    else:
        E, O = far_apart(Mode.FCP, Mode.OAP, fcp, oap)
        assert select_pair(E, O, sel).pair == ("D", "K")
        E, O = far_apart(Mode.FCP, Mode.OAP, {"A": 0.0, "C": 0.0}, {"L": 0.0, "R": 0.0})
        assert select_pair(E, O, sel).pair == ("C", "R")


def test_fcp_oap_compares_oap_candidate_first(sel):
    """M = {(K,A), (L,D), (L,A)} after (K,D) collides: OAP first gives K, so (K,A);
    comparing the FCP candidate first would give (L,D)."""
    E = plan("E", Mode.OAP, [cand("K", 0.0), cand("L", 0.0, p_y=20.0)])
    O = plan("O", Mode.FCP, [cand("D", 0.0, p_y=1.0), cand("A", 0.0, p_x0=-1000.0, p_y=3.6)])
    d = select_pair(E, O, sel)
    assert set(d.minimizers) == {("K", "A"), ("L", "D"), ("L", "A")}
    assert d.tie_broken and d.pair == ("K", "A")


@pytest.mark.parametrize("E_in_front", [True, False])
def test_fcp_fcp_compares_front_candidate_first(sel, E_in_front):
    """Front: C > A > D; Rear: C > D > A. With (front A, rear D) colliding,
    M = {(A,A), (D,A), (D,D)}: front first gives A, so (A,A); rear first would give (D,D)."""
    x_front, x_rear = 0.0, -1000.0
    front = [cand("A", 0.0, x_front), cand("D", 0.0, x_front, p_y=20.0)]
    rear = [cand("A", 0.0, x_rear, p_y=-20.0), cand("D", 0.0, x_front, p_y=1.0)]  # rear D beside front A
    if E_in_front:
        E, O = plan("E", Mode.FCP, front, x_front), plan("O", Mode.FCP, rear, x_rear)
    else:
        E, O = plan("E", Mode.FCP, rear, x_rear), plan("O", Mode.FCP, front, x_front)
    d = select_pair(E, O, sel)
    assert len(d.minimizers) == 3 and d.tie_broken
    assert d.pair == ("A", "A")


def test_fcp_fcp_preferences_without_collisions(sel):
    E, O = far_apart(Mode.FCP, Mode.FCP, {"A": 0.0, "C": 0.0, "D": 0.0},
                     {"A": 0.0, "C": 0.0, "D": 0.0})
    assert select_pair(E, O, sel).pair == ("C", "C")
    E, O = far_apart(Mode.FCP, Mode.FCP, {"A": 0.0, "D": 0.0}, {"A": 0.0, "D": 0.0})
    assert select_pair(E, O, sel).pair == ("A", "D")          # E front: A; O rear: D


def test_fcp_fcp_tie_with_equal_px_stops(sel):
    E = plan("E", Mode.FCP, [cand("A", 0.0), cand("C", 0.0)], 0.0)
    O = plan("O", Mode.FCP, [cand("A", 0.0, p_y=10.0), cand("C", 0.0, p_y=10.0)], 0.0)
    with pytest.raises(UnsupportedSelection):
        select_pair(E, O, sel)
    # Without a tie the positions do not matter.
    O2 = plan("O", Mode.FCP, [cand("A", 0.0, p_y=10.0), cand("C", 1.0, p_y=10.0)], 0.0)
    E2 = plan("E", Mode.FCP, [cand("A", 0.0), cand("C", 1.0)], 0.0)
    assert select_pair(E2, O2, sel).pair == ("A", "A")


def test_oap_oap_stops(sel):
    E, O = far_apart(Mode.OAP, Mode.OAP, {"K": 0.0}, {"K": 0.0})
    with pytest.raises(UnsupportedSelection):
        select_pair(E, O, sel)


def test_tie_uses_absolute_tolerance(sel):
    atol = sel.tie_atol
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "K": 0.5 * atol}, {"C": 0.0})
    d = select_pair(E, O, sel)
    assert d.tie_broken and d.pair == ("K", "C")          # within atol: K > L
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "K": 2.0 * atol}, {"C": 0.0})
    d = select_pair(E, O, sel)
    assert not d.tie_broken and d.pair == ("L", "C")


def test_decision_does_not_depend_on_candidate_order(sel):
    costs_E = {"L": 0.0, "R": 0.0, "K": 0.0}
    costs_O = {"A": 0.0, "C": 0.0, "D": 0.0}
    E, O = far_apart(Mode.OAP, Mode.FCP, costs_E, costs_O)
    reference = select_pair(E, O, sel)
    for perm_E, perm_O in itertools.product(itertools.permutations(E.candidates),
                                            itertools.permutations(O.candidates)):
        d = select_pair(plan("E", E.mode, perm_E, E.p_x), plan("O", O.mode, perm_O, O.p_x), sel)
        assert d == reference


def test_labels_must_match_mode(sel):
    E = plan("E", Mode.OAP, [cand("C", 0.0)])
    O = plan("O", Mode.FCP, [cand("C", 0.0, -1000.0)], -1000.0)
    with pytest.raises(ValueError):
        select_pair(E, O, sel)

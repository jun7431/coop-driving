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
    a = cand("0", 0.0)
    assert not collision_free(a, cand("0", 0.0, p_x0=d_x), d_x, d_y)            # |dx| = d_x counts
    assert collision_free(a, cand("0", 0.0, p_x0=d_x + 1e-9), d_x, d_y)
    assert collision_free(a, cand("0", 0.0, p_y=d_y + 1e-9), d_x, d_y)
    # A single colliding step anywhere in k = 0..N makes the pair infeasible.
    b = cand("0", 0.0, p_x0=-d_x - 20.0, v=30.0 + 20.0 / (N * H))
    assert not collision_free(a, b, d_x, d_y)


def test_colliding_pairs_are_never_selected(sel):
    # O's cheapest candidate rides beside E's cheapest one; every other pair is apart.
    E = plan("E", Mode.OAP, [cand("K", -100.0), cand("L", 0.0, p_y=20.0), cand("R", 5.0, p_y=-20.0)])
    O = plan("O", Mode.FCP, [cand("0", -100.0, p_y=1.0), cand("+1", 0.0, p_x0=-500.0),
                             cand("-1", 1.0, p_x0=-900.0)], -500.0)
    d = select_pair(E, O, sel)
    assert ("K", "0") not in d.feasible_pairs
    assert len(d.feasible_pairs) == 8
    assert d.pair in d.feasible_pairs
    assert d.pair == min(d.feasible_pairs, key=d.joint_costs.get)


def test_lowest_joint_cost_is_selected(sel):
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 1.0, "R": 3.0, "K": 2.0}, {"+1": 5.0, "0": 0.5, "-1": 4.0})
    d = select_pair(E, O, sel)
    assert d.pair == ("L", "0") and not d.tie_broken and not d.fallback
    assert len(d.feasible_pairs) == 9
    assert d.joint_costs[("L", "0")] == 1.5


def test_infeasible_candidates_are_not_considered(sel):
    E = plan("E", Mode.OAP, [cand("K", 0.0), Candidate("L", False, reason="x")])
    O = plan("O", Mode.FCP, [cand("0", 0.0, -1000.0, p_y=3.6)], -1000.0)
    assert select_pair(E, O, sel).feasible_pairs == (("K", "0"),)


def test_empty_feasible_set_gives_fallback(sel):
    E = plan("E", Mode.OAP, [cand("K", 0.0)])
    O = plan("O", Mode.FCP, [cand("0", 0.0, p_x0=1.0)])
    d = select_pair(E, O, sel)
    assert d.fallback and d.pair is None and d.feasible_pairs == ()
    assert select_pair(plan("E", Mode.OAP, []), O, sel).fallback


@pytest.mark.parametrize("oap_is_E", [True, False])
def test_fcp_oap_tie_breaking_preferences(sel, oap_is_E):
    """OAP: K > R > L; FCP: -1 > 0 > +1 (subset of the full order, tested below)."""
    oap = {"L": 0.0, "R": 0.0, "K": 0.0}
    fcp = {"+1": 0.0, "0": 0.0, "-1": 0.0}
    if oap_is_E:
        E, O = far_apart(Mode.OAP, Mode.FCP, oap, fcp)
        assert select_pair(E, O, sel).pair == ("K", "-1")
        E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "R": 0.0}, {"+1": 0.0, "0": 0.0})
        assert select_pair(E, O, sel).pair == ("R", "0")
    else:
        E, O = far_apart(Mode.FCP, Mode.OAP, fcp, oap)
        assert select_pair(E, O, sel).pair == ("-1", "K")
        E, O = far_apart(Mode.FCP, Mode.OAP, {"+1": 0.0, "0": 0.0}, {"L": 0.0, "R": 0.0})
        assert select_pair(E, O, sel).pair == ("0", "R")


def test_fcp_oap_compares_oap_candidate_first(sel):
    """M = {(K,+1), (L,-1), (L,+1)} after (K,-1) collides: OAP first gives K, so (K,+1);
    comparing the FCP candidate first would give (L,-1)."""
    E = plan("E", Mode.OAP, [cand("K", 0.0), cand("L", 0.0, p_y=20.0)])
    O = plan("O", Mode.FCP, [cand("-1", 0.0, p_y=1.0), cand("+1", 0.0, p_x0=-1000.0, p_y=3.6)])
    d = select_pair(E, O, sel)
    assert set(d.minimizers) == {("K", "+1"), ("L", "-1"), ("L", "+1")}
    assert d.tie_broken and d.pair == ("K", "+1")


@pytest.mark.parametrize("E_in_front", [True, False])
def test_fcp_fcp_compares_front_candidate_first(sel, E_in_front):
    """Front: 0 > +1 > -1; Rear: 0 > -1 > +1. With (front +1, rear -1) colliding,
    M = {(+1,+1), (-1,+1), (-1,-1)}: front first gives +1, so (+1,+1); rear first would give (-1,-1)."""
    x_front, x_rear = 0.0, -1000.0
    front = [cand("+1", 0.0, x_front), cand("-1", 0.0, x_front, p_y=20.0)]
    rear = [cand("+1", 0.0, x_rear, p_y=-20.0), cand("-1", 0.0, x_front, p_y=1.0)]  # rear -1 beside front +1
    if E_in_front:
        E, O = plan("E", Mode.FCP, front, x_front), plan("O", Mode.FCP, rear, x_rear)
    else:
        E, O = plan("E", Mode.FCP, rear, x_rear), plan("O", Mode.FCP, front, x_front)
    d = select_pair(E, O, sel)
    assert len(d.minimizers) == 3 and d.tie_broken
    assert d.pair == ("+1", "+1")


def test_fcp_fcp_preferences_without_collisions(sel):
    E, O = far_apart(Mode.FCP, Mode.FCP, {"+1": 0.0, "0": 0.0, "-1": 0.0},
                     {"+1": 0.0, "0": 0.0, "-1": 0.0})
    assert select_pair(E, O, sel).pair == ("0", "0")
    E, O = far_apart(Mode.FCP, Mode.FCP, {"+1": 0.0, "-1": 0.0}, {"+1": 0.0, "-1": 0.0})
    assert select_pair(E, O, sel).pair == ("+1", "-1")          # E front: +1; O rear: -1


def test_fcp_fcp_tie_with_equal_px_stops(sel):
    E = plan("E", Mode.FCP, [cand("+1", 0.0), cand("0", 0.0)], 0.0)
    O = plan("O", Mode.FCP, [cand("+1", 0.0, p_y=10.0), cand("0", 0.0, p_y=10.0)], 0.0)
    with pytest.raises(UnsupportedSelection):
        select_pair(E, O, sel)
    # Without a tie the positions do not matter.
    O2 = plan("O", Mode.FCP, [cand("+1", 0.0, p_y=10.0), cand("0", 1.0, p_y=10.0)], 0.0)
    E2 = plan("E", Mode.FCP, [cand("+1", 0.0), cand("0", 1.0)], 0.0)
    assert select_pair(E2, O2, sel).pair == ("+1", "+1")


def test_oap_oap_stops(sel):
    E, O = far_apart(Mode.OAP, Mode.OAP, {"K": 0.0}, {"K": 0.0})
    with pytest.raises(UnsupportedSelection):
        select_pair(E, O, sel)


def test_tie_uses_absolute_tolerance(sel):
    atol = sel.tie_atol
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "K": 0.5 * atol}, {"0": 0.0})
    d = select_pair(E, O, sel)
    assert d.tie_broken and d.pair == ("K", "0")          # within atol: K > L
    E, O = far_apart(Mode.OAP, Mode.FCP, {"L": 0.0, "K": 2.0 * atol}, {"0": 0.0})
    d = select_pair(E, O, sel)
    assert not d.tie_broken and d.pair == ("L", "0")


def test_decision_does_not_depend_on_candidate_order(sel):
    costs_E = {"L": 0.0, "R": 0.0, "K": 0.0}
    costs_O = {"+1": 0.0, "0": 0.0, "-1": 0.0}
    E, O = far_apart(Mode.OAP, Mode.FCP, costs_E, costs_O)
    reference = select_pair(E, O, sel)
    for perm_E, perm_O in itertools.product(itertools.permutations(E.candidates),
                                            itertools.permutations(O.candidates)):
        d = select_pair(plan("E", E.mode, perm_E, E.p_x), plan("O", O.mode, perm_O, O.p_x), sel)
        assert d == reference


def test_labels_must_match_mode(sel):
    E = plan("E", Mode.OAP, [cand("0", 0.0)])
    O = plan("O", Mode.FCP, [cand("0", 0.0, -1000.0)], -1000.0)
    with pytest.raises(ValueError):
        select_pair(E, O, sel)


FCP_ALL = ("-3", "-2", "-1", "0", "+1", "+2", "+3")


def _tie_winners(order_of, labels):
    """Repeatedly drop the winner of a full tie to read off the preference order."""
    labels, order = list(labels), []
    while labels:
        winner = order_of(labels)
        order.append(winner)
        labels.remove(winner)
    return order


@pytest.mark.parametrize("oap_is_E", [True, False])
def test_fcp_order_against_oap_vehicle(sel, oap_is_E):
    """cooperative_decision_making.tex Sec. 4: FCP -1 > -2 > -3 > 0 > 1 > 2 > 3 with an OAP vehicle."""
    def winner(labels):
        fcp = {l: 0.0 for l in labels}
        if oap_is_E:
            E, O = far_apart(Mode.OAP, Mode.FCP, {"K": 0.0}, fcp)
            return select_pair(E, O, sel).pair[1]
        E, O = far_apart(Mode.FCP, Mode.OAP, fcp, {"K": 0.0})
        return select_pair(E, O, sel).pair[0]

    assert _tie_winners(winner, FCP_ALL) == ["-1", "-2", "-3", "0", "+1", "+2", "+3"]


@pytest.mark.parametrize("E_in_front", [True, False])
def test_fcp_fcp_front_and_rear_orders(sel, E_in_front):
    """Sec. 4: Front 0 > 1 > 2 > 3 > -1 > -2 > -3; Rear 0 > -1 > -2 > -3 > 1 > 2 > 3."""
    x_E, x_O = (0.0, -1000.0) if E_in_front else (-1000.0, 0.0)
    front, rear = (0, 1) if E_in_front else (1, 0)

    def winner(side, labels):
        costs = {l: 0.0 for l in labels}
        one = {"0": 0.0}                 # the other vehicle offers a single candidate
        E, O = (far_apart(Mode.FCP, Mode.FCP, costs, one, x_E, x_O) if side == 0
                else far_apart(Mode.FCP, Mode.FCP, one, costs, x_E, x_O))
        return select_pair(E, O, sel).pair[side]

    assert _tie_winners(lambda l: winner(front, l), FCP_ALL) == ["0", "+1", "+2", "+3", "-1", "-2", "-3"]
    assert _tie_winners(lambda l: winner(rear, l), FCP_ALL) == ["0", "-1", "-2", "-3", "+1", "+2", "+3"]


def test_seven_by_seven_pairs_never_select_a_colliding_pair(sel):
    """Sec. 2: all 49 FCP-FCP pairs are checked; a colliding pair is never selected,
    even when it has the lowest joint cost."""
    # Front E is cheapest when it slows down, rear O when it speeds up: that pair closes the gap.
    E_cands = [cand(l, 10.0 * int(l), 0.0, v=30.0 + 3.0 * int(l)) for l in FCP_ALL]
    gap = 5.0 + sel.m_x + 25.0                          # apart at equal speeds, closed by -3 / +3
    O_cands = [cand(l, -10.0 * int(l), -gap, v=30.0 + 3.0 * int(l)) for l in FCP_ALL]
    E, O = plan("E", Mode.FCP, E_cands, 0.0), plan("O", Mode.FCP, O_cands, -gap)
    d = select_pair(E, O, sel)
    d_x, d_y = 5.0 + sel.m_x, 2.0 + sel.m_y
    expected = {(a.label, b.label) for a in E_cands for b in O_cands if collision_free(a, b, d_x, d_y)}
    assert set(d.feasible_pairs) == expected and 0 < len(expected) < 49
    assert ("-3", "+3") not in expected                  # cheapest pair collides
    assert d.pair in expected
    assert d.joint_costs[d.pair] == min(d.joint_costs.values())


def test_fcp_labels_outside_the_signed_form_are_rejected(sel):
    for bad in ("A", "1", "+0", "-0", "03"):
        E = plan("E", Mode.FCP, [cand(bad, 0.0)])
        O = plan("O", Mode.OAP, [cand("K", 0.0, -1000.0, p_y=3.6)], -1000.0)
        with pytest.raises(ValueError):
            select_pair(E, O, sel)

"""Cooperative trajectory selection (cooperative_decision_making.tex Sec. 2-4)."""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import product

import numpy as np

from .config import PlannerConfig, SelectionConfig
from .planners.common import Candidate, Trajectory, integrate
from .scene import Mode

LABELS = {Mode.FCP: ("A", "C", "D"), Mode.OAP: ("L", "R", "K")}
# Sec. 4 preference orders, highest priority first.
ORDER_OAP = ("K", "R", "L")
ORDER_FCP_WITH_OAP = ("D", "C", "A")
ORDER_FRONT = ("C", "A", "D")
ORDER_REAR = ("C", "D", "A")
# Team extension, not in docs/ (communication.enabled = false): order of a vehicle that
# selects alone, among its own minimum-cost candidates.
ORDER_ALONE = {Mode.OAP: ("K", "R", "L"), Mode.FCP: ("C", "D", "A")}


class UnsupportedSelection(ValueError):
    """A case the design does not define; the run must stop (team decisions Q6, tie p_x)."""


@dataclass(frozen=True)
class VehiclePlan:
    """What one vehicle shares over V2V: mode, measured p_x, size and its candidates."""
    name: str
    mode: Mode
    p_x: float
    length: float
    width: float
    candidates: tuple[Candidate, ...]

    def feasible(self) -> dict[str, Candidate]:
        cands = {c.label: c for c in self.candidates if c.feasible}
        unknown = cands.keys() - set(LABELS[self.mode])
        if unknown:
            raise ValueError(f"{self.name}: labels {sorted(unknown)} do not belong to {self.mode.value}")
        return cands


@dataclass(frozen=True)
class Decision:
    fallback: bool
    pair: tuple[str, str] | None                 # (label of E, label of O)
    feasible_pairs: tuple[tuple[str, str], ...]  # the set F
    joint_costs: dict = field(default_factory=dict)
    minimizers: tuple[tuple[str, str], ...] = ()  # the set M
    tie_broken: bool = False


@dataclass(frozen=True)
class OwnDecision:
    """Selection of one vehicle without communication (team extension, not in docs/)."""
    fallback: bool
    label: str | None
    minimizers: tuple[str, ...] = ()
    tie_broken: bool = False


def fallback_trajectory(p_x0: float, v_x0: float, p_y_cen: float, planner: PlannerConfig) -> Trajectory:
    """Sec. 3 Fallback Mode: maximum longitudinal deceleration on the lane centre,
    v_x,k = max(v_x,0 - k h a_x_max, 0), p_y,k = p_y^cen.

    Rebuilt from the measured state at every cycle (team Q9); p_y^cen is the lane
    centre at Fallback entry (team Q8). a_x,k = (v_{x,k+1} - v_{x,k}) / h and p_x
    follows the planner dynamics, so the controller tracks it like any trajectory.
    """
    N, h = planner.N, planner.h
    v = np.maximum(v_x0 - h * planner.a_x_max * np.arange(N + 1), 0.0)
    a = np.diff(v) / h
    p, v_int = integrate(p_x0, v_x0, a, h)
    return Trajectory(h, p, np.full(N + 1, float(p_y_cen)), v_int, a, np.zeros(N + 1), np.zeros(N))


def collision_free(c_a: Candidate, c_b: Candidate, d_x: float, d_y: float) -> bool:
    """Sec. 2: F_ij = 1 iff no k = 0..N has |dx| <= d_x and |dy| <= d_y."""
    a, b = c_a.trajectory, c_b.trajectory
    if len(a.p_x) != len(b.p_x) or a.h != b.h:
        raise ValueError("shared trajectories must be on the same time grid")
    hit = (np.abs(a.p_x - b.p_x) <= d_x) & (np.abs(a.p_y - b.p_y) <= d_y)
    return not bool(np.any(hit))


def _rank(order, label):
    return order.index(label)


def break_tie(minimizers, E: VehiclePlan, O: VehiclePlan) -> tuple[str, str]:
    """Sec. 4, applied only among the minimum joint-cost pairs."""
    if {E.mode, O.mode} == {Mode.FCP, Mode.OAP}:
        oap = 0 if E.mode is Mode.OAP else 1     # OAP candidate compared first

        def key(pair):
            return (_rank(ORDER_OAP, pair[oap]), _rank(ORDER_FCP_WITH_OAP, pair[1 - oap]))
    else:  # FCP-FCP: the front vehicle's candidate is compared first
        if E.p_x == O.p_x:
            raise UnsupportedSelection("FCP-FCP tie with equal p_x: front and rear are undefined")
        front = 0 if E.p_x > O.p_x else 1

        def key(pair):
            return (_rank(ORDER_FRONT, pair[front]), _rank(ORDER_REAR, pair[1 - front]))
    return min(minimizers, key=key)


def select_pair(E: VehiclePlan, O: VehiclePlan, config: SelectionConfig) -> Decision:
    """Both vehicles run this on the same shared data and obtain the same decision."""
    if E.mode is Mode.OAP and O.mode is Mode.OAP:
        raise UnsupportedSelection("OAP-OAP is not supported (cooperative_decision_making.tex TODO)")
    cand_E, cand_O = E.feasible(), O.feasible()
    d_x = (E.length + O.length) / 2 + config.m_x
    d_y = (E.width + O.width) / 2 + config.m_y
    pairs = [(i, j) for i, j in product(sorted(cand_E), sorted(cand_O))
             if collision_free(cand_E[i], cand_O[j], d_x, d_y)]
    if not pairs:
        return Decision(True, None, ())
    joint = {(i, j): cand_E[i].cost + cand_O[j].cost for i, j in pairs}
    j_min = min(joint.values())
    minimizers = tuple(p for p in pairs if joint[p] - j_min <= config.tie_atol)   # team Q2
    if len(minimizers) == 1:
        return Decision(False, minimizers[0], tuple(pairs), joint, minimizers)
    return Decision(False, break_tie(minimizers, E, O), tuple(pairs), joint, minimizers, True)


def select_own(plan: VehiclePlan, config: SelectionConfig) -> OwnDecision:
    """Team extension, not in docs/ (communication.enabled = false): a vehicle selects its
    own feasible candidate of lowest cost; ties within tie_atol follow ORDER_ALONE. With no
    feasible candidate this vehicle alone enters Fallback Mode."""
    cands = plan.feasible()
    if not cands:
        return OwnDecision(True, None)
    j_min = min(c.cost for c in cands.values())
    minimizers = tuple(label for label in sorted(cands) if cands[label].cost - j_min <= config.tie_atol)
    if len(minimizers) == 1:
        return OwnDecision(False, minimizers[0], minimizers)
    order = ORDER_ALONE[plan.mode]
    return OwnDecision(False, min(minimizers, key=order.index), minimizers, True)

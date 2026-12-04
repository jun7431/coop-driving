"""Free-cruise planning (fcp.tex): candidates j = -J..J (J = planner.fcp_j_max) from a convex QP.

Candidate j has target speed v_x,0 + j * delta_v: acceleration (j > 0), constant speed (j = 0),
deceleration (j < 0). Labels are signed strings: "-3", ..., "0", ..., "+3" (team decision).
"""
from __future__ import annotations

import re

import cvxpy as cp
import numpy as np

from ..config import Config
from .common import Candidate, Trajectory, accept, integrate, solve
from .lateral import LateralProfile

_LABEL = re.compile(r"0|[+-][1-9][0-9]*")


def fcp_label(j: int) -> str:
    """Label of candidate index j: "0" for j = 0, otherwise the signed index ("+1", "-2")."""
    return "0" if j == 0 else f"{j:+d}"


def fcp_index(label: str) -> int:
    """Index j of an FCP label; ValueError if the label is not an FCP label."""
    if not isinstance(label, str) or not _LABEL.fullmatch(label):
        raise ValueError(f"{label!r} is not an FCP candidate label")
    return int(label)


def is_fcp_label(label) -> bool:
    try:
        fcp_index(label)
    except ValueError:
        return False
    return True


def fcp_labels(j_max: int) -> tuple[str, ...]:
    """Labels of all FCP candidates, j = -j_max..j_max."""
    return tuple(fcp_label(j) for j in range(-j_max, j_max + 1))


class FcpPlanner:
    """Builds the candidate-specific QPs once and re-solves them with new initial states."""

    def __init__(self, config: Config):
        self.planner, self.cost, self.solver = config.planner, config.cost, config.solver
        self.labels = fcp_labels(self.planner.fcp_j_max)
        # One QP per sign of j: the problems differ only in the sign constraint on a_x.
        self._problems = {sign: self._build(sign) for sign in (1, -1)}

    def _build(self, sign: int):
        P, w = self.planner, self.cost
        N, h = P.N, P.h
        a, s = cp.Variable(N), cp.Variable(N)
        p, v = cp.Variable(N + 1), cp.Variable(N + 1)
        p0, v0, v_tar = cp.Parameter(), cp.Parameter(), cp.Parameter()
        objective = (-w.w_p * ((p[N] - p0) + w.T_term * v[N])
                     + w.r_a * cp.sum_squares(a) + w.r_s * cp.sum_squares(s))
        constraints = [
            p[0] == p0, v[0] == v0,
            p[1:] == p[:-1] + h * v[:-1] + 0.5 * h * h * a,
            v[1:] == v[:-1] + h * a,
            v >= 0, v <= P.v_x_max,
            a >= -P.a_x_max, a <= P.a_x_max,
            a >= -P.a_x_soft - s, a <= P.a_x_soft + s,
            s >= 0,
            v[P.k_target:] == v_tar,
            a >= 0 if sign > 0 else a <= 0,
        ]
        return cp.Problem(cp.Minimize(objective), constraints), (a, s, p0, v0, v_tar)

    def target_speed(self, label: str, v_x0: float) -> float:
        """fcp.tex Sec. 2: v_x^tar,j = v_x,0 + j * delta_v."""
        return v_x0 + fcp_index(label) * self.planner.delta_v

    def pre_solve_reason(self, label: str, v_x0: float) -> str:
        """fcp.tex Sec. 4: discard before solving unless 0 <= v_tar <= v_x_max and
        |j delta_v| <= a_x_max k_target h. Returns the reason, or "" if the candidate is kept."""
        P = self.planner
        j = fcp_index(label)
        v_tar = self.target_speed(label, v_x0)
        if not 0.0 <= v_tar <= P.v_x_max:
            return f"pre-solve: target speed {v_tar:.3f} outside [0, v_x_max]"
        if abs(j * P.delta_v) > P.a_x_max * P.k_target * P.h:
            return "pre-solve: |j delta_v| > a_x_max k_target h"
        return ""

    def objective(self, p_x: np.ndarray, v_x: np.ndarray, a: np.ndarray, s: np.ndarray) -> float:
        w = self.cost
        return float(-w.w_p * ((p_x[-1] - p_x[0]) + w.T_term * v_x[-1])
                     + w.r_a * np.sum(a ** 2) + w.r_s * np.sum(s ** 2))

    def violation(self, label: str, v_x: np.ndarray, a: np.ndarray, s: np.ndarray, v_tar: float) -> float:
        """Largest violation of the fcp.tex constraints (dynamics hold by construction)."""
        P = self.planner
        j = fcp_index(label)
        sign = -a if j > 0 else (a if j < 0 else np.abs(a))
        parts = [
            -v_x, v_x - P.v_x_max,
            np.abs(a) - P.a_x_max,
            np.abs(a) - P.a_x_soft - s, -s,
            np.abs(v_x[P.k_target:] - v_tar),
            sign,
        ]
        return float(max(0.0, max(np.max(part) for part in parts)))

    def plan(self, p_x0: float, v_x0: float, p_y_cen: float, p_y_des: float,
             lateral: LateralProfile | None) -> list[Candidate]:
        """``lateral`` is the common lateral profile (lateral_profile.tex); None if infeasible,
        which discards all candidates (Sec. 2)."""
        if lateral is None:
            return [Candidate(label, False, status="discarded", reason="lateral profile infeasible")
                    for label in self.labels]
        # Sec. 2: the selected initial speed is clipped to [0, v_x_max] for all candidates.
        v_x0 = max(0.0, min(v_x0, self.planner.v_x_max))
        return [self.plan_one(label, p_x0, v_x0, p_y_cen, p_y_des, lateral) for label in self.labels]

    def plan_one(self, label: str, p_x0: float, v_x0: float, p_y_cen: float, p_y_des: float,
                 lateral: LateralProfile) -> Candidate:
        P = self.planner
        reason = self.pre_solve_reason(label, v_x0)
        if reason:
            return Candidate(label, False, status="discarded", reason=reason)
        v_tar = self.target_speed(label, v_x0)
        j = fcp_index(label)
        if j == 0:
            # fcp.tex Sec. 4: the constant-speed candidate is generated directly with a_x,k = 0.
            a, s, status = np.zeros(P.N), np.zeros(P.N), cp.OPTIMAL
        else:
            problem, (a_var, s_var, p0, v0, v_tar_param) = self._problems[1 if j > 0 else -1]
            p0.value, v0.value, v_tar_param.value = p_x0, v_x0, v_tar
            status = solve(problem, self.solver)
            if a_var.value is None:
                return Candidate(label, False, status=status, reason=f"solver status {status}")
            a, s = np.array(a_var.value), np.array(s_var.value)
        p_x, v_x = integrate(p_x0, v_x0, a, P.h)
        ok, reason = accept(status, self.violation(label, v_x, a, s, v_tar), self.solver)
        if not ok:
            return Candidate(label, False, status=status, reason=reason)
        j_opt = self.objective(p_x, v_x, a, s)
        lane = self.cost.w_l * abs(p_y_des - p_y_cen)
        # Sec. 4: each feasible longitudinal solution is combined with the common lateral profile.
        trajectory = Trajectory(P.h, p_x, lateral.p_y.copy(), v_x, a, lateral.v_y.copy(),
                                lateral.a_y.copy())
        return Candidate(label, True, trajectory, j_opt + lane,
                         {"J_opt": j_opt, "lane": lane, "v_tar": v_tar, "T_y": lateral.T_y}, status)

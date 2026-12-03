"""Free-cruise planning (fcp.tex): candidates A, C, D from a convex QP."""
from __future__ import annotations

import cvxpy as cp
import numpy as np

from ..config import Config
from .common import Candidate, Trajectory, accept, integrate, solve

LABELS = ("A", "C", "D")


class FcpPlanner:
    """Builds the candidate-specific QPs once and re-solves them with new initial states."""

    def __init__(self, config: Config):
        self.planner, self.cost, self.solver = config.planner, config.cost, config.solver
        self._problems = {label: self._build(label) for label in ("A", "D")}

    def _build(self, label: str):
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
            a >= 0 if label == "A" else a <= 0,
        ]
        return cp.Problem(cp.Minimize(objective), constraints), (a, s, p0, v0, v_tar)

    def target_speed(self, label: str, v_x0: float) -> float:
        P = self.planner
        return {"A": v_x0 + P.delta_v_A, "C": v_x0, "D": v_x0 - P.delta_v_D}[label]

    def objective(self, p_x: np.ndarray, v_x: np.ndarray, a: np.ndarray, s: np.ndarray) -> float:
        w = self.cost
        return float(-w.w_p * ((p_x[-1] - p_x[0]) + w.T_term * v_x[-1])
                     + w.r_a * np.sum(a ** 2) + w.r_s * np.sum(s ** 2))

    def violation(self, label: str, v_x: np.ndarray, a: np.ndarray, s: np.ndarray, v_tar: float) -> float:
        """Largest violation of the fcp.tex constraints (dynamics hold by construction)."""
        P = self.planner
        sign = {"A": -a, "C": np.abs(a), "D": a}[label]
        parts = [
            -v_x, v_x - P.v_x_max,
            np.abs(a) - P.a_x_max,
            np.abs(a) - P.a_x_soft - s, -s,
            np.abs(v_x[P.k_target:] - v_tar),
            sign,
        ]
        return float(max(0.0, max(np.max(part) for part in parts)))

    def plan(self, p_x0: float, v_x0: float, p_y_cen: float, p_y_des: float) -> list[Candidate]:
        # Sec. 2: the selected initial speed is clipped to [0, v_x_max] for all candidates.
        v_x0 = max(0.0, min(v_x0, self.planner.v_x_max))
        return [self.plan_one(label, p_x0, v_x0, p_y_cen, p_y_des) for label in LABELS]

    def plan_one(self, label: str, p_x0: float, v_x0: float, p_y_cen: float, p_y_des: float) -> Candidate:
        P = self.planner
        v_tar = self.target_speed(label, v_x0)
        if label == "C":
            # fcp.tex Sec. 3: C is generated directly with a_x,k = 0.
            a, s, status = np.zeros(P.N), np.zeros(P.N), cp.OPTIMAL
        else:
            problem, (a_var, s_var, p0, v0, v_tar_param) = self._problems[label]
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
        zeros = np.zeros(P.N + 1)
        trajectory = Trajectory(P.h, p_x, np.full(P.N + 1, p_y_cen), v_x, a, zeros, np.zeros(P.N))
        return Candidate(label, True, trajectory, j_opt + lane,
                         {"J_opt": j_opt, "lane": lane, "v_tar": v_tar}, status)

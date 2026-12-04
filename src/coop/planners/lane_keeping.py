"""Lane-keeping trajectory optimization (ocp_lane_keeping.tex): candidate K (QCQP/SOCP)."""
from __future__ import annotations

import cvxpy as cp
import numpy as np

from ..config import Config
from .common import Candidate, Obstacle, Trajectory, accept, integrate, solve
from .lateral import LateralProfile


class LaneKeepingPlanner:
    def __init__(self, config: Config):
        self.planner, self.cost, self.solver = config.planner, config.cost, config.solver
        self._problem, self._vars = self._build()

    def _build(self):
        P, w = self.planner, self.cost
        N, h = P.N, P.h
        a, s = cp.Variable(N), cp.Variable(N)
        p, v = cp.Variable(N + 1), cp.Variable(N + 1)
        u = cp.Variable(nonneg=True)
        p0, v0, v_obs = cp.Parameter(), cp.Parameter(), cp.Parameter()
        p_obs = cp.Parameter(N + 1)
        # u^2 <= 2 a_brake (p_obs,N - p_N - d_safe) written as u^2 <= c1 - c2 p_N so that the
        # problem stays DPP (no parameter-parameter products): c1 = 2 a_brake (p_obs,N - d_safe),
        # c2 = 2 a_brake.
        c1, c2 = cp.Parameter(), cp.Parameter(nonneg=True)
        objective = (-w.w_p * ((p[N] - p0) + w.T_term * v[N])
                     + w.r_a * cp.sum_squares(a) + w.r_s * cp.sum_squares(s))
        constraints = [
            p[0] == p0, v[0] == v0,
            p[1:] == p[:-1] + h * v[:-1] + 0.5 * h * h * a,
            v[1:] == v[:-1] + h * a,
            v >= 0, v <= P.v_x_steady,
            a >= -P.a_x_max, a <= P.a_x_max,
            a >= -P.a_x_soft - s, a <= P.a_x_soft + s,
            s >= 0,
            p_obs[:N] - p[:N] >= P.d_safe,
            u >= v[N] - v_obs,
            cp.square(u) <= c1 - c2 * p[N],
        ]
        return cp.Problem(cp.Minimize(objective), constraints), (a, s, p0, v0, v_obs, p_obs, c1, c2)

    def brake_levels(self) -> list[float]:
        """Sec. 4: a_brake^(j) = min(a_soft + j Delta a_x, a_max), j = 0, 1, ... up to a_max."""
        P = self.planner
        levels, j = [], 0
        while True:
            level = min(P.a_x_soft + j * P.delta_a_x, P.a_x_max)
            levels.append(level)
            if level >= P.a_x_max:
                return levels
            j += 1

    def objective(self, p_x, v_x, a, s) -> float:
        w = self.cost
        return float(-w.w_p * ((p_x[-1] - p_x[0]) + w.T_term * v_x[-1])
                     + w.r_a * np.sum(a ** 2) + w.r_s * np.sum(s ** 2))

    def violation(self, p_x, v_x, a, s, p_obs, v_obs, a_brake) -> float:
        """Largest violation of the Sec. 3 constraints, with the smallest admissible u_N."""
        P = self.planner
        u = max(v_x[-1] - v_obs, 0.0)
        terminal = u ** 2 - 2 * a_brake * (p_obs[-1] - p_x[-1] - P.d_safe)
        parts = [-v_x, v_x - P.v_x_steady, np.abs(a) - P.a_x_max, np.abs(a) - P.a_x_soft - s, -s,
                 P.d_safe - (p_obs[:-1] - p_x[:-1]), [terminal]]
        return float(max(0.0, max(float(np.max(part)) for part in parts)))

    def solve_with(self, a_brake, p_x0, v_x0, obstacle: Obstacle):
        """One solve at a fixed braking parameter: (accepted, status, reason, a, s, p_x, v_x)."""
        P = self.planner
        a_var, s_var, p0, v0, v_obs, p_obs, c1, c2 = self._vars
        prediction = obstacle.predict(P.N, P.h)
        p0.value, v0.value, v_obs.value, p_obs.value = p_x0, v_x0, obstacle.v_x, prediction
        c1.value, c2.value = 2 * a_brake * (prediction[-1] - P.d_safe), 2 * a_brake
        status = solve(self._problem, self.solver)
        if a_var.value is None:
            return False, status, f"solver status {status}", None, None, None, None
        a, s = np.array(a_var.value), np.array(s_var.value)
        p_x, v_x = integrate(p_x0, v_x0, a, P.h)
        ok, reason = accept(status, self.violation(p_x, v_x, a, s, prediction, obstacle.v_x, a_brake),
                            self.solver)
        return ok, status, reason, a, s, p_x, v_x

    def plan(self, p_x0: float, v_x0: float, p_y_cen: float, p_y_des: float,
             obstacle: Obstacle, lateral: LateralProfile | None) -> Candidate:
        """Candidate K behind the leading non-communicating vehicle ``obstacle``, combined with
        the lateral profile ``lateral`` (lateral_profile.tex); None discards K (Sec. 2)."""
        P, w = self.planner, self.cost
        if lateral is None:
            return Candidate("K", False, status="discarded", reason="lateral profile infeasible")
        v_init = max(0.0, min(v_x0, P.v_x_steady))   # Sec. 2: clipped initial speed
        tried = []
        for j, a_brake in enumerate(self.brake_levels()):
            ok, status, reason, a, s, p_x, v_x = self.solve_with(a_brake, p_x0, v_init, obstacle)
            tried.append((a_brake, reason or status))
            if not ok:
                continue
            j_opt = self.objective(p_x, v_x, a, s)
            lane = float(abs(p_y_des - p_y_cen))
            terms = {"J_opt": j_opt, "C_lane": lane, "a_brake": a_brake, "j": j,
                     "v_x0": v_init, "tried": tried, "T_y": lateral.T_y}
            trajectory = Trajectory(P.h, p_x, lateral.p_y.copy(), v_x, a,
                                    lateral.v_y.copy(), lateral.a_y.copy())
            return Candidate("K", True, trajectory, j_opt + w.w_l * lane, terms, status)
        return Candidate("K", False, cost_terms={"tried": tried, "v_x0": v_init},
                         status=tried[-1][1], reason="infeasible up to a_brake = a_x_max")

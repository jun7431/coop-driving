"""Lane-change trajectory optimization (ocp_lane_change.tex): candidates L and R."""
from __future__ import annotations

import cvxpy as cp
import numpy as np

from ..config import Config
from ..scene import current_lane, obstacle_lanes
from .common import Candidate, Obstacle, Trajectory, accept, integrate, solve

SIGMA = {"L": +1, "R": -1}


def longitudinal_profile(p_x0: float, v_x0: float, v_steady: float, a_set: float,
                         N: int, h: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sec. 3: accelerate/decelerate at a_set to v_steady, then cruise; sampled at t_k.

    Returns (p_x, v_x, a_x); a_x,k = (v_{x,k+1} - v_{x,k}) / h so that the
    piecewise-constant acceleration matches the sampled speeds.
    """
    a_ref = a_set * float(np.sign(v_steady - v_x0))
    t_s = abs(v_steady - v_x0) / a_set
    t = h * np.arange(N + 1)
    tau = np.minimum(t, t_s)
    v = v_x0 + a_ref * tau
    p = p_x0 + v_x0 * tau + 0.5 * a_ref * tau ** 2 + v_steady * np.maximum(t - t_s, 0.0)
    return p, v, np.diff(v) / h


def overlap_window(p_ego: np.ndarray, obstacle: Obstacle, L_ego: float, d_margin: float,
                   N: int, h: float, tol: float = 0.0) -> range:
    """Sec. 4: K_j = {k1..k2} spanning all k with |p_ego - p_obs| <= d_safe; empty if none.

    ``tol`` (planner.window_tol, team 2026-12-03) is added to d_safe so that a sample lying
    exactly on the boundary is classified the same way in every cycle despite rounding.
    """
    d_safe = (L_ego + obstacle.length) / 2 + d_margin
    hits = np.flatnonzero(np.abs(p_ego - obstacle.predict(N, h)) <= d_safe + tol)
    return range(0) if hits.size == 0 else range(int(hits[0]), int(hits[-1]) + 1)


class LaneChangePlanner:
    def __init__(self, config: Config):
        self.scene, self.planner = config.scene, config.planner
        self.cost, self.solver = config.cost, config.solver
        self._problem, self._vars = self._build()

    def _build(self):
        P, w = self.planner, self.cost
        N, h = P.N, P.h
        a, s = cp.Variable(N), cp.Variable(N)
        p, v = cp.Variable(N + 1), cp.Variable(N + 1)
        p0, v0, target = cp.Parameter(), cp.Parameter(), cp.Parameter()
        # Corridor and window separations are all bounds on p_y,k (Sec. 5).
        lower, upper = cp.Parameter(N + 1), cp.Parameter(N + 1)
        constraints = [
            p[0] == p0, v[0] == v0,
            p[1:] == p[:-1] + h * v[:-1] + 0.5 * h * h * a,
            v[1:] == v[:-1] + h * a,
            p >= lower, p <= upper,
            v >= -P.v_y_max, v <= P.v_y_max,
            a >= -P.a_y_max, a <= P.a_y_max,
            a >= -P.a_y_soft - s, a <= P.a_y_soft + s,
            s >= 0,
            p[N] - target >= -P.eps_y, p[N] - target <= P.eps_y,
            v[N] == 0,
        ]
        objective = w.r_a * cp.sum_squares(a) + w.r_s * cp.sum_squares(s)
        return cp.Problem(cp.Minimize(objective), constraints), (a, s, p0, v0, target, lower, upper)

    def plan(self, p_x0, v_x0, p_y0, v_y0, p_y_des, L_ego, obstacles,
             lane_p_y: float | None = None) -> list[Candidate]:
        """``lane_p_y``: lateral position that sets the current lane (the measured p_y,
        simulation.tex steps 1-2); defaults to p_y0."""
        return [self.plan_one(label, p_x0, v_x0, p_y0, v_y0, p_y_des, L_ego, obstacles, lane_p_y)
                for label in ("L", "R")]

    def setup(self, label, p_y0, obstacles):
        """Corridor, target and obstacle classes of one candidate, or None if no target lane."""
        lane = current_lane(p_y0, self.scene)
        sigma = SIGMA[label]
        target_lane = lane - sigma            # lane 1 is the leftmost
        if target_lane not in (1, 2, 3):
            return None
        p_cen, p_tar = self.scene.lane_center(lane), self.scene.lane_center(target_lane)
        d_1 = self.planner.d_1
        half = self.scene.W_lane / 2
        # Sec. 1 corridor: the current-lane side extends to the lane edge, so a measured
        # p_y in the current lane is never projected.
        p_min, p_max = (p_cen - half, p_tar + d_1) if sigma > 0 else (p_tar - d_1, p_cen + half)
        # Sec. 1: one virtual obstacle per assigned lane that is current or target, so an
        # obstacle assigned to both lanes is in both lists (scenario.tex Sec. 3).
        lanes = [obstacle_lanes(o.p_y, self.scene, self.planner.delta_lane) for o in obstacles]
        centre = [o for o, ls in zip(obstacles, lanes) if lane in ls]
        target = [o for o, ls in zip(obstacles, lanes) if target_lane in ls]
        return sigma, p_cen, p_tar, p_min, p_max, centre, target

    def plan_one(self, label, p_x0, v_x0, p_y0, v_y0, p_y_des, L_ego, obstacles,
                 lane_p_y: float | None = None) -> Candidate:
        P, w = self.planner, self.cost
        N, h = P.N, P.h
        setup = self.setup(label, p_y0 if lane_p_y is None else lane_p_y, obstacles)
        if setup is None:
            return Candidate(label, False, reason="no target lane")   # team Q5
        sigma, p_cen, p_tar, p_min, p_max, centre, target = setup
        p_x, v_x, a_x = longitudinal_profile(p_x0, v_x0, P.v_x_steady, P.a_x_set, N, h)
        windows = ([(overlap_window(p_x, o, L_ego, P.d_x_margin, N, h, P.window_tol), p_cen) for o in centre],
                   [(overlap_window(p_x, o, L_ego, P.d_x_margin, N, h, P.window_tol), p_tar) for o in target])
        lower, upper = np.full(N + 1, p_min), np.full(N + 1, p_max)
        for window, p_obs in windows[0]:      # sigma (p_y - p_obs) >= d_2
            ks = list(window)
            if sigma > 0:
                lower[ks] = np.maximum(lower[ks], p_obs + P.d_2)
            else:
                upper[ks] = np.minimum(upper[ks], p_obs - P.d_2)
        for window, p_obs in windows[1]:      # sigma (p_obs - p_y) >= d_2
            ks = list(window)
            if sigma > 0:
                upper[ks] = np.minimum(upper[ks], p_obs - P.d_2)
            else:
                lower[ks] = np.maximum(lower[ks], p_obs + P.d_2)
        # Sec. 2: the selected initial state clipped to the corridor and the lateral-speed bound.
        p_init = max(min(p_y0, p_max), p_min)
        v_init = max(min(v_y0, P.v_y_max), -P.v_y_max)
        a_var, s_var, p0, v0, target_param, lower_param, upper_param = self._vars
        p0.value, v0.value, target_param.value = p_init, v_init, p_tar
        lower_param.value, upper_param.value = lower, upper
        status = solve(self._problem, self.solver)
        terms = {"windows": [[(w_.start, w_.stop - 1) if w_ else None for w_, _ in group]
                             for group in windows],
                 "p_y0": p_init, "v_y0": v_init}
        if a_var.value is None:
            return Candidate(label, False, status=status, cost_terms=terms,
                             reason=f"solver status {status}")
        a, s = np.array(a_var.value), np.array(s_var.value)
        p_y, v_y = integrate(p_init, v_init, a, h)
        violation = self.violation(p_y, v_y, a, s, sigma, p_min, p_max, p_tar, windows)
        ok, reason = accept(status, violation, self.solver)
        if not ok:
            return Candidate(label, False, status=status, cost_terms=terms, reason=reason)
        j_opt = float(w.r_a * np.sum(a ** 2) + w.r_s * np.sum(s ** 2))
        progress = float((p_x[N] - p_x[0]) + w.T_term * v_x[N])
        lane = float(abs(p_y_des - p_y[N]))
        terms |= {"J_opt": j_opt, "R_progress": progress, "C_lane": lane}
        trajectory = Trajectory(h, p_x, p_y, v_x, a_x, v_y, a)
        return Candidate(label, True, trajectory, j_opt - w.w_p * progress + w.w_l * lane,
                         terms, status)

    def violation(self, p_y, v_y, a, s, sigma, p_min, p_max, p_tar, windows) -> float:
        """Largest violation of the Sec. 5 constraints, written as in the document."""
        P = self.planner
        parts = [p_min - p_y, p_y - p_max, np.abs(v_y) - P.v_y_max, np.abs(a) - P.a_y_max,
                 np.abs(a) - P.a_y_soft - s, -s, [abs(p_y[-1] - p_tar) - P.eps_y], [abs(v_y[-1])]]
        for window, p_obs in windows[0]:
            parts += [P.d_2 - sigma * (p_y[k] - p_obs) for k in window]
        for window, p_obs in windows[1]:
            parts += [P.d_2 - sigma * (p_obs - p_y[k]) for k in window]
        return float(max(0.0, max(float(np.max(part)) for part in parts)))

"""Shared planner types: trajectories, candidates and solver-status handling."""
from __future__ import annotations

from dataclasses import dataclass, field

import cvxpy as cp
import numpy as np

from ..config import SolverConfig


@dataclass(frozen=True)
class Trajectory:
    """Predicted trajectory on t_k = t0 + k h, k = 0..N.

    ``a_x`` and ``a_y`` hold on [t_k, t_{k+1}) and have N entries; the other
    arrays have N + 1 entries (controller.tex Sec. 1).
    """
    h: float
    p_x: np.ndarray
    p_y: np.ndarray
    v_x: np.ndarray
    a_x: np.ndarray
    v_y: np.ndarray
    a_y: np.ndarray

    @property
    def N(self) -> int:
        return len(self.a_x)


@dataclass(frozen=True)
class Candidate:
    """One candidate of a vehicle. Infeasible candidates keep the reason only."""
    label: str                      # "-3".."0".."+3" (FCP) or L, R, K (OAP)
    feasible: bool
    trajectory: Trajectory | None = None
    cost: float | None = None       # finalized candidate cost J_v^i
    cost_terms: dict = field(default_factory=dict)
    status: str = ""
    reason: str = ""


@dataclass(frozen=True)
class Obstacle:
    """Non-communicating vehicle as the planners see it: constant longitudinal
    velocity, fixed lateral position (ocp_lane_change.tex Sec. 1, ocp_lane_keeping.tex)."""
    p_x: float
    p_y: float
    v_x: float
    length: float

    def predict(self, N: int, h: float) -> np.ndarray:
        return self.p_x + self.v_x * h * np.arange(N + 1)


def integrate(p0: float, v0: float, a: np.ndarray, h: float) -> tuple[np.ndarray, np.ndarray]:
    """Double-integrator dynamics used by every planner document."""
    a = np.asarray(a, dtype=float)
    v = np.concatenate(([v0], v0 + h * np.cumsum(a)))
    p = np.empty_like(v)
    p[0] = p0
    p[1:] = p0 + np.cumsum(h * v[:-1] + 0.5 * h * h * a)
    return p, v


def solve(problem: cp.Problem, solver: SolverConfig) -> str:
    """Solve and return the cvxpy status; solver failures are reported as a status."""
    try:
        problem.solve(solver=solver.name)
    except cp.error.SolverError as error:
        return f"solver_error: {error}"
    return problem.status


def accept(status: str, max_violation: float, solver: SolverConfig) -> tuple[bool, str]:
    """Team decision Q1: 'optimal' is accepted, 'optimal_inaccurate' only when
    allowed; either way the solution must satisfy the stated constraints within
    ``constraint_tol`` when re-checked."""
    if status == cp.OPTIMAL or (status == cp.OPTIMAL_INACCURATE and solver.accept_inaccurate):
        if max_violation <= solver.constraint_tol:
            return True, ""
        return False, f"constraint violation {max_violation:.3g} after {status}"
    return False, f"solver status {status}"

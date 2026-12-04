"""Common lateral profile of FCP and lane keeping (lateral_profile.tex).

A cubic polynomial from the selected initial lateral state (p_y0, v_y0) to the current lane
centre, reached at rest at the first feasible settling time T_y*; the centre is held after T_y*.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..config import PlannerConfig, SceneConfig


@dataclass(frozen=True)
class LateralProfile:
    """Sampled at t_k = k h: ``p_y``/``v_y`` have N + 1 entries; ``a_y`` has N entries,
    a_y(t_k) (logged only; the controller does not use it)."""
    T_y: float
    coefficients: tuple[float, float, float, float]
    p_y: np.ndarray
    v_y: np.ndarray
    a_y: np.ndarray


def cubic_coefficients(p_y0: float, v_y0: float, p_y_cen: float,
                       T_y: float) -> tuple[float, float, float, float]:
    """Sec. 1: p_y(0) = p_y0, v_y(0) = v_y0, p_y(T_y) = p_y_cen, v_y(T_y) = 0."""
    dp = p_y_cen - p_y0
    return (p_y0, v_y0,
            3 * dp / T_y ** 2 - 2 * v_y0 / T_y,
            -2 * dp / T_y ** 3 + v_y0 / T_y ** 2)


def evaluate(c, t):
    """(p_y, v_y, a_y) of the cubic with coefficients ``c`` at times ``t``."""
    t = np.asarray(t, dtype=float)
    return (c[0] + c[1] * t + c[2] * t ** 2 + c[3] * t ** 3,
            c[1] + 2 * c[2] * t + 3 * c[3] * t ** 2,
            2 * c[2] + 6 * c[3] * t)


def check_times(c, T_y: float) -> np.ndarray:
    """Sec. 2: the endpoints, the real roots of v_y(t) = 0 and t = -c2/(3 c3) in (0, T_y)."""
    times = [0.0, T_y]
    if c[3] != 0.0:
        times.append(-c[2] / (3 * c[3]))
        roots = np.roots([3 * c[3], 2 * c[2], c[1]])
    elif c[2] != 0.0:
        roots = np.array([-c[1] / (2 * c[2])])
    else:
        roots = np.array([])                    # v_y constant: endpoints suffice
    times.extend(float(r.real) for r in np.atleast_1d(roots) if abs(r.imag) == 0.0)
    return np.array([t for t in times if 0.0 <= t <= T_y])


def road_half_width(width: float, scene: SceneConfig) -> float:
    """Sec. 2: b_v = (3 W_lane - W_v) / 2."""
    return (3 * scene.W_lane - width) / 2


def is_feasible(c, T_y: float, width: float, scene: SceneConfig, planner: PlannerConfig,
                tol: float) -> bool:
    """Sec. 2: F_y(T_y) on [0, T_y]; ``tol`` is solver.constraint_tol (team 2026-12-04)."""
    p, v, a = evaluate(c, check_times(c, T_y))
    b = road_half_width(width, scene)
    return bool(np.all(np.abs(p) <= b + tol) and np.all(np.abs(v) <= planner.v_y_max + tol)
                and np.all(np.abs(a) <= planner.a_y_max + tol))


def settling_times(planner: PlannerConfig) -> np.ndarray:
    """Sec. 3: T_y^min + j dT_y <= min(T_y^max, N h), in increasing order."""
    upper = min(planner.T_y_max, planner.N * planner.h)
    count = math.floor((upper - planner.T_y_min) / planner.delta_T_y + 1e-9) + 1
    return planner.T_y_min + planner.delta_T_y * np.arange(max(count, 0))


def lateral_profile(p_y0: float, v_y0: float, p_y_cen: float, width: float,
                    scene: SceneConfig, planner: PlannerConfig,
                    tol: float) -> LateralProfile | None:
    """The profile of the first feasible settling time, or None if no T_y is feasible.
    The initial state is used without clipping (Sec. 1)."""
    for T_y in settling_times(planner):
        T_y = float(T_y)
        c = cubic_coefficients(p_y0, v_y0, p_y_cen, T_y)
        if not is_feasible(c, T_y, width, scene, planner, tol):
            continue
        t = planner.h * np.arange(planner.N + 1)
        p, v, a = evaluate(c, t)
        settled = t > T_y                       # hold the centre at rest after T_y*
        p[settled], v[settled], a[settled] = p_y_cen, 0.0, 0.0
        return LateralProfile(T_y, c, p, v, a[:-1])
    return None

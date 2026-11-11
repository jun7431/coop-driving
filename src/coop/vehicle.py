"""Vehicle model of controller.tex Sec. 1, discretised as in simulation.tex Sec. 2."""
from __future__ import annotations

import math

import numpy as np

from .config import ControllerConfig
from .scene import ObstacleState, VehicleState


def physical_inputs(u, controller: ControllerConfig) -> tuple[float, float]:
    """Clip normalized u to [-1, 1] and scale to (a, kappa) (controller.tex Sec. 4)."""
    u = np.asarray(u, dtype=float)
    if u.shape != (2,) or not np.all(np.isfinite(u)):
        raise ValueError("u must be a finite pair (acceleration, curvature)")
    u = np.clip(u, -1.0, 1.0)
    return float(u[0] * controller.accel_scale), float(u[1] * controller.curv_scale)


def step_vehicle(state: VehicleState, a: float, kappa: float, dt: float, v_max: float) -> VehicleState:
    """Midpoint update of simulation.tex Sec. 2."""
    v_next = min(max(state.v + a * dt, 0.0), v_max)
    d = 0.5 * (state.v + v_next) * dt
    psi_mid = state.psi + 0.5 * kappa * d
    return VehicleState(state.p_x + d * math.cos(psi_mid), state.p_y + d * math.sin(psi_mid),
                        state.psi + kappa * d, v_next)


def step_obstacle(state: ObstacleState, dt: float) -> ObstacleState:
    """S moves by v_x^obs * dt (simulation.tex Sec. 2)."""
    return ObstacleState(state.p_x + state.v_x * dt, state.p_y, state.v_x)

"""Kinematic bicycle referenced to the rear axle (simulation.tex Sec. 2).

The state the rest of the code sees is the measured state of controller.tex Sec. 1
(centre position, heading, rear-axle speed, centre velocity); the rear axle is
p^r = p - l_r (cos psi, sin psi).
"""
from __future__ import annotations

import math

from .config import ControllerConfig, VehicleConfig
from .scene import ObstacleState, VehicleState


def physical_inputs(a: float, delta: float, controller: ControllerConfig) -> tuple[float, float]:
    """controller.tex Sec. 4: u = (clip(a, -a_scale, a_scale), delta)."""
    if not (math.isfinite(a) and math.isfinite(delta)):
        raise ValueError("inputs must be finite (acceleration, steering angle)")
    return min(max(a, -controller.accel_scale), controller.accel_scale), delta


def rear_axle(state: VehicleState, vehicle: VehicleConfig) -> tuple[float, float]:
    """controller.tex Sec. 1: p^r = p - l_r (cos psi, sin psi)."""
    return (state.p_x - vehicle.l_r * math.cos(state.psi),
            state.p_y - vehicle.l_r * math.sin(state.psi))


def step_vehicle(state: VehicleState, a: float, delta: float, dt: float, v_max: float,
                 vehicle: VehicleConfig) -> VehicleState:
    """Midpoint update of simulation.tex Sec. 2 with delta held over the step."""
    L, l_r = vehicle.wheelbase, vehicle.l_r
    p_xr, p_yr = rear_axle(state, vehicle)
    v_next = min(max(state.v + a * dt, 0.0), v_max)
    d = 0.5 * (state.v + v_next) * dt
    turn = math.tan(delta) / L
    psi_mid = state.psi + 0.5 * d * turn
    psi_next = state.psi + d * turn
    p_xr += d * math.cos(psi_mid)
    p_yr += d * math.sin(psi_mid)
    c, s = math.cos(psi_next), math.sin(psi_next)
    return VehicleState(p_xr + l_r * c, p_yr + l_r * s, psi_next, v_next,
                        v_next * (c - l_r * turn * s), v_next * (s + l_r * turn * c))


def step_obstacle(state: ObstacleState, dt: float) -> ObstacleState:
    """S moves by v_x^obs * dt (simulation.tex Sec. 2)."""
    return ObstacleState(state.p_x + state.v_x * dt, state.p_y, state.v_x)

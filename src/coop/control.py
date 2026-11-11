"""Trajectory tracking controller (controller.tex): pure pursuit + feedforward/PD.

The controller only reads the selected trajectory and keeps no internal state:
the command depends only on the measured state, the time and the trajectory.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import ControllerConfig
from .planners.common import Trajectory
from .scene import VehicleState


@dataclass(frozen=True)
class TimedTrajectory:
    """A selected trajectory with its start time t0 (t_k = t0 + k h)."""
    t0: float
    trajectory: Trajectory


@dataclass(frozen=True)
class Command:
    a: float          # physical command before clipping [m/s^2]
    kappa: float      # physical command before clipping [1/m]
    u: np.ndarray     # normalized and clipped simulator input (controller.tex Sec. 4)


class Polyline:
    """The path P through the trajectory points, with arc-length lookup (Sec. 2)."""

    def __init__(self, points: np.ndarray):
        points = np.asarray(points, dtype=float)
        keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.0]
        self.points = points[keep]
        self.segments = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.arc = np.r_[0.0, np.cumsum(self.lengths)]

    def project(self, point) -> float:
        """sigma* = argmin ||P(sigma) - p||: projection onto the segments of P."""
        if len(self.points) == 1:
            return 0.0
        offset = np.asarray(point, dtype=float) - self.points[:-1]
        fraction = np.clip(np.sum(offset * self.segments, axis=1) / self.lengths ** 2, 0.0, 1.0)
        nearest = self.points[:-1] + fraction[:, None] * self.segments
        index = int(np.argmin(np.linalg.norm(nearest - point, axis=1)))
        return float(self.arc[index] + fraction[index] * self.lengths[index])

    def at(self, sigma: float) -> np.ndarray:
        """P(sigma); beyond the end, P is extended along its last segment, and a path
        of zero length along +x (Sec. 2, provisional rule)."""
        if len(self.points) == 1:
            return self.points[0] + np.array([sigma, 0.0])
        total = self.arc[-1]
        if sigma >= total:
            direction = self.segments[-1] / self.lengths[-1]
            return self.points[-1] + (sigma - total) * direction
        index = int(np.searchsorted(self.arc, sigma, side="right") - 1)
        fraction = (sigma - self.arc[index]) / self.lengths[index]
        return self.points[index] + fraction * self.segments[index]


def lookahead(v: float, config: ControllerConfig) -> float:
    return float(np.clip(config.pp_base + config.pp_time * v, config.pp_min, config.pp_max))


def pure_pursuit(state: VehicleState, path: Polyline, config: ControllerConfig) -> float:
    """Sec. 2: curvature of the circle through p along psi that reaches the lookahead point."""
    p = np.array([state.p_x, state.p_y])
    g = path.at(path.project(p) + lookahead(state.v, config))
    dx, dy = g - p
    distance_sq = dx * dx + dy * dy
    y_g = -math.sin(state.psi) * dx + math.cos(state.psi) * dy
    kappa = 2.0 * y_g / distance_sq if distance_sq > 0.0 else 0.0
    v_sq = state.v ** 2          # may underflow to 0 for a tiny positive speed
    kappa_max = config.curv_scale if v_sq == 0.0 else min(config.curv_scale, config.a_y_lim / v_sq)
    return float(np.clip(kappa, -kappa_max, kappa_max))


def longitudinal_reference(selected: TimedTrajectory, t: float) -> tuple[float, float, float]:
    """Sec. 3: piecewise-constant acceleration model -> (p_x_ref, v_x_ref, a_x_ref) at t."""
    T = selected.trajectory
    elapsed = t - selected.t0
    horizon = T.N * T.h
    if elapsed < -1e-9 or elapsed > horizon + 1e-9:
        raise ValueError(f"t = {t} is outside the trajectory [{selected.t0}, {selected.t0 + horizon}]")
    k = min(max(int(math.floor(elapsed / T.h + 1e-9)), 0), T.N - 1)
    tau = elapsed - k * T.h
    a = float(T.a_x[k])
    return T.p_x[k] + T.v_x[k] * tau + 0.5 * a * tau * tau, T.v_x[k] + a * tau, a


def control(state: VehicleState, t: float, selected: TimedTrajectory, config: ControllerConfig) -> Command:
    T = selected.trajectory
    kappa = pure_pursuit(state, Polyline(np.column_stack((T.p_x, T.p_y))), config)
    p_ref, v_ref, a_ref = longitudinal_reference(selected, t)
    a = (a_ref + config.speed_kp * (v_ref - state.v * math.cos(state.psi))
         + config.position_kp * (p_ref - state.p_x))
    u = np.clip([a / config.accel_scale, kappa / config.curv_scale], -1.0, 1.0)
    return Command(float(a), float(kappa), u)

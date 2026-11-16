"""Trajectory tracking controller (controller.tex): pure pursuit + feedforward/PD.

The controller only reads the selected trajectory and keeps no internal state:
the command depends only on the measured state, the time and the trajectory.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import ControllerConfig, VehicleConfig
from .planners.common import Trajectory
from .scene import VehicleState
from .vehicle import physical_inputs, rear_axle


@dataclass(frozen=True)
class TimedTrajectory:
    """A selected trajectory with its start time t0 (t_k = t0 + k h)."""
    t0: float
    trajectory: Trajectory


@dataclass(frozen=True)
class Command:
    a: float          # acceleration command before clipping [m/s^2]
    delta: float      # steering command, limited to +-delta_lim (Sec. 2) [rad]
    u: np.ndarray     # input after the limits of Sec. 4: (clip(a), delta)


class Polyline:
    """The path P through the trajectory points, with arc-length lookup (Sec. 2).

    A point within ``min_segment`` of the last kept point is dropped. With the default
    0 only repeated points are dropped. A longer threshold also removes the rounding-noise
    segments of a trajectory that ends at rest: such a segment has no meaningful
    direction, yet as the last segment it would set the direction of the extension.
    """

    def __init__(self, points: np.ndarray, min_segment: float = 0.0):
        points = np.asarray(points, dtype=float)
        steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if np.all(steps > min_segment):
            keep = slice(None)
        else:
            keep = [0]
            for index in range(1, len(points)):
                dx, dy = points[index] - points[keep[-1]]
                if math.hypot(dx, dy) > min_segment:
                    keep.append(index)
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


def steering_limit(v: float, config: ControllerConfig, vehicle: VehicleConfig) -> float:
    """Sec. 2: delta_lim = min(delta_max, arctan(L a_y_lim / v^2)); delta_max at v = 0."""
    v_sq = v * v                 # may underflow to 0 for a tiny positive speed
    if v_sq == 0.0:
        return config.delta_max
    return min(config.delta_max, math.atan(vehicle.wheelbase * config.a_y_lim / v_sq))


def pure_pursuit(state: VehicleState, path: Polyline, config: ControllerConfig,
                 vehicle: VehicleConfig) -> float:
    """Sec. 2: steering angle that drives the rear axle on the circle through p^r
    along psi that reaches the lookahead point."""
    p_r = np.array(rear_axle(state, vehicle))
    g = path.at(path.project(p_r) + lookahead(state.v, config))
    dx, dy = g - p_r
    distance_sq = dx * dx + dy * dy
    y_g = -math.sin(state.psi) * dx + math.cos(state.psi) * dy
    delta = math.atan(2.0 * vehicle.wheelbase * y_g / distance_sq) if distance_sq > 0.0 else 0.0
    limit = steering_limit(state.v, config, vehicle)
    return float(np.clip(delta, -limit, limit))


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


def control(state: VehicleState, t: float, selected: TimedTrajectory, config: ControllerConfig,
            vehicle: VehicleConfig) -> Command:
    T = selected.trajectory
    path = Polyline(np.column_stack((T.p_x, T.p_y)), config.pp_min_segment)
    delta = pure_pursuit(state, path, config, vehicle)
    p_ref, v_ref, a_ref = longitudinal_reference(selected, t)
    # Sec. 3: both errors along x; v_x is the measured centre velocity.
    a = a_ref + config.speed_kp * (v_ref - state.v_x) + config.position_kp * (p_ref - state.p_x)
    return Command(float(a), delta, np.array(physical_inputs(float(a), delta, config)))

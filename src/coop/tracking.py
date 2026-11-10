"""Fixed reference generation and feedback tracking for the box-center model.

Pure pursuit commands curvature directly at the vehicle center. No rear-axle
offset or wheelbase conversion is used: that would mismatch V3Env's model.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .v3_env import WorldState
from .v3_scene import SceneConfig, TrackingConfig


DEMO_MODES = ("lane-change", "slowdown", "combined")


@dataclass(frozen=True)
class SpeedProfile:
    initial: float
    target: float
    limit: float
    ramp_time: float

    @property
    def ramp(self):
        return min(self.ramp_time, abs(self.target - self.initial) / self.limit)

    @property
    def duration(self):
        return abs(self.target - self.initial) / self.limit + self.ramp

    def sample(self, time):
        """Return speed and acceleration with cosine acceleration ramps.

        Ramps have zero jerk at their endpoints. If the speed change is small,
        shorten both ramps and omit the constant-acceleration middle section.
        """
        t = np.asarray(time, dtype=np.float64)
        change = self.target - self.initial
        if change == 0:
            return np.full_like(t, self.target), np.zeros_like(t)
        ramp = self.ramp
        plateau = max(0.0, abs(change) / self.limit - ramp)
        clipped = np.clip(t, 0.0, self.duration)
        first = np.minimum(clipped, ramp)
        up_v = self.limit / 2 * (first - ramp / math.pi * np.sin(math.pi * first / ramp))
        up_a = self.limit / 2 * (1 - np.cos(math.pi * first / ramp))
        middle_v = self.limit * ramp / 2 + self.limit * (clipped - ramp)
        last = np.clip(clipped - ramp - plateau, 0.0, ramp)
        down_v = self.limit * (ramp / 2 + plateau) + self.limit / 2 * (
            last + ramp / math.pi * np.sin(math.pi * last / ramp))
        down_a = self.limit / 2 * (1 + np.cos(math.pi * last / ramp))
        magnitude = np.where(clipped < ramp, up_v,
                             np.where(clipped < ramp + plateau, middle_v, down_v))
        acceleration = np.where(clipped < ramp, up_a,
                                np.where(clipped < ramp + plateau, self.limit, down_a))
        sign = math.copysign(1.0, change)
        speed = self.initial + sign * np.clip(magnitude, 0.0, abs(change))
        speed = np.where(t >= self.duration, self.target, speed)
        acceleration = np.where((t <= 0) | (t >= self.duration), 0.0, sign * acceleration)
        return speed, acceleration


class ReferencePath:
    def __init__(self, points):
        points = np.asarray(points, dtype=np.float64)
        keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-10]
        self.points = points[keep].copy()
        self.segments = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.arc = np.r_[0.0, np.cumsum(self.lengths)]

    def project(self, point):
        """Nearest segment projection -> (arc progress, Euclidean path error)."""
        point = np.asarray(point, dtype=np.float64)
        if len(self.points) == 1:
            return 0.0, float(np.linalg.norm(point - self.points[0]))
        offset = point - self.points[:-1]
        fraction = np.clip(np.sum(offset * self.segments, axis=1) / self.lengths ** 2, 0, 1)
        nearest = self.points[:-1] + fraction[:, None] * self.segments
        distances = np.linalg.norm(nearest - point, axis=1)
        index = int(np.argmin(distances))
        return float(self.arc[index] + fraction[index] * self.lengths[index]), float(distances[index])

    def at_arc(self, progress):
        return np.array([np.interp(progress, self.arc, self.points[:, column]) for column in (0, 1)])


@dataclass
class VehicleReference:
    time: np.ndarray
    states: np.ndarray   # s, d, yaw, speed (same center reference as the model)
    profile: SpeedProfile
    path: ReferencePath
    lane_change_start: float = 0.0
    wait_path: ReferencePath | None = None

    def at_time(self, time):
        times = np.asarray(time)
        return np.stack([np.interp(times, self.time, self.states[:, i]) for i in range(4)], axis=-1)


def _vehicle_reference(scene, config, initial_s, lane, initial_speed, target_speed, change_lane=False,
                       lane_change_start=0.0):
    profile = SpeedProfile(initial_speed, target_speed, config.decel, config.speed_ramp_time)
    completion = max(profile.duration, lane_change_start + config.lane_change_time if change_lane else 0)
    extension = config.pp_max / max(min(initial_speed, target_speed), 1.0)
    time = np.arange(math.ceil((max(scene.T_demo, completion) + extension) / scene.dt_sim) + 2) * scene.dt_sim
    speed, _ = profile.sample(time)
    initial_d = scene.lane_d(lane)
    if change_lane:
        ratio = np.clip((time - lane_change_start) / config.lane_change_time, 0, 1)
        q = 10 * ratio ** 3 - 15 * ratio ** 4 + 6 * ratio ** 5
        q_rate = (30 * ratio ** 2 - 60 * ratio ** 3 + 30 * ratio ** 4) / config.lane_change_time
        lateral = initial_d + (scene.lane_d(config.target_lane) - initial_d) * q
        lateral_speed = (scene.lane_d(config.target_lane) - initial_d) * q_rate
    else:
        lateral = np.full_like(time, initial_d)
        lateral_speed = np.zeros_like(time)
    if np.any(np.abs(lateral_speed) > speed + 1e-10):
        raise ValueError("Lane-change reference needs lateral speed greater than total speed; "
                         "adjust the initial/target speed or lane_change_time")
    # v is total center speed in V3Env, not ds/dt. Integrate the longitudinal
    # component so the geometric reference also respects the speed profile.
    longitudinal_speed = np.sqrt(np.maximum(speed ** 2 - lateral_speed ** 2, 0))
    longitudinal = initial_s + np.r_[0.0, np.cumsum(
        (longitudinal_speed[:-1] + longitudinal_speed[1:]) * scene.dt_sim / 2)]
    yaw = np.arctan2(lateral_speed, longitudinal_speed)
    states = np.column_stack((longitudinal, lateral, yaw, speed))
    wait_path = ReferencePath([[initial_s, initial_d],
                               [longitudinal[-1] + config.pp_max, initial_d]]) if change_lane else None
    return VehicleReference(time, states, profile, ReferencePath(states[:, :2]), lane_change_start, wait_path)


class TrackingReferences:
    def __init__(self, scene: SceneConfig, config: TrackingConfig, mode: str):
        if mode not in DEMO_MODES:
            raise ValueError(f"Unknown demo mode: {mode}")
        change = mode in ("lane-change", "combined")
        slow = mode in ("slowdown", "combined")
        v1_target = config.v1_target_speed if change else scene.v1
        v2_target = config.v2_target_speed if slow else scene.v2
        if max(v1_target, v2_target) > scene.v_max:
            raise ValueError("Demo target speeds must not exceed v_max")
        self.mode, self.scene, self.config = mode, scene, config
        self.vehicles = (
            _vehicle_reference(scene, config, scene.s1, scene.lane1, scene.v1, v1_target, change),
            _vehicle_reference(scene, config, scene.s2, scene.lane2, scene.v2, v2_target),
        )
        self.completion_time = max(config.lane_change_time if change else 0,
                                   *(reference.profile.duration for reference in self.vehicles))

    def compare(self, rollout):
        """Attach time references and geometric errors to actual recorded states."""
        time, actual = rollout.arrays["time"], rollout.arrays["vehicles"]
        reference = np.stack([vehicle.at_time(time) for vehicle in self.vehicles], axis=1)
        path_error = np.array([[self.vehicles[i].path.project(state[i, :2])[1] for i in (0, 1)]
                               for state in actual])
        speed_error = actual[:, :, 3] - reference[:, :, 3]
        s_error = actual[:, :, 0] - reference[:, :, 0]
        acceleration = np.stack([vehicle.profile.sample(time)[1] for vehicle in self.vehicles], axis=1)
        rollout.arrays.update(reference_states=reference, reference_acceleration=acceleration,
                              path_error=path_error, speed_error=speed_error, s_error=s_error,
                              path_V1=self.vehicles[0].path.points, path_V2=self.vehicles[1].path.points)
        metrics = {"reference_completion_time": self.completion_time,
                   "reference_complete": bool(time[-1] >= self.completion_time)}
        for i, name in enumerate(("V1", "V2")):
            metrics[name] = {
                "max_path_error_m": float(path_error[:, i].max()),
                "max_speed_tracking_error_mps": float(np.abs(speed_error[:, i]).max()),
                "max_s_tracking_error_m": float(np.abs(s_error[:, i]).max()),
                "final_speed_error_mps": float(abs(actual[-1, i, 3] - self.vehicles[i].profile.target)),
                "final_reference_speed_error_mps": float(abs(speed_error[-1, i])),
                "final_lateral_error_m": float(abs(actual[-1, i, 1] - self.vehicles[i].states[-1, 1])),
                "target_speed_mps": self.vehicles[i].profile.target,
            }
        rollout.metrics["tracking"] = metrics


def pure_pursuit_curvature(car, path: ReferencePath, config: TrackingConfig):
    """Circle through the model's center pose and lookahead point: k=2*y_local/r²."""
    progress, _ = path.project((car.s, car.d))
    lookahead = np.clip(config.pp_base + config.pp_time * car.v, config.pp_min, config.pp_max)
    target = path.at_arc(progress + lookahead)
    dx, dy = target - np.array([car.s, car.d])
    distance_squared = dx * dx + dy * dy
    if distance_squared < 1e-12:
        return 0.0
    lateral = -math.sin(car.yaw) * dx + math.cos(car.yaw) * dy
    return float(2 * lateral / distance_squared)


def normalize_inputs(physical_inputs, scene: SceneConfig):
    """Clip physical acceleration/curvature bounds and convert exactly to model units."""
    values = np.asarray(physical_inputs, dtype=np.float64)
    if values.shape != (2, 2) or not np.isfinite(values).all():
        raise ValueError("physical inputs must be a finite (2, 2) array")
    return np.clip(values / np.array([scene.accel_scale, scene.curv_scale]), -1.0, 1.0)


class TrackingController:
    def __init__(self, references: TrackingReferences):
        self.references = references

    def __call__(self, state: WorldState):
        commands = []
        config = self.references.config
        local_time = state.time - getattr(self.references, "time_origin", 0.0)
        for car, reference in zip(state.vehicles, self.references.vehicles):
            speed, acceleration = reference.profile.sample(local_time)
            # Time-indexed position term: feasibility was checked on the planned
            # timing, so the longitudinal position s is held to s_ref(t) as well.
            position = float(np.interp(local_time, reference.time, reference.states[:, 0]))
            acceleration = (float(acceleration) + config.speed_kp * (float(speed) - car.v)
                            + config.position_kp * (position - car.s))
            # Delayed candidates hold the initial lane until their scheduled start;
            # otherwise geometric lookahead would anticipate the delayed maneuver.
            path = reference.wait_path if local_time < reference.lane_change_start else reference.path
            curvature = pure_pursuit_curvature(car, path or reference.path, config)
            commands.append([acceleration, curvature])
        return normalize_inputs(commands, self.references.scene)

"""Current-pose, timed connections for rolling references (vehicle-center model)."""
from dataclasses import asdict, dataclass
import math

import numpy as np

from .planning import Candidate, CandidateMessage, vehicle_cost
from .tracking import ReferencePath, SpeedProfile, VehicleReference


def hermite(time, duration, initial, rate, acceleration, target):
    """Quintic with initial value/rate/acceleration and zero terminal derivatives."""
    r = np.clip(np.asarray(time, dtype=float)/duration, 0, 1)
    delta = target-initial
    c = [initial, rate*duration, .5*acceleration*duration**2,
         10*delta-6*rate*duration-1.5*acceleration*duration**2,
         -15*delta+8*rate*duration+1.5*acceleration*duration**2,
         6*delta-3*rate*duration-.5*acceleration*duration**2]
    value = sum(c[i]*r**i for i in range(6))
    velocity = sum(i*c[i]*r**(i-1) for i in range(1, 6))/duration
    accel = sum(i*(i-1)*c[i]*r**(i-2) for i in range(2, 6))/duration**2
    ended = np.asarray(time) >= duration
    return np.where(ended, target, value), np.where(ended, 0., velocity), np.where(ended, 0., accel)


class ConnectedSpeedProfile:
    """Keep the existing profile clock and splice measured speed/acceleration.

    Same-target updates continue the old profile rather than restarting ramps.
    Corrections vanish after connection_time; feasibility checks their bounds.
    """
    def __init__(self, base, offset, speed, acceleration, connection_time):
        self.base, self.offset, self.initial = base, offset, speed
        self.target = base.target
        v, a = base.sample(offset)
        self.dv, self.da = speed-float(v), acceleration-float(a)
        self.connection_time = connection_time
        self.duration = max(base.duration-offset, connection_time if abs(self.dv)+abs(self.da) > 1e-12 else 0.)

    def sample(self, time):
        speed, acceleration = self.base.sample(np.asarray(time)+self.offset)
        dv, da, _ = hermite(time, self.connection_time, self.dv, self.da, 0, 0)
        return speed+dv, acceleration+da


@dataclass(frozen=True)
class ActionProgress:
    target_lane: int
    lane_start_global: float
    lane_end_global: float
    waiting_d: float
    speed_target: float
    speed_start_global: float
    speed_end_global: float


def current_reference(scene, tracking, rolling, car, profile, action, now, horizon, acceleration, curvature):
    """Forward-road references support nonzero yaw without projecting the pose.

    d'(0)=v*sin(yaw), d''(0)=a*sin(yaw)+v²*k*cos(yaw). Longitudinal
    speed sqrt(v²-d'²) preserves total center speed, as in the original generator.
    Reverse-facing poses are explicitly outside this straight-road generator.
    """
    if math.cos(car.yaw) < 0:
        raise ValueError("rolling straight-road reference does not support reverse-facing poses")
    delay = max(0., action.lane_start_global-now)
    end = max(action.lane_end_global-now, rolling.connection_time)
    if delay:
        end = max(action.lane_end_global-now, delay+scene.dt_sim)
    extension = tracking.pp_max/max(min(car.v, profile.target), 1.)
    time = np.arange(math.ceil((max(horizon, end, profile.duration)+extension)/scene.dt_sim)+2)*scene.dt_sim
    speed, _ = profile.sample(time)
    lateral_rate = car.v*math.sin(car.yaw)
    lateral_acceleration = acceleration*math.sin(car.yaw) + car.v**2*curvature*math.cos(car.yaw)
    target_d = scene.lane_d(action.target_lane)
    if delay:
        pre, pre_rate, _ = hermite(time, delay, car.d, lateral_rate, lateral_acceleration, action.waiting_d)
        post, post_rate, _ = hermite(time-delay, end-delay, action.waiting_d, 0, 0, target_d)
        lateral, rate = np.where(time < delay, pre, post), np.where(time < delay, pre_rate, post_rate)
    else:
        lateral, rate, _ = hermite(time, end, car.d, lateral_rate, lateral_acceleration, target_d)
    if np.any(speed < -1e-8) or np.any(np.abs(rate) > speed+1e-8):
        raise ValueError("current-state connection requires negative speed or lateral rate above total speed")
    ds = np.sqrt(np.maximum(speed**2-rate**2, 0))
    longitudinal = car.s+np.r_[0., np.cumsum((ds[:-1]+ds[1:])*scene.dt_sim/2)]
    yaw = np.arctan2(rate, ds)
    yaw += round((car.yaw-float(yaw[0]))/(2*math.pi))*2*math.pi
    if car.v == 0:
        yaw = np.where(speed < 1e-10, car.yaw, yaw)
    states = np.column_stack((longitudinal, lateral, yaw, speed))
    states[0] = [car.s, car.d, car.yaw, car.v]
    wait_path = ReferencePath(np.column_stack((longitudinal, pre))) if delay else None
    return VehicleReference(time, states, profile, ReferencePath(states[:, :2]), delay, wait_path)


def generate_current_candidates(scene, tracking, config, rolling, world, time, actions, active,
                                acceleration, curvature, only_specs=None):
    messages = []
    for i, name in enumerate(("V1", "V2")):
        car = world.vehicles[i]
        episode_speed = scene.v1 if i == 0 else scene.v2
        episode_lane = scene.lane1 if i == 0 else scene.lane2
        preferred = getattr(config, f"preferred_lane_v{i+1}")
        old = actions[i]
        specs = getattr(config, f"v{i+1}_candidates") if only_specs is None else (only_specs[i],)
        weights = [getattr(config, f"w_{key}_v{i+1}") for key in ("progress", "speed", "accel", "lane")]
        candidates = []
        for spec in specs:
            try:
                target_speed = {"initial": episode_speed, "slow": getattr(config, f"v{i+1}_slow")}.get(spec.target_speed, spec.target_speed)
                target_lane = int({"initial": episode_lane, "preferred": preferred}.get(spec.target_lane, spec.target_lane))
                if target_speed > scene.v_max or (spec.target_speed == "slow" and target_speed > episode_speed):
                    raise ValueError("candidate target exceeds model limit or slow target exceeds episode initial speed")
                # Commitment preserves both pending wait and ongoing lane changes.
                if old is not None and target_lane != old.target_lane:
                    settled = (abs(car.d-scene.lane_d(old.target_lane)) <= rolling.lane_tolerance
                               and abs(math.remainder(car.yaw, 2*math.pi)) <= rolling.yaw_tolerance)
                    if world.time < old.lane_end_global or not settled:
                        raise ValueError("ongoing lane maneuver target is committed")
                if old is not None and target_lane == old.target_lane:
                    start, end, waiting_d = old.lane_start_global, old.lane_end_global, old.waiting_d
                else:
                    start = world.time+spec.lane_change_start
                    # Holding an already occupied target does not start a new lane change.
                    holding = abs(car.d-scene.lane_d(target_lane)) < 1e-10 and abs(math.sin(car.yaw)) < 1e-10
                    end = start+(0 if holding else spec.lane_change_time)
                    waiting_d = car.d
                same_speed = active is not None and old is not None and abs(old.speed_target-target_speed) < 1e-9
                if same_speed:
                    base, offset = active.vehicles[i].profile, world.time-active.time_origin
                    speed_start, speed_end = old.speed_start_global, old.speed_end_global
                else:
                    base, offset = SpeedProfile(car.v, target_speed, spec.decel, tracking.speed_ramp_time), 0.
                    speed_start, speed_end = world.time, world.time+base.duration
                profile = ConnectedSpeedProfile(base, offset, car.v, acceleration[i], rolling.connection_time)
                action = ActionProgress(target_lane, start, end, waiting_d, target_speed, speed_start, speed_end)
                ref = current_reference(scene, tracking, rolling, car, profile, action, world.time,
                                        float(time[-1]), acceleration[i], curvature[i])
                states, a = ref.at_time(time), profile.sample(time)[1]
                features, cost = vehicle_cost(time, states, a, scene.lane_d(preferred), weights)
                details = {"time_origin_global": world.time, "action": asdict(action),
                           "speed_profile_continued": same_speed,
                           "connection_end_relative": max(end-world.time, rolling.connection_time)}
                candidates.append(Candidate(name, spec.id, spec, ref, states, a, features, cost, details=details))
            except ValueError as error:
                candidates.append(Candidate(name, spec.id, spec, None, None, None, None, None, str(error)))
        messages.append(CandidateMessage(name, tuple(candidates), world.time, world.time))
    return tuple(messages)

"""Sampled geometric/dynamic checks shared by plans and actual execution.

Lane occupancy is every lane band touched by the body's lateral projection.
If two bodies share a lane, their longitudinal projected bumper gap must be
g0 + h*v_follower. The follower is recomputed by center s at every sample;
equal-s uses the larger speed. Thus passing/order exchange is not an exception.
No lane-center rounding and no fixed leader assignment are used.
"""
from dataclasses import dataclass

import numpy as np


PAIR_IDS = ("V1:V2", "V1:accident", "V2:accident")


def projected_extents(states, length, width):
    yaw = states[..., 2]
    return ((length * np.abs(np.cos(yaw)) + width * np.abs(np.sin(yaw))) / 2,
            (length * np.abs(np.sin(yaw)) + width * np.abs(np.cos(yaw))) / 2)


def sat_margin(a, b, size_a, size_b):
    """Maximum signed separating-axis gap, NOT Euclidean box distance.

    <=0 means touching/overlapping boxes, matching the Kit contact convention.
    Use float64 for reference diagnostics; the simulator retains its float32 SAT.
    """
    delta = b[..., :2] - a[..., :2]
    gaps = []
    for yaw in (a[..., 2], b[..., 2]):
        for angle in (yaw, yaw + np.pi / 2):
            def radius(state, size):
                difference = state[..., 2] - angle
                return (size[0]*np.abs(np.cos(difference)) + size[1]*np.abs(np.sin(difference))) / 2
            gap = np.abs(delta[..., 0]*np.cos(angle) + delta[..., 1]*np.sin(angle))
            gaps.append(gap - radius(a, size_a) - radius(b, size_b))
    return np.max(gaps, axis=0)


def occupied_lanes(states, size, road):
    _, lateral_extent = projected_extents(states, *size)
    low, high = states[:, 1] - lateral_extent, states[:, 1] + lateral_extent
    centers = np.asarray(road.lane_centers)
    return ((high[:, None] >= centers - road.lane_width/2)
            & (low[:, None] <= centers + road.lane_width/2))


def pair_gap(a, b, size_a, size_b, road, config):
    extent_a, _ = projected_extents(a, *size_a)
    extent_b, _ = projected_extents(b, *size_b)
    gap = np.abs(a[:, 0] - b[:, 0]) - extent_a - extent_b
    follower_speed = np.where(a[:, 0] < b[:, 0], a[:, 3], b[:, 3])
    follower_speed = np.where(a[:, 0] == b[:, 0], np.maximum(a[:, 3], b[:, 3]), follower_speed)
    required = config.min_gap + config.time_headway * follower_speed
    shared = np.any(occupied_lanes(a, size_a, road) & occupied_lanes(b, size_b, road), axis=1)
    return gap, required, shared


@dataclass
class CheckResult:
    report: dict
    arrays: dict


def check_trajectories(time, states, world, scene, config, acceleration=None, lateral_acceleration=None):
    """Check only the supplied samples/time interval, without changing any state."""
    time, states = np.asarray(time, dtype=float), np.asarray(states, dtype=float)
    if states.shape != (len(time), 2, 4) or not np.isfinite(states).all():
        raise ValueError("checks require finite (N,2,4) states")
    if len(time) == 0 or not np.isfinite(time).all() or np.any(np.diff(time) <= 0):
        raise ValueError("checks require nonempty, finite, increasing time")
    if len(time) > 1:
        yaw_rate = np.gradient(np.unwrap(states[:, :, 2], axis=0), time, axis=0)
        if acceleration is None:
            acceleration = np.gradient(states[:, :, 3], time, axis=0)
    else:
        yaw_rate = np.zeros((1, 2))
        if acceleration is None:
            acceleration = np.zeros((1, 2))
    acceleration = np.asarray(acceleration)
    lateral_acceleration = states[:, :, 3]*yaw_rate if lateral_acceleration is None else np.asarray(lateral_acceleration)
    if any(values.shape != (len(time), 2) or not np.isfinite(values).all()
           for values in (acceleration, lateral_acceleration)):
        raise ValueError("acceleration diagnostics must be finite (N,2) arrays")
    curvature = np.divide(yaw_rate, states[:, :, 3], out=np.zeros_like(yaw_rate),
                          where=states[:, :, 3] > 1e-10)
    road = world.road
    accident = world.accident
    static = np.tile([accident.s, accident.d, accident.yaw, accident.v], (len(time), 1))
    actors = [states[:, 0], states[:, 1], static]
    sizes = [(v.length, v.width) for v in (*world.vehicles, accident)]
    constraints = {}

    def record(name, margin, unit, contact=False):
        margin = np.asarray(margin)
        finite = np.isfinite(margin)
        violation = finite & ((margin <= 0) if contact else (margin < -1e-9))
        bad = np.flatnonzero(violation)
        constraints[name] = {
            "minimum_margin": float(np.min(margin[finite])) if finite.any() else None,
            "unit": unit, "active_samples": int(finite.sum()),
            "first_violation_time": float(time[bad[0]]) if len(bad) else None,
            "violating_samples": int(violation.sum()),
        }

    gaps, required_gaps, shared_lanes = [], [], []
    for (i, j), name in zip(((0, 1), (0, 2), (1, 2)), PAIR_IDS):
        record(f"collision:{name}", sat_margin(actors[i], actors[j], sizes[i], sizes[j]), "m", contact=True)
        gap, required, shared = pair_gap(actors[i], actors[j], sizes[i], sizes[j], road, config)
        record(f"safety_gap:{name}", np.where(shared, gap-required, np.nan), "m")
        gaps.append(gap)
        required_gaps.append(required)
        shared_lanes.append(shared)
    for i, name in enumerate(("V1", "V2")):
        s, d, _, speed = states[:, i].T
        hs, hd = projected_extents(states[:, i], *sizes[i])
        margin = np.minimum.reduce([s-hs-road.s_min, road.s_max-s-hs,
                                    d-hd-road.d_min, road.d_max-d-hd]) - config.road_margin
        record(f"road:{name}", margin, "m")
        record(f"acceleration:{name}", min(config.max_accel, scene.accel_scale)-np.abs(acceleration[:, i]), "m/s^2")
        record(f"lateral_acceleration:{name}", config.max_lateral_accel-np.abs(lateral_acceleration[:, i]), "m/s^2")
        record(f"speed:{name}", np.minimum(speed, scene.v_max-speed), "m/s")
        record(f"curvature:{name}", scene.curv_scale-np.abs(curvature[:, i]), "1/m")
    violations = [dict(constraint=name, **value) for name, value in sorted(constraints.items())
                  if value["first_violation_time"] is not None]
    return CheckResult({
        "feasible": not violations,
        "interval_s": [float(time[0]), float(time[-1])], "sample_count": len(time),
        "max_sample_spacing_s": float(np.diff(time).max()) if len(time) > 1 else 0.0,
        "first_violation_time": min(v["first_violation_time"] for v in violations) if violations else None,
        "violations": violations, "constraints": constraints,
        "scope": "supplied sampled states only; no inter-sample, beyond-horizon, or tracking guarantee",
    }, {"pair_gap": np.stack(gaps, axis=1), "pair_required_gap": np.stack(required_gaps, axis=1),
        "pair_shared_lane": np.stack(shared_lanes, axis=1)})


class RuntimeSafetyMonitor:
    """Observe every actual state during the run, including initial/final states.

    Diagnostic only: observing never supplies an action or changes termination.
    Full-interval dynamic margins are summarized separately after recording.
    """
    def __init__(self, config):
        self.config = config
        self.times = []
        self.first_violations = {}

    def __call__(self, world):
        self.times.append(world.time)
        cars = (*world.vehicles, world.accident)
        states = [np.array([[car.s, car.d, car.yaw, car.v]]) for car in cars]
        sizes = [(car.length, car.width) for car in cars]
        for (i, j), name in zip(((0, 1), (0, 2), (1, 2)), PAIR_IDS):
            if sat_margin(states[i], states[j], sizes[i], sizes[j])[0] <= 0:
                self.first_violations.setdefault(f"collision:{name}", world.time)
            gap, required, shared = pair_gap(states[i], states[j], sizes[i], sizes[j], world.road, self.config)
            if shared[0] and gap[0] < required[0]-1e-9:
                self.first_violations.setdefault(f"safety_gap:{name}", world.time)


def check_execution(rollout, scene, config, monitor=None):
    """Applied-interval acceleration, separate from reference-plan diagnostics."""
    actual = rollout.arrays["vehicles"]
    acceleration = np.vstack((np.zeros((1, 2)), rollout.arrays["effective_acceleration"]))
    mean_speed = (actual[:-1, :, 3] + actual[1:, :, 3]) / 2
    lateral = np.vstack((np.zeros((1, 2)), mean_speed**2 * rollout.arrays["inputs"][:, :, 1]))
    result = check_trajectories(rollout.arrays["time"], actual, rollout.initial_state, scene,
                                config, acceleration, lateral)
    if monitor is not None:
        if not np.array_equal(monitor.times, rollout.arrays["time"]):
            raise RuntimeError("runtime safety monitor missed a recorded state")
        result.report["online_safety_monitor"] = {
            "sample_count": len(monitor.times), "first_violations": monitor.first_violations,
            "scope": "collision and safety gap checked during execution at every actual state; diagnostic only",
        }
    rollout.metrics["runtime_checks"] = result.report
    rollout.arrays.update({f"runtime_{key}": value for key, value in result.arrays.items()})
    return result

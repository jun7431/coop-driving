"""Record actual states and inputs from the two-vehicle environment.

The controller only receives an immutable current WorldState. Diagnostics are
raw contact/off-road events, not Kit reward, feasibility or a project score.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .v3_env import VEHICLE_IDS, V3Env, WorldState


def _rows(state: WorldState):
    return [[car.s, car.d, car.yaw, car.v] for car in state.vehicles]


@dataclass
class Rollout:
    arrays: dict[str, np.ndarray]
    metrics: dict
    events: list[dict]
    initial_state: WorldState
    final_state: WorldState


class SimulationStop(RuntimeError):
    """Explicit logical termination before the next input; no stopping maneuver."""


def run_simulation(env: V3Env, controller, observer=None) -> Rollout:
    """inputs[k] act on states[k] to produce states[k+1]; no input after termination."""
    initial = env.get_state()
    if observer is not None:
        observer(initial)
    states = [_rows(initial)]
    requested, actions, inputs, effective_acceleration = [], [], [], []
    collisions_seen, offroad_seen = set(), set()
    events = []

    def record_events(state, collisions, offroad):
        for pair in collisions:
            if pair not in collisions_seen:
                events.append({"kind": "collision", "actors": list(pair), "step": state.step, "time": state.time})
                collisions_seen.add(pair)
        for name in offroad:
            if name not in offroad_seen:
                events.append({"kind": "offroad", "actor": name, "step": state.step, "time": state.time})
                offroad_seen.add(name)

    record_events(initial, env.collisions, env.offroad)
    stopped = None
    try:
        if hasattr(controller, "start"):
            controller.start(initial)
        while not env.done:
            result = env.step(controller(env.get_state()))
            if observer is not None:
                observer(result.state)
            states.append(_rows(result.state))
            requested.append(result.requested_actions)
            actions.append(result.actions)
            inputs.append(result.inputs)
            effective_acceleration.append(result.effective_acceleration)
            record_events(result.state, result.collisions, result.offroad)
    except SimulationStop as error:
        stopped = str(error)
        events.append({"kind": "replanning_failed", "step": env.steps,
                       "time": env.get_state().time, "reason": stopped})

    final = env.get_state()
    vehicles = np.asarray(states, dtype=np.float32)
    v2 = vehicles[:, 1]
    accident = np.tile([initial.accident.s, initial.accident.d, initial.accident.yaw, 0.0, 0.0],
                       (len(vehicles), 1)).astype(np.float32)
    time = np.arange(len(vehicles), dtype=np.float64) * env.scene.dt_sim
    arrays = {
        "vehicle_ids": np.array(VEHICLE_IDS),
        "vehicles": vehicles,                      # (N+1, 2, 4), s, d, yaw, speed
        "states": vehicles[:, 0],                  # retain the previous V1 output name/shape
        "V2": np.column_stack((v2[:, :3],          # retain old V2 x,y,yaw,vx,vy format, now actual
                               v2[:, 3] * np.cos(v2[:, 2]), v2[:, 3] * np.sin(v2[:, 2]))),
        "accident": accident,
        "time": time,
        "input_time": time[:-1],
        "requested_actions": np.asarray(requested, dtype=np.float32).reshape(-1, 2, 2),
        "actions": np.asarray(actions, dtype=np.float32).reshape(-1, 2, 2),
        "inputs": np.asarray(inputs, dtype=np.float32).reshape(-1, 2, 2),
        "effective_acceleration": np.asarray(effective_acceleration, dtype=np.float32).reshape(-1, 2),
    }
    reasons = []
    if stopped is not None:
        reasons.append("replanning_failed")
    if env.scene.terminate_on_collision and env.collisions:
        reasons.append("collision")
    if env.scene.terminate_on_offroad and env.offroad:
        reasons.append("offroad")
    if env.steps >= env.max_steps:
        reasons.append("time_limit")
    metrics = {
        "length": env.steps, "duration": final.time,
        "collision": bool(collisions_seen), "offroad": bool(offroad_seen),
        "collision_pairs": [list(pair) for pair in sorted(collisions_seen)],
        "offroad_vehicles": sorted(offroad_seen), "termination_reasons": reasons,
    }
    return Rollout(arrays, metrics, events, initial, final)

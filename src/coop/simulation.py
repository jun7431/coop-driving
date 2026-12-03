"""Closed-loop simulation (simulation.tex): measure, mode, plan, select, track.

Every planning period h the vehicles plan from the measured state, select a pair
(or enter Fallback), and the controller tracks the selected trajectories for
h / dt_sim simulation steps. Contact and road departure are recorded only.

Team extension, not in docs/ (communication.enabled = false): no V2V exchange and no joint
selection; see run_independent.
"""
from __future__ import annotations

import json
import time as wallclock
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .config import Config
from .control import TimedTrajectory, control
from .cooperation import (
    Decision,
    OwnDecision,
    VehiclePlan,
    fallback_trajectory,
    select_own,
    select_pair,
)
from .planners.common import Candidate, Obstacle
from .planners.fcp import FcpPlanner
from .planners.lane_change import LaneChangePlanner
from .planners.lane_keeping import LaneKeepingPlanner
from .scene import (
    Mode,
    ObstacleState,
    VehicleState,
    WorldState,
    contact_pairs,
    contacts,
    current_lane,
    initial_state,
    is_ahead,
    planning_mode,
    road_departures,
    sample_scene,
)
from .vehicle import step_obstacle, step_vehicle

VEHICLES = ("E", "O")


@dataclass
class StepLog:
    """Per-step arrays (simulation.tex Sec. 2, Log). States have one more row than commands."""
    t: list = field(default_factory=list)
    E: list = field(default_factory=list)            # (p_x, p_y, psi, v): centre, heading, rear-axle speed
    O: list = field(default_factory=list)
    E_vel: list = field(default_factory=list)        # (v_x, v_y): centre velocity
    O_vel: list = field(default_factory=list)
    S: list = field(default_factory=list)            # (p_x, p_y, v_x)
    S_extra: list = field(default_factory=list)      # (extra obstacle S1.., (p_x, p_y, v_x))
    command_raw: list = field(default_factory=list)  # (vehicle, [a, delta]) before clipping
    command_clipped: list = field(default_factory=list)
    contact: list = field(default_factory=list)      # scene.contact_pairs per state: E-O, E-S, O-S,
                                                     # then E-S1, O-S1, ... for the extra obstacles
    road_departure: list = field(default_factory=list)  # (E, O) per state

    def record_state(self, world: WorldState, config: Config) -> None:
        self.t.append(world.t)
        self.E.append(astuple_state(world.E))
        self.O.append(astuple_state(world.O))
        self.E_vel.append((world.E.v_x, world.E.v_y))
        self.O_vel.append((world.O.v_x, world.O.v_y))
        self.S.append((world.S.p_x, world.S.p_y, world.S.v_x))
        self.S_extra.append([(o.p_x, o.p_y, o.v_x) for o in world.extras])
        pairs = contacts(world, config.scene)
        self.contact.append([p in pairs for p in contact_pairs(len(world.extras))])
        departed = road_departures(world, config.scene)
        self.road_departure.append([v in departed for v in VEHICLES])

    def arrays(self) -> dict[str, np.ndarray]:
        arrays = {name: np.asarray(getattr(self, name), dtype=bool if name in ("contact", "road_departure")
                                   else float)
                  for name in self.__dataclass_fields__}
        # (states, extra obstacles, 3) also when there is no extra obstacle.
        arrays["S_extra"] = arrays["S_extra"].reshape(len(self.t), -1, arrays["S"].shape[-1])
        return arrays


@dataclass
class SimulationResult:
    config: Config
    seed: int | None
    initial: WorldState
    steps: StepLog
    cycles: list
    fallback_time: float | None
    wall_time: float
    planned: np.ndarray        # (cycles, vehicle E/O, k = 0..N, (p_x, p_y)) tracked in each cycle
    candidates: np.ndarray     # (cycles, vehicle E/O, candidate slot, k = 0..N, (p_x, p_y)); NaN if
                               # the slot is unused, infeasible or the cycle is in Fallback. Slot order
                               # follows cycles.json "candidates".
    fallback_cause: str | None = None  # "no_feasible_pair" or "deadline"
    # Without communication (team extension) each vehicle enters Fallback on its own:
    # {vehicle: time or None} and {vehicle: "no_feasible_candidate", "deadline" or None};
    # fallback_time and fallback_cause are then those of the first vehicle to enter.
    fallback_times: dict | None = None
    fallback_causes: dict | None = None


def astuple_state(state: VehicleState) -> tuple:
    return (state.p_x, state.p_y, state.psi, state.v)


def other_vehicle(name: str) -> str:
    return VEHICLES[1 - VEHICLES.index(name)]


def leading_obstacle(vehicle: VehicleState, obstacles, config: Config) -> ObstacleState:
    """Team Q10: the nearest non-communicating vehicle ahead in the current lane."""
    ahead = [o for o in obstacles if is_ahead(vehicle, o, config.scene)]
    return min(ahead, key=lambda o: o.p_x - vehicle.p_x)


class Planners:
    def __init__(self, config: Config):
        self.config = config
        self.fcp = FcpPlanner(config)
        self.lc = LaneChangePlanner(config)
        self.lk = LaneKeepingPlanner(config)

    def plan(self, name: str, state: VehicleState, obstacles,
             peer: VehicleState | None = None) -> tuple[Mode, list[Candidate]]:
        """Step 3 of simulation.tex: every candidate starts from the measured state.

        ``peer`` (team extension, communication.enabled = false) is the measured state of
        the other vehicle, treated like a non-communicating vehicle: constant measured v_x,
        staying in its current lane, with its own length."""
        scene = self.config.scene
        lengths = {id(o): scene.L_S for o in obstacles}
        if peer is not None:
            seen = ObstacleState(peer.p_x, peer.p_y, peer.v_x)
            lengths[id(seen)] = getattr(scene, f"L_{other_vehicle(name)}")
            obstacles = (*obstacles, seen)
        # The QP initial values are the measured centre velocity (controller.tex Sec. 3).
        p_x0, v_x0 = state.p_x, state.v_x
        p_y0, v_y0 = state.p_y, state.v_y
        p_cen = scene.lane_center(current_lane(p_y0, scene))
        p_des = scene.lane_center(getattr(scene, f"preferred_lane_{name}"))
        mode = planning_mode(state, obstacles, scene)
        if mode is Mode.FCP:
            return mode, self.fcp.plan(p_x0, v_x0, p_cen, p_des)
        length = getattr(scene, f"L_{name}")
        # Team Q11: every non-communicating vehicle; the LC planner keeps those in the
        # current and target lanes (ocp_lane_change.tex Sec. 1).
        others = [Obstacle(o.p_x, o.p_y, o.v_x, lengths[id(o)]) for o in obstacles]
        lead = leading_obstacle(state, obstacles, self.config)
        keep = self.lk.plan(p_x0, v_x0, p_cen, p_des,
                            Obstacle(lead.p_x, lead.p_y, lead.v_x, lengths[id(lead)]))
        return mode, [*self.lc.plan(p_x0, v_x0, p_y0, v_y0, p_des, length, others), keep]


def candidate_record(c: Candidate) -> dict:
    terms = {k: v for k, v in c.cost_terms.items() if isinstance(v, (int, float, str))}
    return {"label": c.label, "feasible": c.feasible, "cost": c.cost, "status": c.status,
            "reason": c.reason, "terms": terms}


def candidate_paths(cycle_candidates: list, n_points: int) -> np.ndarray:
    """Pad the per-cycle candidate positions into one NaN-filled array for steps.npz."""
    slots = max((len(c[n]) for c in cycle_candidates for n in VEHICLES), default=0)
    paths = np.full((len(cycle_candidates), len(VEHICLES), slots, n_points, 2), np.nan)
    for m, cands in enumerate(cycle_candidates):
        for j, n in enumerate(VEHICLES):
            for s, c in enumerate(cands[n]):
                if c.trajectory is not None:
                    paths[m, j, s] = np.column_stack((c.trajectory.p_x, c.trajectory.p_y))
    return paths


def decision_record(d: Decision) -> dict:
    return {"fallback": d.fallback, "pair": d.pair, "F": [list(p) for p in d.feasible_pairs],
            "M": [list(p) for p in d.minimizers], "tie_broken": d.tie_broken,
            "joint_costs": {f"{i},{j}": cost for (i, j), cost in d.joint_costs.items()}}


def own_decision_record(decisions: dict[str, OwnDecision]) -> dict:
    """Without communication: "pair" holds the label each vehicle selected for itself (None
    if it has no feasible candidate or is in Fallback); "own" the selection per vehicle."""
    return {"fallback": any(d.fallback for d in decisions.values()),
            "pair": [decisions[n].label if n in decisions else None for n in VEHICLES],
            "tie_broken": any(d.tie_broken for d in decisions.values()),
            "own": {n: {"fallback": d.fallback, "label": d.label, "minimizers": list(d.minimizers),
                        "tie_broken": d.tie_broken} for n, d in decisions.items()}}


def tracked_positions(active: dict[str, TimedTrajectory]) -> list[np.ndarray]:
    return [np.column_stack((active[n].trajectory.p_x, active[n].trajectory.p_y)) for n in VEHICLES]


def advance(world: WorldState, t: float, step: int, active: dict[str, TimedTrajectory],
            config: Config, log: StepLog) -> WorldState:
    """One simulation step from time t to step * dt_sim: both vehicles track their
    trajectories in effect, the non-communicating vehicles move at constant velocity."""
    scene = config.scene
    raw, clipped, nxt = [], [], {}
    for n in VEHICLES:
        state = getattr(world, n)
        command = control(state, t, active[n], config.controller, config.vehicle)
        a, delta = command.u
        raw.append((command.a, command.delta))
        clipped.append((float(a), float(delta)))
        nxt[n] = step_vehicle(state, float(a), float(delta), scene.dt_sim, scene.v_max, config.vehicle)
    world = WorldState(round(step * scene.dt_sim, 12), nxt["E"], nxt["O"],
                       step_obstacle(world.S, scene.dt_sim),
                       tuple(step_obstacle(o, scene.dt_sim) for o in world.extras))
    log.command_raw.append(raw)
    log.command_clipped.append(clipped)
    log.record_state(world, config)
    return world


def covers_next_period(timed: dict[str, TimedTrajectory] | None, t_m: float, P) -> bool:
    """Team 3-a: a kept trajectory must still define the reference over [t_m, t_m + h]
    (controller.tex: t0 <= t <= t0 + N h). Compared in whole planning periods."""
    if timed is None:
        return False
    first = next(iter(timed.values())).t0
    return round((t_m - first) / P.h) + 1 <= P.N


def run_simulation(config: Config, clock=wallclock.perf_counter) -> SimulationResult:
    """``clock`` returns seconds; it measures each vehicle's planning and selection time
    against planner.time_budget (system_overview.tex, Execution and replanning)."""
    started = wallclock.perf_counter()
    scene, seed = sample_scene(config)
    config = type(config)(**{**{f: getattr(config, f) for f in config.__dataclass_fields__}, "scene": scene})
    if not config.communication.enabled:
        return run_independent(config, seed, started, clock)
    planners = Planners(config)
    P = config.planner
    steps_per_cycle = round(P.h / scene.dt_sim)
    n_cycles = round(scene.T_sim / P.h)
    world = initial_state(scene)
    initial = world
    log = StepLog()
    log.record_state(world, config)
    cycles, fallback_centre, fallback_time, planned, cycle_candidates = [], None, None, [], []
    fallback_cause, timed = None, None
    for m in range(n_cycles):
        t_m = m * P.h
        states = {"E": world.E, "O": world.O}
        record = {"cycle": m, "t": t_m, "fallback": fallback_centre is not None}
        enter_fallback = False
        if fallback_centre is None:
            plans, plan_time = {}, {}
            for name in VEHICLES:
                begin = clock()
                mode, cands = planners.plan(name, states[name], world.obstacles)
                plan_time[name] = clock() - begin
                plans[name] = VehiclePlan(name, mode, states[name].p_x, getattr(scene, f"L_{name}"),
                                          getattr(scene, f"W_{name}"), tuple(cands))
            begin = clock()
            decision = select_pair(plans["E"], plans["O"], config.selection)
            select_time = clock() - begin
            # Team 5-a: each vehicle's own planning time plus the joint selection time.
            compute = {n: plan_time[n] + select_time for n in VEHICLES}
            missed = {n: compute[n] > P.time_budget for n in VEHICLES}
            # Team 2-a: if either vehicle misses the deadline, both keep the previous pair.
            late = any(missed.values())
            record |= {"modes": {n: plans[n].mode.value for n in VEHICLES},
                       "candidates": {n: [candidate_record(c) for c in plans[n].candidates] for n in VEHICLES},
                       "decision": decision_record(decision),
                       "compute_time": compute, "deadline_missed": missed, "kept_previous": False}
            if late:
                if covers_next_period(timed, t_m, P):
                    # Team Step-5 a: the kept trajectory keeps its own t0.
                    record["kept_previous"] = True
                else:
                    # Team 3-a: no previous trajectory, or its horizon has run out.
                    enter_fallback, fallback_cause = True, "deadline"
            elif decision.fallback:
                enter_fallback, fallback_cause = True, "no_feasible_pair"
            else:
                by_label = {n: {c.label: c for c in plans[n].candidates} for n in VEHICLES}
                timed = {n: TimedTrajectory(t_m, by_label[n][label].trajectory)
                         for n, label in zip(VEHICLES, decision.pair)}
            if enter_fallback:
                # Team Q8, 4-b: lane centre at Fallback entry, kept until the end of the run.
                fallback_centre = {n: scene.lane_center(current_lane(states[n].p_y, scene)) for n in VEHICLES}
                fallback_time = t_m
                record["fallback"] = True
        if fallback_centre is not None:
            # Team Q9: the Fallback reference is rebuilt from the measured state every cycle.
            timed = {n: TimedTrajectory(t_m, fallback_trajectory(
                states[n].p_x, states[n].v_x, fallback_centre[n], P))
                for n in VEHICLES}
        cycles.append(record)
        cycle_candidates.append({n: plans[n].candidates for n in VEHICLES} if "candidates" in record
                                else {n: () for n in VEHICLES})
        planned.append(tracked_positions(timed))
        for i in range(steps_per_cycle):
            world = advance(world, t_m + i * scene.dt_sim, m * steps_per_cycle + i + 1, timed, config, log)
    return SimulationResult(config, seed, initial, log, cycles, fallback_time,
                            wallclock.perf_counter() - started, np.asarray(planned, dtype=float),
                            candidate_paths(cycle_candidates, P.N + 1), fallback_cause)


def run_independent(config: Config, seed: int | None, started: float, clock) -> SimulationResult:
    """Team extension, not in docs/ (communication.enabled = false; notes/decisions_log.md):
    the loop of simulation.tex without V2V exchange and without joint selection.

    Every cycle each vehicle plans from its measured state, with the other vehicle seen as a
    non-communicating vehicle (Planners.plan ``peer``), and selects its own candidate
    (select_own). Fallback Mode and the deadline rule apply per vehicle: a vehicle with no
    feasible candidate, or late with no previous trajectory left, brakes on the lane centre
    it had at entry until the end of the run, while the other keeps planning. OAP-OAP needs
    no joint rule here. A selection takes effect at t_m.
    """
    scene, P = config.scene, config.planner
    planners = Planners(config)
    steps_per_cycle = round(P.h / scene.dt_sim)
    n_cycles = round(scene.T_sim / P.h)
    world = initial_state(scene)
    initial = world
    log = StepLog()
    log.record_state(world, config)
    cycles, planned, cycle_candidates = [], [], []
    active: dict[str, TimedTrajectory] = {}
    timed: dict[str, TimedTrajectory] = {}        # the last selected trajectory of each vehicle
    centre: dict[str, float] = {}                 # lane centre at Fallback entry (team Q8)
    fallback_times = {n: None for n in VEHICLES}
    fallback_causes = {n: None for n in VEHICLES}
    for m in range(n_cycles):
        t_m = m * P.h
        plans, decisions, compute, missed, kept = {}, {}, {}, {}, {}
        for name in VEHICLES:
            state = getattr(world, name)
            if name not in centre:
                begin = clock()
                mode, cands = planners.plan(name, state, world.obstacles,
                                            peer=getattr(world, other_vehicle(name)))
                plans[name] = VehiclePlan(name, mode, state.p_x, getattr(scene, f"L_{name}"),
                                          getattr(scene, f"W_{name}"), tuple(cands))
                decisions[name] = select_own(plans[name], config.selection)
                compute[name] = clock() - begin
                missed[name] = compute[name] > P.time_budget
                cause = None
                if missed[name]:
                    # As team 2-a and 3-a, for this vehicle alone: keep its previous trajectory
                    # while it covers the next period, otherwise Fallback.
                    kept[name] = name in timed and covers_next_period({name: timed[name]}, t_m, P)
                    cause = None if kept[name] else "deadline"
                elif decisions[name].fallback:
                    cause = "no_feasible_candidate"
                else:
                    chosen = next(c for c in cands if c.label == decisions[name].label)
                    timed[name] = active[name] = TimedTrajectory(t_m, chosen.trajectory)
                if cause is not None:
                    centre[name] = scene.lane_center(current_lane(state.p_y, scene))
                    fallback_times[name], fallback_causes[name] = t_m, cause
            if name in centre:
                # Team Q9: the Fallback reference is rebuilt from the measured state every cycle.
                active[name] = TimedTrajectory(t_m, fallback_trajectory(
                    state.p_x, state.v_x, centre[name], P))
        in_fallback = {n: n in centre for n in VEHICLES}
        record = {"cycle": m, "t": t_m, "fallback": any(in_fallback.values()),
                  "fallback_vehicles": in_fallback}
        if plans:
            record |= {"modes": {n: plans[n].mode.value for n in plans},
                       "candidates": {n: [candidate_record(c) for c in plans[n].candidates]
                                      if n in plans else [] for n in VEHICLES},
                       "decision": own_decision_record(decisions),
                       "compute_time": {n: compute.get(n, 0.0) for n in VEHICLES},
                       "deadline_missed": {n: missed.get(n, False) for n in VEHICLES},
                       "kept_previous": any(kept.values()),
                       "kept_previous_vehicles": {n: kept.get(n, False) for n in VEHICLES}}
        cycles.append(record)
        cycle_candidates.append({n: plans[n].candidates if n in plans else () for n in VEHICLES})
        planned.append(tracked_positions(active))
        for i in range(steps_per_cycle):
            world = advance(world, t_m + i * scene.dt_sim, m * steps_per_cycle + i + 1, active, config, log)
    entered = [n for n in VEHICLES if fallback_times[n] is not None]
    first = min(entered, key=lambda n: fallback_times[n], default=None)
    return SimulationResult(
        config, seed, initial, log, cycles, None if first is None else fallback_times[first],
        wallclock.perf_counter() - started, np.asarray(planned, dtype=float),
        candidate_paths(cycle_candidates, P.N + 1), None if first is None else fallback_causes[first],
        fallback_times, fallback_causes)


def summary(result: SimulationResult) -> dict:
    arrays = result.steps.arrays()
    t = arrays["t"]

    def first(mask):
        hits = np.flatnonzero(mask)
        return None if hits.size == 0 else float(t[hits[0]])

    # A decision that missed the deadline is not executed, so it is not counted as selected.
    planned_cycles = [c for c in result.cycles if "decision" in c]
    on_time = [c for c in planned_cycles if not any(c["deadline_missed"].values())]
    if result.config.communication.enabled:
        pairs = [tuple(c["decision"]["pair"]) for c in on_time if c["decision"]["pair"] is not None]
    else:
        # Without communication each label counts only if that vehicle applied it ("-" if not).
        pairs = [tuple("-" if label is None or c["deadline_missed"][n] else label
                       for n, label in zip(VEHICLES, c["decision"]["pair"])) for c in planned_cycles]
        pairs = [pair for pair in pairs if set(pair) != {"-"}]
    counts: dict[str, int] = {}
    for pair in pairs:
        counts[",".join(pair)] = counts.get(",".join(pair), 0) + 1
    return {
        "first_contact": {"-".join(pair): first(arrays["contact"][:, i]) for i, pair in enumerate(
            contact_pairs(len(result.config.scene.extra_obstacles)))},
        "first_road_departure": {name: first(arrays["road_departure"][:, i])
                                 for i, name in enumerate(VEHICLES)},
        "fallback_time": result.fallback_time,
        "fallback_cause": result.fallback_cause,
        # Per vehicle; the same for both with communication, where they enter together.
        "fallback_time_by_vehicle": result.fallback_times or dict.fromkeys(VEHICLES, result.fallback_time),
        "fallback_cause_by_vehicle": result.fallback_causes or dict.fromkeys(VEHICLES, result.fallback_cause),
        "selected_pair_counts": counts,
        "deadline_missed_cycles": {
            **{n: sum(1 for c in planned_cycles if c["deadline_missed"][n]) for n in VEHICLES},
            "any": len(planned_cycles) - len(on_time)},
        "kept_previous_cycles": sum(1 for c in planned_cycles if c["kept_previous"]),
        "max_compute_time_s": {n: max((c["compute_time"][n] for c in planned_cycles), default=None)
                               for n in VEHICLES},
        "tie_broken_cycles": sum(1 for c in result.cycles if c.get("decision", {}).get("tie_broken")),
        "accepted_inaccurate_candidates": sum(
            1 for c in result.cycles for cands in c.get("candidates", {}).values() for x in cands
            if x["feasible"] and x["status"] == "optimal_inaccurate"),
        "cycles": len(result.cycles),
        "wall_time_s": result.wall_time,
    }


def save_outputs(result: SimulationResult, out: Path) -> None:
    """metrics.json, steps.npz, cycles.json in a new or empty directory."""
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"{out} is not empty; use a new output directory")
    out.mkdir(parents=True, exist_ok=True)
    metrics = {"config": result.config.to_dict(), "randomization_seed": result.seed,
               "initial_state": asdict(result.initial), "summary": summary(result)}
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2))
    (out / "cycles.json").write_text(json.dumps(result.cycles, indent=1))
    np.savez_compressed(out / "steps.npz", **result.steps.arrays(), planned=result.planned,
                        candidates=result.candidates)

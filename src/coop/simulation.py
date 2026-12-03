"""Closed-loop simulation (simulation.tex): measure, mode, plan, select, track.

Every planning period h the vehicles plan from the selected initial state (step 3), select a pair
(or enter Fallback), and the controller tracks the selected trajectories for
h / dt_sim simulation steps. Contact and road departure are recorded only.
"""
from __future__ import annotations

import json
import time as wallclock
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .config import Config
from .control import TimedTrajectory, control
from .cooperation import Decision, VehiclePlan, fallback_trajectory, select_pair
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


def astuple_state(state: VehicleState) -> tuple:
    return (state.p_x, state.p_y, state.psi, state.v)


def leading_obstacle(vehicle: VehicleState, obstacles, config: Config) -> ObstacleState:
    """Team Q10: the nearest non-communicating vehicle ahead in the current lane."""
    ahead = [o for o in obstacles if is_ahead(vehicle, o, config.scene)]
    return min(ahead, key=lambda o: o.p_x - vehicle.p_x)


STATE_KEYS = ("p_x", "v_x", "p_y", "v_y")


def select_initial_state(measured: VehicleState, previous: TimedTrajectory | None, t_m: float,
                         P) -> tuple[dict[str, float], dict[str, str]]:
    """simulation.tex step 3 (and the planner documents, Sec. 2): for each q in (p_x, v_x, p_y, v_y)
    use the previous plan's value if |measured - previous| <= delta_q, otherwise the measurement.

    The previous plan is the trajectory tracked over the last period, newly selected or kept
    (FCP and LK trajectories included, team 2026-12-03). Its value is taken at the current time,
    k = (t_m - t0) / h: k = 1 after a new selection, k > 1 after a kept trajectory (team). There
    is none in the first cycle or when the current time is outside its horizon.
    Returns (values, source per q: "previous" or "measured"); clipping is left to the planners.
    """
    measured_values = {"p_x": measured.p_x, "v_x": measured.v_x, "p_y": measured.p_y, "v_y": measured.v_y}
    k = None if previous is None else round((t_m - previous.t0) / P.h)
    if k is None or not 1 <= k <= P.N:
        return measured_values, dict.fromkeys(STATE_KEYS, "measured")
    T = previous.trajectory
    planned = {"p_x": T.p_x[k], "v_x": T.v_x[k], "p_y": T.p_y[k], "v_y": T.v_y[k]}
    values, source = {}, {}
    for q in STATE_KEYS:
        use_previous = abs(measured_values[q] - planned[q]) <= getattr(P, f"delta_{q}")
        values[q] = float(planned[q] if use_previous else measured_values[q])
        source[q] = "previous" if use_previous else "measured"
    return values, source


class Planners:
    def __init__(self, config: Config):
        self.config = config
        self.fcp = FcpPlanner(config)
        self.lc = LaneChangePlanner(config)
        self.lk = LaneKeepingPlanner(config)

    def plan(self, name: str, state: VehicleState, obstacles,
             initial: dict[str, float] | None = None) -> tuple[Mode, list[Candidate]]:
        """Step 3 of simulation.tex: every candidate starts from ``initial`` (select_initial_state;
        the measured centre position and velocity if omitted). Mode, current lane and the
        leading obstacle come from the measured ``state`` (steps 1-2, team 2026-12-03)."""
        scene = self.config.scene
        if initial is None:
            initial = {"p_x": state.p_x, "v_x": state.v_x, "p_y": state.p_y, "v_y": state.v_y}
        p_x0, v_x0, p_y0, v_y0 = (initial[q] for q in STATE_KEYS)
        p_cen = scene.lane_center(current_lane(state.p_y, scene))
        p_des = scene.lane_center(getattr(scene, f"preferred_lane_{name}"))
        mode = planning_mode(state, obstacles, scene)
        if mode is Mode.FCP:
            return mode, self.fcp.plan(p_x0, v_x0, p_cen, p_des)
        length = getattr(scene, f"L_{name}")
        # Team Q11: every non-communicating vehicle; the LC planner keeps those in the
        # current and target lanes (ocp_lane_change.tex Sec. 1).
        others = [Obstacle(o.p_x, o.p_y, o.v_x, scene.L_S) for o in obstacles]
        lead = leading_obstacle(state, obstacles, self.config)
        keep = self.lk.plan(p_x0, v_x0, p_cen, p_des, Obstacle(lead.p_x, lead.p_y, lead.v_x, scene.L_S))
        return mode, [*self.lc.plan(p_x0, v_x0, p_y0, v_y0, p_des, length, others,
                                    lane_p_y=state.p_y), keep]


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
    planners = Planners(config)
    P, ctrl = config.planner, config.controller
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
            plans, plan_time, start = {}, {}, {}
            for name in VEHICLES:
                begin = clock()
                start[name] = select_initial_state(states[name], None if timed is None else timed[name],
                                                     t_m, P)
                mode, cands = planners.plan(name, states[name], world.obstacles, start[name][0])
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
                       "initial_state": {n: {"value": start[n][0], "source": start[n][1]}
                                         for n in VEHICLES},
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
        planned.append([np.column_stack((timed[n].trajectory.p_x, timed[n].trajectory.p_y)) for n in VEHICLES])
        for i in range(steps_per_cycle):
            t = t_m + i * scene.dt_sim
            raw, clipped, nxt = [], [], {}
            for n in VEHICLES:
                state = getattr(world, n)
                command = control(state, t, timed[n], ctrl, config.vehicle)
                a, delta = command.u
                raw.append((command.a, command.delta))
                clipped.append((float(a), float(delta)))
                nxt[n] = step_vehicle(state, float(a), float(delta), scene.dt_sim, scene.v_max, config.vehicle)
            world = WorldState(round((m * steps_per_cycle + i + 1) * scene.dt_sim, 12), nxt["E"], nxt["O"],
                               step_obstacle(world.S, scene.dt_sim),
                               tuple(step_obstacle(o, scene.dt_sim) for o in world.extras))
            log.command_raw.append(raw)
            log.command_clipped.append(clipped)
            log.record_state(world, config)
    return SimulationResult(config, seed, initial, log, cycles, fallback_time,
                            wallclock.perf_counter() - started, np.asarray(planned, dtype=float),
                            candidate_paths(cycle_candidates, P.N + 1), fallback_cause)


def summary(result: SimulationResult) -> dict:
    arrays = result.steps.arrays()
    t = arrays["t"]

    def first(mask):
        hits = np.flatnonzero(mask)
        return None if hits.size == 0 else float(t[hits[0]])

    # A decision that missed the deadline is not executed, so it is not counted as selected.
    planned_cycles = [c for c in result.cycles if "decision" in c]
    on_time = [c for c in planned_cycles if not any(c["deadline_missed"].values())]
    pairs = [tuple(c["decision"]["pair"]) for c in on_time if c["decision"]["pair"] is not None]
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

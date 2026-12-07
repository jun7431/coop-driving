"""Closed-loop simulation (simulation.tex Sec. 1): measure, decide, plan, select, track.

Every planning period h each vehicle decides how to proceed (step 2): plan cooperatively
(cooperative_decision_making.tex), continue its local joint record without replanning, or plan
independently (non_communicating_decision_making.tex). The controller then tracks the reference
of each vehicle for h / dt_sim simulation steps. Contact and road departure are recorded only.

Communication (simulation.tex Sec. 1; communication.on_time, communication.off_time): see
communicating, joint_validity and plan_alone.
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
from .planners.lateral import lateral_profile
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
    obstacle_names,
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
    wall_time: float           # real seconds the run took; recorded only
    planned: np.ndarray        # (cycles, vehicle E/O, k = 0..N, (p_x, p_y)) tracked in each cycle
    candidates: np.ndarray     # (cycles, vehicle E/O, candidate slot, k = 0..N, (p_x, p_y)); NaN if
                               # the slot is unused, infeasible or the cycle is in Fallback. Slot order
                               # follows cycles.json "candidates".
    fallback_cause: str | None = None  # of the first vehicle to enter, as fallback_time
    # {vehicle: time or None} and {vehicle: cause or None}. Both vehicles enter together in a
    # cycle with communication ("no_feasible_pair" or "deadline"); otherwise each enters on
    # its own (team extension: "no_feasible_candidate" or "deadline").
    fallback_times: dict | None = None
    fallback_causes: dict | None = None


def astuple_state(state: VehicleState) -> tuple:
    return (state.p_x, state.p_y, state.psi, state.v)


def other_vehicle(name: str) -> str:
    return VEHICLES[1 - VEHICLES.index(name)]


def leading_obstacle(vehicle: VehicleState, obstacles, config: Config) -> ObstacleState:
    """Team Q10: the nearest non-communicating vehicle ahead in the current lane."""
    ahead = [o for o in obstacles if is_ahead(vehicle, o, config.scene, config.planner.delta_lane)]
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
    if k is None or not 0 <= k <= P.N:
        return measured_values, dict.fromkeys(STATE_KEYS, "measured")
    T = previous.trajectory
    planned = {"p_x": T.p_x[k], "v_x": T.v_x[k], "p_y": T.p_y[k], "v_y": T.v_y[k]}
    values, source = {}, {}
    for q in STATE_KEYS:
        use_previous = abs(measured_values[q] - planned[q]) <= getattr(P, f"delta_{q}")
        values[q] = float(planned[q] if use_previous else measured_values[q])
        source[q] = "previous" if use_previous else "measured"
    return values, source


# non_communicating_decision_making.tex Sec. 2: stored state components of E, O and of every
# non-communicating vehicle (S and the extra obstacles, team 2026-12-04).
VEHICLE_KEYS = STATE_KEYS
OBSTACLE_KEYS = ("p_x", "v_x", "p_y")


@dataclass(frozen=True)
class JointRecord:
    """non_communicating_decision_making.tex Sec. 2: a vehicle's local copy of the joint trajectory
    selected cooperatively in cycle ``m0``. ``states[v][q]`` holds q_{v,k}^{*,(m0)}, k = 0..N, for
    v in E, O and every non-communicating vehicle; ``modes`` (FCP/OAP of E and O at m0) is kept
    for the log and figures only."""
    m0: int
    pair: tuple[str, str]
    feasible: bool                 # F_{i*j*}^{(m0)}
    states: dict
    modes: dict


def joint_record(m0: int, plans: dict, pair, feasible_pairs, world: WorldState, P) -> JointRecord:
    """Sec. 2: the selected pair's state trajectories and the obstacles predicted from their
    states measured at t_m0 with constant v_x and fixed p_y."""
    states = {}
    for name, label in zip(VEHICLES, pair):
        T = next(c for c in plans[name].candidates if c.label == label).trajectory
        states[name] = {q: np.array(getattr(T, q), dtype=float) for q in VEHICLE_KEYS}
    k = np.arange(P.N + 1)
    for name, o in zip(obstacle_names(len(world.extras)), world.obstacles):
        states[name] = {"p_x": o.p_x + o.v_x * P.h * k, "v_x": np.full(P.N + 1, o.v_x),
                        "p_y": np.full(P.N + 1, o.p_y)}
    return JointRecord(m0, tuple(pair), list(pair) in [list(f) for f in feasible_pairs], states,
                       {n: plans[n].mode.value for n in VEHICLES})


def measured_components(world: WorldState) -> dict[str, dict[str, float]]:
    values = {n: {q: getattr(getattr(world, n), q) for q in VEHICLE_KEYS} for n in VEHICLES}
    for name, o in zip(obstacle_names(len(world.extras)), world.obstacles):
        values[name] = {q: getattr(o, q) for q in OBSTACLE_KEYS}
    return values


def joint_validity(record: JointRecord, m: int, world: WorldState, P) -> tuple[bool, int, str | None]:
    """non_communicating_decision_making.tex Sec. 3: F = 1, 0 <= k < N with k = m - m0, and
    |measured - stored| <= delta_q for every stored component. The index is checked before the
    stored states are read. Returns (valid, k, reason): reason is None if valid, otherwise
    "infeasible_pair", "horizon" or "<vehicle>.<component>" of the first violation found."""
    k = m - record.m0
    if not record.feasible:
        return False, k, "infeasible_pair"
    if not 0 <= k < P.N:
        return False, k, "horizon"
    measured = measured_components(world)
    for name, components in record.states.items():
        for q, stored in components.items():
            if abs(measured[name][q] - stored[k]) > getattr(P, f"delta_{q}"):
                return False, k, f"{name}.{q}"
    return True, k, None


class Planners:
    def __init__(self, config: Config):
        self.config = config
        self.fcp = FcpPlanner(config)
        self.lc = LaneChangePlanner(config)
        self.lk = LaneKeepingPlanner(config)

    def plan(self, name: str, state: VehicleState, obstacles,
             initial: dict[str, float] | None = None,
             peer: VehicleState | None = None) -> tuple[Mode, list[Candidate]]:
        """Step 3 of simulation.tex: every candidate starts from ``initial`` (select_initial_state;
        the measured centre position and velocity if omitted). Mode, current lane and the
        leading obstacle come from the measured ``state`` (steps 1-2, team 2026-12-03).

        ``peer`` (team extension: a cycle without communication) is the measured state of
        the other vehicle, treated like a non-communicating vehicle: constant measured v_x,
        staying in its current lane, with its own length."""
        scene = self.config.scene
        lengths = {id(o): scene.L_S for o in obstacles}
        if peer is not None:
            seen = ObstacleState(peer.p_x, peer.p_y, peer.v_x)
            lengths[id(seen)] = getattr(scene, f"L_{other_vehicle(name)}")
            obstacles = (*obstacles, seen)
        if initial is None:
            initial = {"p_x": state.p_x, "v_x": state.v_x, "p_y": state.p_y, "v_y": state.v_y}
        p_x0, v_x0, p_y0, v_y0 = (initial[q] for q in STATE_KEYS)
        p_cen = scene.lane_center(current_lane(state.p_y, scene))
        p_des = scene.lane_center(getattr(scene, f"preferred_lane_{name}"))
        mode = planning_mode(state, obstacles, scene, self.config.planner.delta_lane)
        # simulation.tex Sec. 1 step 3: one common lateral profile for FCP/LK per planning vehicle.
        lateral = lateral_profile(p_y0, v_y0, p_cen, getattr(scene, f"W_{name}"), scene,
                                  self.config.planner, self.config.solver.constraint_tol)
        if mode is Mode.FCP:
            return mode, self.fcp.plan(p_x0, v_x0, p_cen, p_des, lateral)
        length = getattr(scene, f"L_{name}")
        # Team Q11: every non-communicating vehicle; the LC planner keeps those in the
        # current and target lanes (ocp_lane_change.tex Sec. 1).
        others = [Obstacle(o.p_x, o.p_y, o.v_x, lengths[id(o)]) for o in obstacles]
        lead = leading_obstacle(state, obstacles, self.config)
        keep = self.lk.plan(p_x0, v_x0, p_cen, p_des,
                            Obstacle(lead.p_x, lead.p_y, lead.v_x, lengths[id(lead)]), lateral)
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


def covers_next_period(timed: dict[str, TimedTrajectory], names, t_m: float, P) -> bool:
    """Team 3-a: the kept trajectory of every vehicle in ``names`` must still define the
    reference over [t_m, t_m + h] (controller.tex: t0 <= t <= t0 + N h). Compared in whole
    planning periods."""
    return all(n in timed and round((t_m - timed[n].t0) / P.h) + 1 <= P.N for n in names)


def communicating(m: int, config: Config) -> bool:
    """simulation.tex Sec. 1, Communication: whether the vehicles communicate in planning cycle m.
    From cycle 0, communication.on_time with V2V, then off_time without, repeated."""
    h = config.planner.h
    n_on, n_off = round(config.communication.on_time / h), round(config.communication.off_time / h)
    return m % (n_on + n_off) < n_on


def vehicle_plan(name: str, mode: Mode, state: VehicleState, cands, scene) -> VehiclePlan:
    return VehiclePlan(name, mode, state.p_x, getattr(scene, f"L_{name}"),
                       getattr(scene, f"W_{name}"), tuple(cands))


def plan_jointly(planners: Planners, states: dict, obstacles, timed: dict, t_m: float,
                 config: Config, clock) -> tuple[dict, dict, dict]:
    """A cycle with communication (steps 2-4 of simulation.tex): both vehicles plan, exchange
    their candidates and select a pair.

    Returns the plans, the cycle record fields and {vehicle: cause} for the vehicles that
    enter Fallback Mode; a pair selected on time replaces the trajectories in ``timed``."""
    P = config.planner
    plans, plan_time, start = {}, {}, {}
    for name in VEHICLES:
        begin = clock()
        start[name] = select_initial_state(states[name], timed.get(name), t_m, P)
        mode, cands = planners.plan(name, states[name], obstacles, initial=start[name][0])
        plan_time[name] = clock() - begin
        plans[name] = vehicle_plan(name, mode, states[name], cands, config.scene)
    begin = clock()
    decision = select_pair(plans["E"], plans["O"], config.selection)
    select_time = clock() - begin
    # Team 5-a: each vehicle's own planning time plus the joint selection time.
    compute = {n: plan_time[n] + select_time for n in VEHICLES}
    missed = {n: compute[n] > P.time_budget for n in VEHICLES}
    kept, cause = False, None
    if any(missed.values()):
        # Team 2-a: if either vehicle misses the deadline, both keep their previous
        # trajectories, each with its own t0 (team Step-5 a). These are the previous pair, or
        # what each vehicle selected for itself if the last cycle had no communication (team).
        # Team 3-a: Fallback if a vehicle has none, or its horizon has run out.
        kept = covers_next_period(timed, VEHICLES, t_m, P)
        cause = None if kept else "deadline"
    elif decision.fallback:
        cause = "no_feasible_pair"
    else:
        for name, label in zip(VEHICLES, decision.pair):
            chosen = next(c for c in plans[name].candidates if c.label == label)
            timed[name] = TimedTrajectory(t_m, chosen.trajectory)
    fields = {"initial_state": {n: {"value": start[n][0], "source": start[n][1]} for n in VEHICLES},
              "decision": decision_record(decision), "compute_time": compute,
              "deadline_missed": missed, "kept_previous": kept,
              "kept_previous_vehicles": dict.fromkeys(VEHICLES, kept)}
    return plans, fields, {} if cause is None else dict.fromkeys(VEHICLES, cause)


def plan_alone(planners: Planners, names, states: dict, obstacles, timed: dict, t_m: float,
               config: Config, clock) -> tuple[dict, dict, dict]:
    """simulation.tex Sec. 1 (details: notes/decisions_log.md): a cycle without communication,
    or one in which the other vehicle is in Fallback Mode. No V2V exchange, no joint selection.

    Each vehicle in ``names`` plans from its selected initial state (select_initial_state, with
    its own last selected trajectory; team 2026-12-03), with the other vehicle seen as a
    non-communicating vehicle (Planners.plan ``peer``), and selects its own candidate
    (select_own). Fallback Mode and the deadline rule apply per vehicle: a vehicle with no
    feasible candidate, or late with no previous trajectory left, enters Fallback alone.
    OAP-OAP needs no joint rule here. Returns as plan_jointly."""
    P = config.planner
    plans, decisions, compute, missed, kept, entering, start = {}, {}, {}, {}, {}, {}, {}
    for name in names:
        begin = clock()
        start[name] = select_initial_state(states[name], timed.get(name), t_m, P)
        mode, cands = planners.plan(name, states[name], obstacles, initial=start[name][0],
                                    peer=states[other_vehicle(name)])
        plans[name] = vehicle_plan(name, mode, states[name], cands, config.scene)
        decisions[name] = select_own(plans[name], config.selection)
        compute[name] = clock() - begin
        missed[name] = compute[name] > P.time_budget
        if missed[name]:
            # As team 2-a and 3-a, for this vehicle alone: keep its previous trajectory
            # while it covers the next period, otherwise Fallback.
            kept[name] = covers_next_period(timed, (name,), t_m, P)
            if not kept[name]:
                entering[name] = "deadline"
        elif decisions[name].fallback:
            entering[name] = "no_feasible_candidate"
        else:
            chosen = next(c for c in cands if c.label == decisions[name].label)
            timed[name] = TimedTrajectory(t_m, chosen.trajectory)
    fields = {"initial_state": {n: {"value": start[n][0], "source": start[n][1]} for n in start},
              "decision": own_decision_record(decisions),
              "compute_time": {n: compute.get(n, 0.0) for n in VEHICLES},
              "deadline_missed": {n: missed.get(n, False) for n in VEHICLES},
              "kept_previous": any(kept.values()),
              "kept_previous_vehicles": {n: kept.get(n, False) for n in VEHICLES}}
    return plans, fields, entering


def instant() -> float:
    """Default clock of run_simulation: simulated time in which planning and selection take
    no time (team, 2026-12-03). A run then does not depend on the machine or its load."""
    return 0.0


def run_simulation(config: Config, clock=instant) -> SimulationResult:
    """``clock`` returns seconds; each vehicle's planning and selection time is read from it
    and compared against planner.time_budget (system_overview.tex, Execution and replanning).
    With the default clock that time is zero, so the deadline is met in every cycle; a caller
    that wants planning to take time passes its own clock (tests/test_time_budget.py).

    simulation.tex Sec. 1, step 2 (Decide), per vehicle not in Fallback Mode:
    - with communication and both vehicles active: plan cooperatively (plan_jointly); a pair
      selected on time overwrites each vehicle's local joint record;
    - with communication and the partner in Fallback Mode: plan independently (plan_alone);
    - without communication: continue the local joint record if it is valid (joint_validity),
      tracking it with its own t0 = t_m0 and no planning; otherwise plan independently.
      With planner.continuation = false (comparison runs, team 2026-12-07) the record is never
      checked or continued: every vehicle plans independently in every cycle without
      communication.
    Independent planning, failed validity and entry into Fallback clear the local joint record
    but not the individual reference ``timed`` (initial-state selection, step 3). A vehicle in
    Fallback stays in it until the end of the run."""
    started = wallclock.perf_counter()
    scene, seed = sample_scene(config)
    config = type(config)(**{**{f: getattr(config, f) for f in config.__dataclass_fields__}, "scene": scene})
    planners = Planners(config)
    P = config.planner
    steps_per_cycle = round(P.h / scene.dt_sim)
    n_cycles = round(scene.T_sim / P.h)
    world = initial_state(scene)
    initial = world
    log = StepLog()
    log.record_state(world, config)
    cycles, planned, cycle_candidates = [], [], []
    timed: dict[str, TimedTrajectory] = {}        # the last selected trajectory of each vehicle
    records: dict[str, JointRecord | None] = dict.fromkeys(VEHICLES)   # local joint records
    active: dict[str, TimedTrajectory] = {}       # the trajectory each vehicle tracks
    centre: dict[str, float] = {}                 # lane centre at Fallback entry (team Q8)
    fallback_times = dict.fromkeys(VEHICLES)
    fallback_causes = dict.fromkeys(VEHICLES)
    for m in range(n_cycles):
        t_m = m * P.h
        states = {n: getattr(world, n) for n in VEHICLES}
        comm = communicating(m, config)
        planning = [n for n in VEHICLES if n not in centre]
        plans, fields, entering = {}, {}, {}
        decision_mode = {n: "fallback" for n in centre}
        validity, continuation = {}, {}
        if comm and len(planning) == len(VEHICLES):
            plans, fields, entering = plan_jointly(planners, states, world.obstacles, timed, t_m,
                                                   config, clock)
            decision_mode |= dict.fromkeys(VEHICLES, "cooperative")
            if not fields["kept_previous"] and not entering:
                # cooperative_decision_making.tex Sec. 3: each vehicle stores its own copy.
                pair, feasible = fields["decision"]["pair"], fields["decision"]["F"]
                for name in VEHICLES:
                    records[name] = joint_record(m, plans, pair, feasible, world, P)
        else:
            alone = []
            for name in planning:
                stored = records[name]
                if not comm and stored is not None and P.continuation:
                    valid, k, reason = joint_validity(stored, m, world, P)
                    validity[name] = {"valid": valid, "k": k, "reason": reason}
                    if valid:
                        # Sec. 4: the individual reference is the stored joint trajectory.
                        assert round(timed[name].t0 / P.h) == stored.m0
                        continuation[name] = {"m0": stored.m0, "k": k, "pair": list(stored.pair),
                                              "mode": stored.modes[name]}
                        decision_mode[name] = "continuation"
                        continue
                alone.append(name)
            for name in alone:
                records[name] = None
                decision_mode[name] = "independent"
            if alone:
                plans, fields, entering = plan_alone(planners, alone, states, world.obstacles, timed,
                                                     t_m, config, clock)
        for name in entering:
            records[name] = None
        for name, cause in entering.items():
            # Team Q8, 4-b: lane centre at Fallback entry, kept until the end of the run.
            centre[name] = scene.lane_center(current_lane(states[name].p_y, scene))
            fallback_times[name], fallback_causes[name] = t_m, cause
        for name in VEHICLES:
            # Team Q9: the Fallback reference is rebuilt from the measured state every cycle.
            active[name] = (TimedTrajectory(t_m, fallback_trajectory(
                states[name].p_x, states[name].v_x, centre[name], P))
                if name in centre else timed[name])
        in_fallback = {n: n in centre for n in VEHICLES}
        record = {"cycle": m, "t": t_m, "communication": comm,
                  "fallback": any(in_fallback.values()), "fallback_vehicles": in_fallback,
                  "decision_mode": decision_mode, "validity": validity,
                  "continuation": continuation}
        if plans:
            record |= {"modes": {n: plans[n].mode.value for n in plans},
                       "candidates": {n: [candidate_record(c) for c in plans[n].candidates]
                                      if n in plans else [] for n in VEHICLES},
                       **fields}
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


def applied_labels(cycle: dict) -> tuple | None:
    """Labels (E, O) selected and applied in a planned cycle, None if neither vehicle applied
    one. A decision that missed the deadline is not executed, so it is not counted."""
    decision, missed = cycle["decision"], cycle["deadline_missed"]
    if "own" not in decision:
        return None if any(missed.values()) or decision["pair"] is None else tuple(decision["pair"])
    # Each vehicle selected for itself: its label counts only if it applied it ("-" if not).
    pair = tuple("-" if label is None or missed[n] else label
                 for n, label in zip(VEHICLES, decision["pair"]))
    return None if set(pair) == {"-"} else pair


def summary(result: SimulationResult) -> dict:
    arrays = result.steps.arrays()
    t = arrays["t"]

    def first(mask):
        hits = np.flatnonzero(mask)
        return None if hits.size == 0 else float(t[hits[0]])

    planned_cycles = [c for c in result.cycles if "decision" in c]
    on_time = [c for c in planned_cycles if not any(c["deadline_missed"].values())]
    pairs = [pair for pair in map(applied_labels, planned_cycles) if pair is not None]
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
        "fallback_time_by_vehicle": result.fallback_times,
        "fallback_cause_by_vehicle": result.fallback_causes,
        "selected_pair_counts": counts,
        "deadline_missed_cycles": {
            **{n: sum(1 for c in planned_cycles if c["deadline_missed"][n]) for n in VEHICLES},
            "any": len(planned_cycles) - len(on_time)},
        "kept_previous_cycles": sum(1 for c in planned_cycles if c["kept_previous"]),
        "continuation_cycles": sum(1 for c in result.cycles if c["continuation"]),
        "max_compute_time_s": {n: max((c["compute_time"][n] for c in planned_cycles), default=None)
                               for n in VEHICLES},
        "tie_broken_cycles": sum(1 for c in result.cycles if c.get("decision", {}).get("tie_broken")),
        "accepted_inaccurate_candidates": sum(
            1 for c in result.cycles for cands in c.get("candidates", {}).values() for x in cands
            if x["feasible"] and x["status"] == "optimal_inaccurate"),
        "cycles": len(result.cycles),
        "communication_cycles": sum(1 for c in result.cycles if c["communication"]),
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

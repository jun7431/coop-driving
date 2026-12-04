"""Closed loop with several non-communicating vehicles (scene.extra_obstacles).

Only properties stated in docs/ are asserted, on every scenario of the catalogue:
scenario.tex Sec. 1 and 3, simulation.tex Sec. 1-2, cooperative_decision_making.tex
Sec. 1-3, controller.tex Sec. 2 and 4, ocp_lane_keeping.tex Sec. 2 and
ocp_lane_change.tex Sec. 1, 3 and 4, with the team decisions Q5, Q10 and Q11 of
notes/decisions_log.md for the cases the documents leave open.

Team decision on the pass criteria: "no contact", "no Fallback" and the manoeuvre a
scenario is expected to show are reported, not asserted.
"""
import warnings
from dataclasses import dataclass

import numpy as np
import pytest

from coop.config import Config, load_config
from coop.cooperation import UnsupportedSelection
from coop.scene import (
    Dimensions,
    bodies_overlap,
    body_corners,
    contact_pairs,
    current_lane,
    dimensions,
    initial_state,
    obstacle_lanes,
    obstacle_names,
    planning_mode,
)
from coop.simulation import SimulationResult, run_simulation

# Catalogue: scenario id -> config overrides; keys that are not listed keep their defaults.
SCENARIOS = {
    "a1": ["scene.extra_obstacles=[{lane=3,D=60.0,v=0.0},{lane=3,D=110.0,v=0.0},{lane=3,D=160.0,v=0.0}]"],
    "a2": ["scene.D_O=0.0", "scene.v0_O=30.0", "scene.D_obs=200.0",
           "scene.extra_obstacles=[{lane=3,D=20.0,v=30.0},{lane=3,D=-10.0,v=30.0},"
           "{lane=3,D=-40.0,v=30.0},{lane=3,D=-70.0,v=30.0}]"],
    "a3": ["scene.D_O=-20.0", "scene.v0_O=25.0", "scene.D_obs=150.0",
           "scene.extra_obstacles=[{lane=3,D=50.0,v=0.0}]"],
    "a4": ["scene.D_O=0.0", "scene.v0_O=30.0", "scene.D_obs=200.0",
           "scene.extra_obstacles=[{lane=3,D=70.0,v=25.0},{lane=3,D=120.0,v=25.0}]"],
    "a5": ["scene.D_O=-20.0", "scene.v0_O=25.0", "scene.D_obs=250.0",
           "scene.extra_obstacles=[{lane=3,D=-25.0,v=38.0},{lane=3,D=-70.0,v=38.0}]"],
    "b1": ["scene.lane_S=1", "scene.D_obs=100.0",
           "scene.extra_obstacles=[{lane=1,D=135.0,v=0.0},{lane=3,D=-60.0,v=30.0},{lane=3,D=40.0,v=30.0}]"],
    "b2": ["scene.D_O=5.0", "scene.v0_O=30.0", "scene.lane_S=1", "scene.D_obs=150.0",
           "scene.extra_obstacles=[{lane=1,D=185.0,v=0.0},{lane=3,D=0.0,v=30.0}]"],
    "c1": ["scene.lane_E=3", "scene.lane_S=3", "scene.D_obs=150.0",
           "scene.extra_obstacles=[{lane=3,D=185.0,v=0.0},{lane=2,D=330.0,v=0.0}]"],
    "c2": ["scene.lane_E=1", "scene.lane_S=1", "scene.D_obs=150.0", "scene.lane_O=2",
           "scene.preferred_lane_O=2", "scene.D_O=30.0", "scene.v0_O=34.0",
           "scene.extra_obstacles=[{lane=1,D=190.0,v=0.0},{lane=3,D=20.0,v=28.0},{lane=3,D=70.0,v=28.0}]"],
    "c3": ["scene.lane_E=1", "scene.lane_S=1", "scene.D_obs=120.0", "scene.v_obs=20.0", "scene.lane_O=2",
           "scene.preferred_lane_O=2", "scene.D_O=0.0", "scene.v0_O=30.0",
           "scene.extra_obstacles=[{lane=1,D=160.0,v=20.0}]"],
}
# Scenarios driven in closed loop here, each for LOOP_OVERRIDES instead of the default T_sim.
LOOP_IDS = ("a1", "a3", "a4", "b2", "c1", "c2")
LOOP_OVERRIDES = ["scene.T_sim=10.0"]

VEHICLES = ("E", "O")
# cooperative_decision_making.tex Sec. 1: candidate sets I_v of the two planning modes.
MODE_LABELS = {"FCP": {"-3", "-2", "-1", "0", "+1", "+2", "+3"}, "OAP": {"L", "R", "K"}}
# ocp_lane_change.tex Sec. 1: sigma = +1 (Left), -1 (Right); lane 1 is the leftmost
# (scenario.tex Sec. 1), so the target lane is (current lane - sigma).
SIGMA = {"L": +1, "R": -1}
LANES = (1, 2, 3)
# Rounding accumulated by adding v_x dt once per simulation step; not a design value.
FLOAT_ATOL = 1e-9


@dataclass(frozen=True)
class Run:
    scenario: str
    result: SimulationResult
    arrays: dict

    @property
    def config(self) -> Config:
        return self.result.config

    @property
    def n_extra(self) -> int:
        return len(self.config.scene.extra_obstacles)

    def start(self, cycle: dict) -> int:
        """Step index of the state measured at the start of a planning cycle."""
        return cycle["cycle"] * round(self.config.planner.h / self.config.scene.dt_sim)

    def obstacles(self, step: int) -> np.ndarray:
        """Logged (p_x, p_y, v_x) of S and of every extra obstacle, in obstacle_names order."""
        return np.vstack((self.arrays["S"][step], self.arrays["S_extra"][step]))

    def path(self, cycle: dict, name: str, label: str) -> np.ndarray:
        """Logged (p_x, p_y), k = 0..N, of one candidate of a cycle."""
        slot = [c["label"] for c in cycle["candidates"][name]].index(label)
        return self.result.candidates[cycle["cycle"], VEHICLES.index(name), slot]


@pytest.fixture(scope="module", params=LOOP_IDS)
def run(request):
    config = load_config(SCENARIOS[request.param] + LOOP_OVERRIDES)
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)      # cvxpy "may be inaccurate"
            # The clock is frozen, so every compute time is 0 s: planner.time_budget is a
            # wall-clock deadline, and with the real clock a loaded machine could miss it,
            # keep the previous pair or enter Fallback, and make the run irreproducible.
            # tests/test_time_budget.py covers the deadline with injected delays.
            result = run_simulation(config, clock=lambda: 0.0)
    except UnsupportedSelection as error:
        # Team decision: OAP-OAP is not defined in docs/, so such a run is recorded as aborted.
        pytest.skip(f"{request.param}: run aborted, {error}")
    return Run(request.param, result, result.steps.arrays())


def planned(run: Run) -> list:
    """Cycles in which candidates were planned (none are planned in Fallback)."""
    return [c for c in run.result.cycles if "modes" in c]


def prediction(p_x0: float, v_x: float, config: Config) -> np.ndarray:
    """ocp_lane_keeping.tex Sec. 1 / ocp_lane_change.tex Sec. 3: p_x,k = p_x,0 + v_x k h."""
    return p_x0 + v_x * config.planner.h * np.arange(config.planner.N + 1)


def oap_cases(run: Run):
    """(cycle, vehicle, index and state at the cycle start) for each vehicle planning in OAP."""
    for cycle in planned(run):
        for name in VEHICLES:
            if cycle["modes"][name] == "OAP":
                step = run.start(cycle)
                yield cycle, name, step, run.arrays[name][step]


@pytest.mark.parametrize("scenario", sorted(SCENARIOS))
def test_catalogue_starts_with_at_most_one_vehicle_in_oap(scenario):
    """scenario.tex Sec. 3 (mode), cooperative_decision_making.tex Sec. 1: OAP-OAP is not supported."""
    config = load_config(SCENARIOS[scenario])
    scene = config.scene
    world = initial_state(scene)
    modes = [planning_mode(getattr(world, name), world.obstacles, scene, config.planner.delta_lane).value
             for name in VEHICLES]
    assert modes.count("OAP") <= 1


def test_log_has_every_obstacle_and_every_contact_pair(run):
    """simulation.tex Sec. 2 Log: every step holds the state of each obstacle and each contact check."""
    scene, a = run.config.scene, run.arrays
    n = round(scene.T_sim / scene.dt_sim) + 1
    assert a["t"].shape == (n,)
    assert a["S"].shape == (n, 3)
    assert a["S_extra"].shape == (n, run.n_extra, 3)
    assert a["contact"].shape == (n, len(contact_pairs(run.n_extra)))
    assert len(run.result.cycles) == round(scene.T_sim / run.config.planner.h)


def test_obstacles_move_at_constant_velocity_and_keep_lane(run):
    """scenario.tex Sec. 1 / simulation.tex Sec. 2: S moves by v_x dt per step; p_y and v_x are fixed."""
    scene, a = run.config.scene, run.arrays
    initial = [(scene.D_obs, scene.lane_S, scene.v_obs),
               *((o.D, o.lane, o.v) for o in scene.extra_obstacles)]
    logged = np.concatenate((a["S"][:, None, :], a["S_extra"]), axis=1)     # (states, obstacle, 3)
    assert logged.shape[1] == len(initial)
    for j, (p_x0, lane, v_x) in enumerate(initial):
        p_x, p_y, v = logged[:, j].T
        assert p_x[0] == p_x0
        np.testing.assert_allclose(p_x, p_x0 + v_x * a["t"], rtol=0.0, atol=FLOAT_ATOL)
        np.testing.assert_array_equal(p_y, scene.lane_center(lane))
        np.testing.assert_array_equal(v, v_x)


def test_modes_follow_the_ahead_rule_every_cycle(run):
    """scenario.tex Sec. 3 / simulation.tex step 2: OAP iff a non-communicating vehicle is ahead."""
    scene = run.config.scene
    for cycle in planned(run):
        step = run.start(cycle)
        assert run.arrays["t"][step] == pytest.approx(cycle["t"])
        obstacles = run.obstacles(step)
        for name in VEHICLES:
            p_x, p_y = run.arrays[name][step, :2]
            lane = current_lane(p_y, scene)
            # Ahead: the current lane is an assigned lane of the obstacle and its p_x is larger.
            ahead = any(lane in obstacle_lanes(o_y, scene, run.config.planner.delta_lane) and o_x > p_x
                        for o_x, o_y, _ in obstacles)
            assert cycle["modes"][name] == ("OAP" if ahead else "FCP"), (run.scenario, cycle["t"], name)


def test_candidate_labels_match_the_mode(run):
    """cooperative_decision_making.tex Sec. 1: I_v = {A, C, D} in FCP, {L, R, K} in OAP.

    A lane change whose target lane does not exist (ocp_lane_change.tex Sec. 1 corridor;
    team Q5) is never a feasible candidate: it is absent or infeasible.
    """
    scene = run.config.scene
    for cycle in planned(run):
        for name in VEHICLES:
            candidates = cycle["candidates"][name]
            labels = [c["label"] for c in candidates]
            assert len(labels) == len(set(labels))
            assert set(labels) <= MODE_LABELS[cycle["modes"][name]], (run.scenario, cycle["t"], name)
            lane = current_lane(run.arrays[name][run.start(cycle), 1], scene)
            for c in candidates:
                if c["label"] in SIGMA and lane - SIGMA[c["label"]] not in LANES:
                    assert not c["feasible"], (run.scenario, cycle["t"], name, c["label"])


def test_selected_pair_is_in_F(run):
    """cooperative_decision_making.tex Sec. 2-3: the selected pair is in F, i.e. C_ij(k) = 0 for all k."""
    scene, selection = run.config.scene, run.config.selection
    d_x = (scene.L_E + scene.L_O) / 2 + selection.m_x
    d_y = (scene.W_E + scene.W_O) / 2 + selection.m_y
    for cycle in run.result.cycles:
        decision = cycle.get("decision")
        if decision is None or decision["pair"] is None:
            continue
        where = (run.scenario, cycle["t"], decision["pair"])
        assert list(decision["pair"]) in decision["F"], where
        feasible = {n: {c["label"] for c in cycle["candidates"][n] if c["feasible"]} for n in VEHICLES}
        assert decision["pair"][0] in feasible["E"] and decision["pair"][1] in feasible["O"], where
        # Sec. 2 on the shared trajectories: no k = 0..N at which both distances are within the margins.
        path_E, path_O = (run.path(cycle, n, label) for n, label in zip(VEHICLES, decision["pair"]))
        assert np.all(np.isfinite(path_E)) and np.all(np.isfinite(path_O)), where
        gap = np.abs(path_E - path_O)
        assert not np.any((gap[:, 0] <= d_x) & (gap[:, 1] <= d_y)), where


def test_fallback_is_kept_until_the_end(run):
    """simulation.tex step 4: once in Fallback Mode, both vehicles keep it until the end of the run."""
    flags = [bool(c["fallback"]) for c in run.result.cycles]
    if any(flags):
        entry = flags.index(True)
        assert all(flags[entry:])
        assert run.result.fallback_time == pytest.approx(run.result.cycles[entry]["t"])
        assert all("decision" not in c for c in run.result.cycles[entry + 1:])   # no more planning
    else:
        assert run.result.fallback_time is None


def test_commands_respect_input_limits(run):
    """controller.tex Sec. 2 and 4: |delta| <= delta_lim(v), a = clip(a_raw, +-a^scale)."""
    ctrl, vehicle = run.config.controller, run.config.vehicle
    a = run.arrays
    raw, clipped = a["command_raw"], a["command_clipped"]
    np.testing.assert_array_equal(clipped[:, :, 0], np.clip(raw[:, :, 0], -ctrl.accel_scale, ctrl.accel_scale))
    for j, name in enumerate(VEHICLES):
        v = a[name][:-1, 3]                                    # speed when the command was computed
        # v = 0, or a v so small at rest in Fallback that v^2 underflows: the limit is delta_max.
        with np.errstate(divide="ignore", over="ignore"):
            limit = np.minimum(ctrl.delta_max, np.arctan(vehicle.wheelbase * ctrl.a_y_lim / v ** 2))
        np.testing.assert_array_equal(clipped[:, j, 1], np.clip(raw[:, j, 1], -limit, limit))


def test_recorded_contact_matches_the_bodies(run):
    """simulation.tex Sec. 2 Checks: contact of a pair = their L x W bodies, rotated by psi, overlap."""
    scene, a = run.config.scene, run.arrays
    dims = dimensions(scene)
    names = obstacle_names(run.n_extra)
    pairs = contact_pairs(run.n_extra)
    # Every cycle start, every step with a recorded contact and the steps next to those.
    hit = np.flatnonzero(a["contact"].any(axis=1))
    starts = [run.start(c) for c in run.result.cycles]
    steps = np.unique(np.clip(np.concatenate((starts, hit - 1, hit, hit + 1)), 0, len(a["t"]) - 1))
    for step in steps.astype(int):
        corners = {n: body_corners(*a[n][step, :3], dims[n]) for n in VEHICLES}
        for n, (p_x, p_y, _) in zip(names, run.obstacles(step)):
            corners[n] = body_corners(p_x, p_y, 0.0, Dimensions(scene.L_S, scene.W_S))   # psi = 0 for S
        expected = [bodies_overlap(corners[first], corners[second]) for first, second in pairs]
        assert a["contact"][step].tolist() == expected, (run.scenario, a["t"][step])


def test_keep_candidate_keeps_d_safe_to_the_nearest_lead(run):
    """ocp_lane_keeping.tex Sec. 2: p_obs,k - p_x,k >= d_safe, k = 0..N-1; the lead is the nearest
    non-communicating vehicle ahead in the current lane (team Q10)."""
    scene, P = run.config.scene, run.config.planner
    for cycle, name, step, state in oap_cases(run):
        keep = {c["label"]: c for c in cycle["candidates"][name]}.get("K")
        if keep is None or not keep["feasible"]:
            continue
        lane = current_lane(state[1], scene)
        ahead = [o for o in run.obstacles(step)
                 if lane in obstacle_lanes(o[1], scene, P.delta_lane) and o[0] > state[0]]
        lead = min(ahead, key=lambda o: o[0] - state[0])
        p_x = run.path(cycle, name, "K")[:, 0]
        gap = prediction(lead[0], lead[2], run.config) - p_x
        # The planner accepts a solution whose re-checked constraints hold within
        # solver.constraint_tol (team Q1); the same paths are checked here, so no further slack.
        assert np.all(P.d_safe - gap[:P.N] <= run.config.solver.constraint_tol), (
            run.scenario, cycle["t"], name, float(gap[:P.N].min()))


def test_lane_change_candidates_keep_d_2_in_every_window(run):
    """ocp_lane_change.tex Sec. 3-4: sigma (p_y,k - p_y^(j)) >= d_2 for centre-lane obstacles and
    sigma (p_y^(j) - p_y,k) >= d_2 for target-lane obstacles, k in K_j; every non-communicating
    vehicle in the two lanes is an obstacle j (team Q11)."""
    scene, P = run.config.scene, run.config.planner
    for cycle, name, step, state in oap_cases(run):
        # Current lane from the measured p_y (scenario.tex Sec. 3); it is the centre lane of Sec. 1.
        lane = current_lane(state[1], scene)
        d_x_safe = (getattr(scene, f"L_{name}") + scene.L_S) / 2 + P.d_x_margin
        for c in cycle["candidates"][name]:
            if c["label"] not in SIGMA or not c["feasible"]:
                continue
            sigma = SIGMA[c["label"]]
            target_lane = lane - sigma
            p_x, p_y = run.path(cycle, name, c["label"]).T
            for o_x, o_y, o_v in run.obstacles(step):
                # Sec. 1: one virtual obstacle per assigned lane that is the current or target lane;
                # other lanes are not considered (scenario.tex Sec. 3, obstacle lane assignment).
                for obstacle_lane in obstacle_lanes(o_y, scene, P.delta_lane) & {lane, target_lane}:
                    # Sec. 3: K_j spans the first to the last k with |p_x,k^ego - p_x,k^(j)| <= d_x,j^safe.
                    raw = np.flatnonzero(np.abs(p_x - prediction(o_x, o_v, run.config)) <= d_x_safe)
                    if raw.size == 0:
                        continue
                    window = slice(int(raw[0]), int(raw[-1]) + 1)
                    # Sec. 1: p_y^(j) is the centre of the obstacle's class lane, p_y^cen or p_y^target.
                    p_y_j = scene.lane_center(obstacle_lane)
                    side = 1 if obstacle_lane == lane else -1
                    separation = side * sigma * (p_y[window] - p_y_j)
                    # The planner accepts a solution whose re-checked constraints hold within
                    # solver.constraint_tol (team Q1); the same paths are checked here, so no further slack.
                    assert np.all(P.d_2 - separation <= run.config.solver.constraint_tol), (
                        run.scenario, cycle["t"], name, c["label"], (o_x, o_y, o_v),
                        (window.start, window.stop - 1), float(separation.min()))

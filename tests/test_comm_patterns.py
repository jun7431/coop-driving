"""Communication patterns (simulation.tex Sec. 1; notes/decisions_log.md):
from t = 0 the vehicles communicate for communication.on_time, then not for off_time, repeated.
A cycle with communication follows docs/ (joint selection); one without follows the rules of
test_nocomm.py. Team decisions at a change of state: a vehicle in Fallback stays in it and the
other then plans alone (1-A), the other vehicle is predicted from its measured state at once
(2-A), and a late first cycle with communication keeps each vehicle's own trajectory (3-A)."""
import json
import warnings
from types import SimpleNamespace

import numpy as np
import pytest

import coop.simulation as sim
from coop.config import load_config
from coop.planners.common import Candidate
from coop.scene import VehicleState, current_lane
from coop.simulation import communicating, run_simulation, save_outputs, summary

LATE = 0.06          # above planner.time_budget
# Cycles 0-1 with communication, 2-3 without, 4-5 with, ...
SWITCHING = ("communication.on_time=0.2", "communication.off_time=0.2")
TEAM_PATTERNS = [(4, 0), (3, 1), (2, 2), (1, 3), (0, 4)]     # seconds with, without


def pattern(on, off):
    return [f"communication.on_time={float(on)}", f"communication.off_time={float(off)}"]


def traced_run(overrides, plan_delay=None, blocked=None):
    """Run with a simulated clock and record what the planners and the controller receive:
    plans[(cycle, vehicle)] = (start state, peer), controls[vehicle] = [(t, tracked)].
    plan_delay(cycle, vehicle) gives injected seconds; a vehicle with blocked(cycle, vehicle)
    gets no feasible candidate in that cycle."""
    clock, now = SimpleNamespace(now=0.0), {}
    plans, controls = {}, {n: [] for n in sim.VEHICLES}
    plan, control, state_of_cycle = sim.Planners.plan, sim.control, sim.communicating

    def spy_communicating(m, config):
        now["m"] = m
        return state_of_cycle(m, config)

    def spy_plan(self, name, state, obstacles, peer=None, **kw):
        m = now["m"]
        plans[(m, name)] = (state, peer)
        mode, cands = plan(self, name, state, obstacles, peer=peer, **kw)
        if blocked and blocked(m, name):
            cands = [Candidate(c.label, False, reason="blocked by the test") for c in cands]
        clock.now += plan_delay(m, name) if plan_delay else 0.0
        return mode, cands

    def spy_control(state, t, tracked, ctrl, vehicle):
        calls = sum(len(c) for c in controls.values())
        controls[sim.VEHICLES[calls % len(sim.VEHICLES)]].append((t, tracked))
        return control(state, t, tracked, ctrl, vehicle)

    with pytest.MonkeyPatch.context() as patch, warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)          # cvxpy "may be inaccurate"
        patch.setattr(sim, "communicating", spy_communicating)
        patch.setattr(sim.Planners, "plan", spy_plan)
        patch.setattr(sim, "control", spy_control)
        result = run_simulation(load_config(overrides), clock=lambda: clock.now)
    config = result.config
    return SimpleNamespace(result=result, plans=plans, controls=controls, arrays=result.steps.arrays(),
                           per_cycle=round(config.planner.h / config.scene.dt_sim))


def measured(run, name, step):
    p_x, p_y, psi, v = run.arrays[name][step]
    v_x, v_y = run.arrays[f"{name}_vel"][step]
    return VehicleState(p_x, p_y, psi, v, v_x, v_y)


def tracked_starts(run, name, m):
    """Start times t0 of the trajectories vehicle ``name`` tracks during cycle m."""
    return {round(tracked.t0, 9) for _, tracked in run.controls[name][m * run.per_cycle:(m + 1) * run.per_cycle]}


@pytest.fixture(scope="module")
def switching():
    return traced_run([*SWITCHING, "scene.T_sim=1.2"])


@pytest.fixture(scope="module")
def one_in_fallback():
    """O gets no feasible candidate in cycle 2, a cycle without communication."""
    return traced_run([*SWITCHING, "scene.T_sim=1.0"], blocked=lambda m, name: (m, name) == (2, "O"))


# --- configuration -------------------------------------------------------------------------

def test_default_communicates_in_every_cycle():
    config = load_config()
    assert (config.communication.on_time, config.communication.off_time) == (4.0, 0.0)
    assert all(communicating(m, config) for m in range(round(config.scene.T_sim / config.planner.h)))


@pytest.mark.parametrize("on, off", TEAM_PATTERNS)
def test_team_patterns_over_the_default_run(on, off):
    """Team: 4 s periods from t = 0, the first ``on`` seconds of each with communication."""
    config = load_config(pattern(on, off))
    n_cycles = round(config.scene.T_sim / config.planner.h)
    per_second = round(1.0 / config.planner.h)
    expected = [(m // per_second) % (on + off) < on for m in range(n_cycles)]
    assert [communicating(m, config) for m in range(n_cycles)] == expected
    assert sum(expected) * (on + off) == n_cycles * on


@pytest.mark.parametrize("overrides", [
    ["communication.on_time=-1.0"],
    ["communication.off_time=-1.0"],
    ["communication.on_time=0.0", "communication.off_time=0.0"],
    ["communication.on_time=0.25"],                      # not a multiple of planner.h
    ["communication.off_time=0.05"],
    ["communication.on_time=true"],
    ['communication.off_time="1"'],
])
def test_invalid_pattern_is_rejected(overrides):
    with pytest.raises(ValueError):
        load_config(overrides)


def test_enabled_is_no_longer_a_config_key():
    with pytest.raises(ValueError, match="enabled"):
        load_config(["communication.enabled=true"])


# --- a run that switches -------------------------------------------------------------------

def test_cycles_follow_the_pattern(switching):
    cycles = switching.result.cycles
    assert [c["communication"] for c in cycles] == [m % 4 < 2 for m in range(len(cycles))]
    assert summary(switching.result)["communication_cycles"] == len(cycles) // 2


def test_cycles_with_communication_select_a_pair_without_seeing_a_peer(switching):
    run = switching
    for m, cycle in enumerate(run.result.cycles):
        if cycle["communication"]:
            assert all(run.plans[(m, name)][1] is None for name in sim.VEHICLES)
            decision = cycle["decision"]
            assert "own" not in decision and list(decision["pair"]) in decision["F"]


def test_cycles_without_communication_select_alone_from_the_measured_peer(switching):
    """Team 2-A: also in the first cycle after communication, the other vehicle is the measured
    state at t_m, not a trajectory received earlier."""
    run = switching
    for m, cycle in enumerate(run.result.cycles):
        if not cycle["communication"]:
            for name, other in (("E", "O"), ("O", "E")):
                state, peer = run.plans[(m, name)]
                assert state == measured(run, name, m * run.per_cycle)
                assert peer == measured(run, other, m * run.per_cycle)
            assert {"F", "M", "joint_costs"}.isdisjoint(cycle["decision"])
            assert cycle["decision"]["own"].keys() == set(sim.VEHICLES)


def test_every_cycle_applies_its_own_selection(switching):
    run = switching
    result = run.result
    for m, cycle in enumerate(result.cycles):
        assert not cycle["fallback"] and not cycle["kept_previous"]
        for j, name in enumerate(sim.VEHICLES):
            slot = [c["label"] for c in cycle["candidates"][name]].index(cycle["decision"]["pair"][j])
            assert tracked_starts(run, name, m) == {round(cycle["t"], 9)}
            assert np.array_equal(result.planned[m, j], result.candidates[m, j, slot])
    info = summary(result)
    assert sum(info["selected_pair_counts"].values()) == len(result.cycles)
    assert result.fallback_times == {"E": None, "O": None}


def test_same_configuration_reproduces_the_run(switching):
    again = traced_run([*SWITCHING, "scene.T_sim=1.2"])
    for key, value in switching.arrays.items():
        assert np.array_equal(value, again.arrays[key])
    assert [c["decision"]["pair"] for c in switching.result.cycles] == [
        c["decision"]["pair"] for c in again.result.cycles]


# --- Fallback across a change of state (team 1-A) ------------------------------------------

def test_vehicle_in_fallback_stays_in_it_when_communication_returns(one_in_fallback):
    run = one_in_fallback
    result = run.result
    scene, planner = result.config.scene, result.config.planner
    assert result.fallback_times == {"E": None, "O": pytest.approx(2 * planner.h)}
    assert result.fallback_causes == {"E": None, "O": "no_feasible_candidate"}
    centre = scene.lane_center(current_lane(run.arrays["O"][2 * run.per_cycle, 1], scene))
    for m, cycle in enumerate(result.cycles):
        assert cycle["fallback_vehicles"] == {"E": False, "O": m >= 2}
        assert ((m, "O") in run.plans) == (m <= 2)              # no planning after the entry
        if m >= 2:
            state = measured(run, "O", m * run.per_cycle)
            v = np.maximum(state.v_x - planner.h * planner.a_x_max * np.arange(planner.N + 1), 0.0)
            for t, tracked in run.controls["O"][m * run.per_cycle:(m + 1) * run.per_cycle]:
                assert tracked.t0 == pytest.approx(cycle["t"])
                assert np.all(tracked.trajectory.p_y == centre)
                assert np.allclose(tracked.trajectory.v_x, v, atol=1e-12)


def test_other_vehicle_plans_alone_also_with_communication(one_in_fallback):
    """Team 1-A: the vehicle in Fallback is a non-communicating vehicle for the other one."""
    run = one_in_fallback
    for m, cycle in enumerate(run.result.cycles[2:], start=2):
        state, peer = run.plans[(m, "E")]
        assert peer == measured(run, "O", m * run.per_cycle)
        assert "own" in cycle["decision"] and "F" not in cycle["decision"]
        assert cycle["decision"]["pair"][0] is not None and cycle["decision"]["pair"][1] is None
        assert tracked_starts(run, "E", m) == {round(cycle["t"], 9)}
    assert [c["communication"] for c in run.result.cycles[4:6]] == [True, True]


def test_no_feasible_pair_with_communication_stops_both_until_the_end():
    """docs/: F empty puts both vehicles in Fallback; it is kept over later changes of state."""
    run = traced_run([*SWITCHING, "scene.T_sim=0.8"], blocked=lambda m, name: (m, name) == (4, "E"))
    result, h = run.result, run.result.config.planner.h
    assert result.cycles[4]["communication"] and result.cycles[4]["decision"]["F"] == []
    assert result.fallback_times == {"E": pytest.approx(4 * h), "O": pytest.approx(4 * h)}
    assert result.fallback_causes == {"E": "no_feasible_pair", "O": "no_feasible_pair"}
    assert (result.fallback_time, result.fallback_cause) == (pytest.approx(4 * h), "no_feasible_pair")
    for m, cycle in enumerate(result.cycles):
        assert cycle["fallback_vehicles"] == {"E": m >= 4, "O": m >= 4}
        assert ("decision" in cycle) == (m <= 4)
    assert not any((m, name) in run.plans for m in range(5, 8) for name in sim.VEHICLES)


def test_no_feasible_candidate_without_communication_stops_that_vehicle_only():
    run = traced_run([*SWITCHING, "scene.T_sim=0.4"], blocked=lambda m, name: (m, name) == (2, "E"))
    assert not run.result.cycles[2]["communication"]
    assert run.result.cycles[3]["fallback_vehicles"] == {"E": True, "O": False}


# --- deadline at a change of state (team 3-A) ----------------------------------------------

def test_late_first_cycle_with_communication_keeps_each_own_trajectory():
    """O is late in cycle 3 (without communication) and keeps its cycle-2 trajectory alone. E is
    late in cycle 4, the first with communication: both keep what they track, each with its own
    start time, although these two were never checked as a pair."""
    late = {(3, "O"), (4, "E")}
    run = traced_run([*SWITCHING, "scene.T_sim=0.6"],
                     plan_delay=lambda m, name: LATE if (m, name) in late else 0.0)
    result, h = run.result, run.result.config.planner.h
    cycles = result.cycles
    assert [c["communication"] for c in cycles[3:6]] == [False, True, True]
    assert cycles[3]["kept_previous_vehicles"] == {"E": False, "O": True}
    assert cycles[4]["deadline_missed"] == {"E": True, "O": False}
    assert cycles[4]["kept_previous"] and cycles[4]["kept_previous_vehicles"] == {"E": True, "O": True}
    starts = {m: {name: tracked_starts(run, name, m) for name in sim.VEHICLES} for m in (3, 4, 5)}
    assert starts[3] == {"E": {round(3 * h, 9)}, "O": {round(2 * h, 9)}}
    assert starts[4] == starts[3]
    assert starts[5] == {"E": {round(5 * h, 9)}, "O": {round(5 * h, 9)}}
    np.testing.assert_array_equal(result.planned[4], result.planned[3])
    assert result.fallback_times == {"E": None, "O": None}
    info = summary(result)
    assert info["deadline_missed_cycles"] == {"E": 1, "O": 1, "any": 2}
    assert info["kept_previous_cycles"] == 2
    # Cycle 3 counts E's label only, cycle 4 nothing.
    assert sum(info["selected_pair_counts"].values()) == len(cycles) - 1


# --- outputs -------------------------------------------------------------------------------

def test_outputs_and_figures_of_a_switching_run(one_in_fallback, tmp_path):
    from PIL import Image

    from coop.viz import render_all

    save_outputs(one_in_fallback.result, tmp_path)
    metrics = json.loads((tmp_path / "metrics.json").read_text())
    assert metrics["config"]["communication"] == {"on_time": 0.2, "off_time": 0.2}
    assert metrics["summary"] == json.loads(json.dumps(summary(one_in_fallback.result)))
    cycles = json.loads((tmp_path / "cycles.json").read_text())
    assert [c["communication"] for c in cycles] == [m % 4 < 2 for m in range(len(cycles))]
    render_all(tmp_path, gif=True)
    for name in ("episode.gif", "candidates.gif"):
        with Image.open(tmp_path / name) as image:
            assert image.n_frames == len(cycles)

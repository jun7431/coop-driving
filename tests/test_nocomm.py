"""Run without communication (simulation.tex Sec. 1; notes/decisions_log.md):
communication.on_time = 0 exchanges nothing. Each vehicle sees the other as a
non-communicating vehicle, selects its own lowest-cost feasible candidate, and enters
Fallback or keeps its previous trajectory on its own. Runs that switch between the two
states are in test_comm_patterns.py."""
import json
import warnings
from types import SimpleNamespace

import numpy as np
import pytest

import coop.simulation as sim
from coop.config import load_config
from coop.cooperation import VehiclePlan, select_own
from coop.planners.common import Candidate
from coop.scene import Mode, ObstacleState, VehicleState, current_lane
from coop.simulation import Planners, communicating, run_simulation, save_outputs, summary

OFF = ("communication.on_time=0.0", "communication.off_time=4.0")
LATE = 0.06          # above planner.time_budget
BLOCKED_E = ["scene.D_obs=20.0", "scene.T_sim=1.0"]      # S too close: E has no feasible candidate


def traced_run(overrides, plan_delay=None):
    """Run with a simulated clock and record what the planners and the controller receive:
    plans[(cycle, vehicle)] = (start state, obstacles, peer), controls[vehicle] = [(t, tracked)]."""
    clock, cycle = SimpleNamespace(now=0.0), {}
    plans, controls = {}, {n: [] for n in sim.VEHICLES}
    plan, control = sim.Planners.plan, sim.control

    def spy_plan(self, name, state, obstacles, peer=None, **kw):
        cycle[name] = cycle.get(name, -1) + 1
        plans[(cycle[name], name)] = (state, tuple(obstacles), peer)
        result = plan(self, name, state, obstacles, peer=peer, **kw)
        clock.now += plan_delay(cycle[name], name) if plan_delay else 0.0
        return result

    def spy_control(state, t, tracked, ctrl, vehicle):
        calls = sum(len(c) for c in controls.values())
        controls[sim.VEHICLES[calls % len(sim.VEHICLES)]].append((t, tracked))
        return control(state, t, tracked, ctrl, vehicle)

    with pytest.MonkeyPatch.context() as patch, warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)          # cvxpy "may be inaccurate"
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


def is_fallback_reference(tracked, t_m, state, centre, planner):
    """Maximum deceleration on the entry lane centre, rebuilt from the measured state at t_m."""
    T = tracked.trajectory
    v = np.maximum(state.v_x - planner.h * planner.a_x_max * np.arange(planner.N + 1), 0.0)
    return (tracked.t0 == pytest.approx(t_m) and T.p_x[0] == state.p_x and np.all(T.p_y == centre)
            and np.allclose(T.v_x, v, atol=1e-12))


@pytest.fixture(scope="module")
def independent():
    return traced_run([*OFF, "scene.T_sim=3.0", "scene.v_obs=10.0"])


@pytest.fixture(scope="module")
def blocked():
    return traced_run([*OFF, *BLOCKED_E])


# --- configuration -------------------------------------------------------------------------

def test_communication_can_be_switched_off(independent):
    config = load_config(OFF)
    assert not any(communicating(m, config) for m in range(round(config.scene.T_sim / config.planner.h)))
    assert not any(c["communication"] for c in independent.result.cycles)


def test_communication_delay_is_not_a_config_key():
    # Team: a delay of at most planner.h needs no model, a longer one is a run without communication.
    with pytest.raises(ValueError, match="tau"):
        load_config(["communication.tau=0.05"])


# --- own selection -------------------------------------------------------------------------

def own_plan(mode, costs, infeasible=()):
    cands = [Candidate(label, True, None, cost) for label, cost in costs.items()]
    cands += [Candidate(label, False, cost=-1e9) for label in infeasible]
    return VehiclePlan("E", mode, 0.0, 5.0, 2.0, tuple(cands))


def test_own_selection_is_the_lowest_cost_feasible_candidate():
    sel = load_config().selection
    decision = select_own(own_plan(Mode.OAP, {"L": 3.0, "K": 5.0}, infeasible=("R",)), sel)
    assert (decision.fallback, decision.label, decision.tie_broken) == (False, "L", False)
    decision = select_own(own_plan(Mode.FCP, {"+1": -1.0, "0": -2.0, "-1": 0.0}), sel)
    assert (decision.label, decision.minimizers) == ("0", ("0",))


@pytest.mark.parametrize("mode, labels", [(Mode.OAP, ("L", "R", "K")), (Mode.FCP, ("+1", "0", "-1"))])
def test_no_feasible_candidate_is_fallback(mode, labels):
    decision = select_own(own_plan(mode, {}, infeasible=labels), load_config().selection)
    assert decision.fallback and decision.label is None


@pytest.mark.parametrize("mode, tied, expected", [
    (Mode.OAP, ("L", "R", "K"), "K"), (Mode.OAP, ("L", "R"), "R"),
    (Mode.FCP, ("+1", "0", "-1"), "0"), (Mode.FCP, ("+1", "-1"), "-1"),
    (Mode.FCP, ("-3", "-2", "-1", "0", "+1", "+2", "+3"), "0"),
    (Mode.FCP, ("-3", "-2", "+1", "+2", "+3"), "-2"), (Mode.FCP, ("-3", "+1", "+2", "+3"), "-3"),
    (Mode.FCP, ("+1", "+2", "+3"), "+1"), (Mode.FCP, ("+2", "+3"), "+2"),
])
def test_own_ties_follow_the_team_order(mode, tied, expected):
    """simulation.tex Select: OAP K > R > L, FCP 0 > -1 > -2 > -3 > 1 > 2 > 3 among the minimum-cost candidates."""
    sel = load_config().selection
    decision = select_own(own_plan(mode, {label: 1.0 + 0.1 * sel.tie_atol * i
                                          for i, label in enumerate(tied)}), sel)
    assert (decision.label, decision.tie_broken) == (expected, True)
    assert set(decision.minimizers) == set(tied)


def test_cost_gap_above_the_tolerance_is_not_a_tie():
    sel = load_config().selection
    decision = select_own(own_plan(Mode.OAP, {"K": 1.0 + 2 * sel.tie_atol, "L": 1.0}), sel)
    assert (decision.label, decision.tie_broken) == ("L", False)


# --- the other vehicle is seen like a non-communicating vehicle ----------------------------

def same_candidates(a, b):
    """Equal up to the solver accuracy (a warm-started solve differs in the last digits)."""
    assert [(c.label, c.feasible) for c in a] == [(c.label, c.feasible) for c in b]
    for x, y in zip(a, b):
        if x.feasible:
            assert x.cost == pytest.approx(y.cost, rel=1e-6, abs=1e-6)
            assert np.allclose(x.trajectory.p_x, y.trajectory.p_x, atol=1e-6)
            assert np.allclose(x.trajectory.p_y, y.trajectory.p_y, atol=1e-6)


@pytest.mark.parametrize("peer", [
    VehicleState(60.0, 0.0, 0.0, 25.0),      # ahead in E's lane
    VehicleState(20.0, 3.6, 0.0, 28.0),      # in the lane to the left
])
def test_peer_is_planned_around_like_an_obstacle(peer):
    config = load_config()
    planners, state = Planners(config), VehicleState(0.0, 0.0, 0.0, 30.0)
    S = ObstacleState(200.0, 0.0, 0.0)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        mode, cands = planners.plan("E", state, (S,), peer=peer)
        as_obstacle = planners.plan("E", state, (S, ObstacleState(peer.p_x, peer.p_y, peer.v_x)))
    assert mode is as_obstacle[0] is Mode.OAP
    same_candidates(cands, as_obstacle[1])


def test_peer_ahead_in_the_own_lane_alone_gives_oap_and_peer_behind_is_ignored():
    planners, state = Planners(load_config()), VehicleState(0.0, 3.6, 0.0, 30.0)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        ahead = planners.plan("O", state, (), peer=VehicleState(50.0, 3.6, 0.0, 25.0))
        behind = planners.plan("O", state, (), peer=VehicleState(-50.0, 3.6, 0.0, 40.0))
        nobody = planners.plan("O", state, ())
    assert ahead[0] is Mode.OAP and {c.label for c in ahead[1]} == {"L", "R", "K"}
    assert behind[0] is Mode.FCP
    same_candidates(behind[1], nobody[1])


def test_peer_keeps_its_own_length():
    """The peer of E is an L_O-long vehicle. At the same speed ahead in the left lane, one metre
    beyond the overlap distance (L_E + L)/2 + d_x_margin of ocp_lane_change.tex Sec. 3 for
    L = 5, it is outside it for L = 5 and inside it over the whole horizon for L = 9."""
    P = load_config().planner
    gap = (5.0 + 5.0) / 2 + P.d_x_margin + 1.0          # inside (5 + 9)/2 + d_x_margin
    peer, state = VehicleState(gap, 3.6, 0.0, 30.0), VehicleState(0.0, 0.0, 0.0, 30.0)
    S = ObstacleState(200.0, 0.0, 0.0)       # ahead of E: OAP; no overlap window in L
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        long_peer = Planners(load_config(["scene.L_O=9.0"])).plan("E", state, (S,), peer=peer)[1]
        short_peer = Planners(load_config()).plan("E", state, (S,), peer=peer)[1]
    left = lambda cands: next(c for c in cands if c.label == "L")   # noqa: E731
    assert left(short_peer).feasible and not left(long_peer).feasible


# --- closed loop ---------------------------------------------------------------------------

def test_each_vehicle_plans_from_measured_states(independent):
    run = independent
    for m, cycle in enumerate(run.result.cycles):
        step = m * run.per_cycle
        obstacles = (ObstacleState(*run.arrays["S"][step]),)
        for name, other in (("E", "O"), ("O", "E")):
            state, seen, peer = run.plans[(m, name)]
            assert state == measured(run, name, step)
            assert peer == measured(run, other, step)
            assert seen == obstacles


def test_each_vehicle_drives_its_own_lowest_cost_feasible_candidate(independent):
    run = independent
    result, atol = run.result, run.result.config.selection.tie_atol
    for m, cycle in enumerate(result.cycles):
        for j, name in enumerate(sim.VEHICLES):
            label = cycle["decision"]["pair"][j]
            cands = {c["label"]: (slot, c) for slot, c in enumerate(cycle["candidates"][name])}
            slot, chosen = cands[label]
            assert chosen["feasible"]
            assert all(chosen["cost"] <= c["cost"] + atol for _, c in cands.values() if c["feasible"])
            for t, tracked in run.controls[name][m * run.per_cycle:(m + 1) * run.per_cycle]:
                assert tracked.t0 == pytest.approx(cycle["t"])
                path = np.column_stack((tracked.trajectory.p_x, tracked.trajectory.p_y))
                assert np.array_equal(path, result.candidates[m, j, slot])
                assert np.array_equal(path, result.planned[m, j])
    assert result.fallback_time is None and not any(c["fallback"] for c in result.cycles)


def test_decision_holds_no_joint_data(independent):
    for cycle in independent.result.cycles:
        assert {"F", "M", "joint_costs"}.isdisjoint(cycle["decision"])
        assert cycle["decision"]["own"].keys() == set(sim.VEHICLES)


def test_vehicle_without_feasible_candidate_enters_fallback_alone(blocked):
    run = blocked
    result = run.result
    scene, planner = result.config.scene, result.config.planner
    assert result.fallback_times == {"E": 0.0, "O": None}
    assert result.fallback_causes == {"E": "no_feasible_candidate", "O": None}
    assert (result.fallback_time, result.fallback_cause) == (0.0, "no_feasible_candidate")
    assert not any(c["feasible"] for c in result.cycles[0]["candidates"]["E"])
    centre = scene.lane_center(current_lane(run.arrays["E"][0, 1], scene))
    for m, cycle in enumerate(result.cycles):
        assert cycle["fallback"] and cycle["fallback_vehicles"] == {"E": True, "O": False}
        # O keeps planning and selecting; E plans nothing after its entry.
        assert cycle["decision"]["pair"][0] is None and cycle["decision"]["pair"][1] is not None
        assert ((m, "E") in run.plans) == (m == 0) and (m, "O") in run.plans
        state = measured(run, "E", m * run.per_cycle)
        for t, tracked in run.controls["E"][m * run.per_cycle:(m + 1) * run.per_cycle]:
            assert is_fallback_reference(tracked, cycle["t"], state, centre, planner)


def test_with_communication_the_same_scene_stops_both_vehicles():
    """Contrast: with V2V (docs) an empty F puts both vehicles in Fallback."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        result = run_simulation(load_config(BLOCKED_E), clock=lambda: 0.0)
    info = summary(result)
    assert info["fallback_time_by_vehicle"] == {"E": 0.0, "O": 0.0}
    assert info["fallback_cause_by_vehicle"] == {"E": "no_feasible_pair", "O": "no_feasible_pair"}


def test_oap_oap_runs_without_communication():
    """No joint rule is needed: the scene that stops a V2V run (OAP-OAP) runs here."""
    run = traced_run([*OFF, "scene.lane_O=2", "scene.D_O=20.0", "scene.T_sim=0.5"])
    assert all(c["modes"] == {"E": "OAP", "O": "OAP"} for c in run.result.cycles)
    assert all(None not in c["decision"]["pair"] for c in run.result.cycles)


def test_late_vehicle_alone_keeps_its_previous_trajectory():
    late_cycle = 3
    run = traced_run([*OFF, "scene.T_sim=0.6"],
                     plan_delay=lambda m, name: LATE if (m, name) == (late_cycle, "O") else 0.0)
    result, h = run.result, run.result.config.planner.h
    for m, cycle in enumerate(result.cycles):
        late = m == late_cycle
        assert cycle["deadline_missed"] == {"E": False, "O": late}
        assert cycle["kept_previous_vehicles"] == {"E": False, "O": late}
        assert cycle["kept_previous"] == late
        for name in sim.VEHICLES:
            t0 = (m - 1) * h if late and name == "O" else m * h
            for t, tracked in run.controls[name][m * run.per_cycle:(m + 1) * run.per_cycle]:
                assert tracked.t0 == pytest.approx(t0)
    assert result.fallback_times == {"E": None, "O": None}
    info = summary(result)
    assert info["deadline_missed_cycles"] == {"E": 0, "O": 1, "any": 1}
    assert info["kept_previous_cycles"] == 1
    # The late cycle counts E's applied label only.
    assert sum(info["selected_pair_counts"].values()) == len(result.cycles)
    assert sum(n for pair, n in info["selected_pair_counts"].items() if pair.endswith(",-")) == 1


def test_late_vehicle_without_previous_trajectory_enters_fallback_alone():
    run = traced_run([*OFF, "scene.T_sim=0.5"],
                     plan_delay=lambda m, name: LATE if (m, name) == (0, "O") else 0.0)
    result = run.result
    assert result.fallback_times == {"E": None, "O": 0.0}
    assert result.fallback_causes == {"E": None, "O": "deadline"}
    assert all(c["fallback_vehicles"] == {"E": False, "O": True} for c in result.cycles)
    assert all(c["decision"]["pair"][0] is not None for c in result.cycles)


def test_same_configuration_reproduces_the_run(independent):
    again = traced_run([*OFF, "scene.T_sim=3.0", "scene.v_obs=10.0"])
    for key, value in independent.arrays.items():
        assert np.array_equal(value, again.arrays[key])


# --- outputs -------------------------------------------------------------------------------

def test_outputs_and_figures_of_a_run_with_one_vehicle_in_fallback(blocked, tmp_path):
    from PIL import Image

    from coop.viz import render_all

    save_outputs(blocked.result, tmp_path)
    metrics = json.loads((tmp_path / "metrics.json").read_text())
    assert metrics["config"]["communication"] == {"on_time": 0.0, "off_time": 4.0}
    assert metrics["summary"] == json.loads(json.dumps(summary(blocked.result)))
    assert metrics["summary"]["fallback_time_by_vehicle"] == {"E": 0.0, "O": None}
    render_all(tmp_path, gif=True)
    cycles = json.loads((tmp_path / "cycles.json").read_text())
    for name in ("episode.gif", "candidates.gif"):
        with Image.open(tmp_path / name) as image:
            assert image.n_frames == len(cycles)


def test_figures_show_fallback_per_vehicle(blocked):
    from coop.viz import _applied_pair, _driven_labels, _mode

    cycles = json.loads(json.dumps(blocked.result.cycles))
    assert all((_mode(c, "E"), _mode(c, "O")) == ("Fallback", "FCP") for c in cycles)
    assert _driven_labels(cycles, 0) == [None] * len(cycles)
    assert _driven_labels(cycles, 1) == [c["decision"]["pair"][1] for c in cycles]
    assert all(_applied_pair(c)[0] is None for c in cycles)

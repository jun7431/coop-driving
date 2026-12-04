"""Planning time budget (system_overview.tex, Execution and replanning) and the team
decisions recorded in notes/decisions_log.md: per-vehicle time = own planning + selection;
one late vehicle -> both keep the previous pair with its own t0; no previous trajectory or
an exhausted one -> Fallback until the end of the run."""
import numpy as np
import pytest

import coop.simulation as sim
from coop.config import load_config
from coop.simulation import run_simulation, summary


class Clock:
    """Simulated wall clock: time advances only by the delays a test injects."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def run_with_delays(monkeypatch, overrides, plan_delay=None, select_delay=None):
    """plan_delay(cycle, vehicle) and select_delay(cycle) give the injected seconds."""
    clock, cycle = Clock(), {"m": -1}
    plan, select = sim.Planners.plan, sim.select_pair

    def timed_plan(self, name, state, obstacles, *args, **kwargs):
        if name == "E":
            cycle["m"] += 1
        result = plan(self, name, state, obstacles, *args, **kwargs)
        clock.now += plan_delay(cycle["m"], name) if plan_delay else 0.0
        return result

    def timed_select(*args, **kwargs):
        result = select(*args, **kwargs)
        clock.now += select_delay(cycle["m"]) if select_delay else 0.0
        return result

    monkeypatch.setattr(sim.Planners, "plan", timed_plan)
    monkeypatch.setattr(sim, "select_pair", timed_select)
    return run_simulation(load_config(overrides), clock=clock)


def test_default_clock_is_simulated_time(monkeypatch):
    """Team (2026-12-03): without a clock argument planning takes no time in the run, however
    long it takes on the machine, so a run does not depend on real time."""
    import time

    plan = sim.Planners.plan

    def slow_plan(self, name, state, obstacles, peer=None, **kw):
        time.sleep(2 * load_config().planner.time_budget)
        return plan(self, name, state, obstacles, peer=peer, **kw)

    monkeypatch.setattr(sim.Planners, "plan", slow_plan)
    result = run_simulation(load_config(["scene.T_sim=0.2"]))
    for c in result.cycles:
        assert c["compute_time"] == {"E": 0.0, "O": 0.0}
        assert c["deadline_missed"] == {"E": False, "O": False} and not c["fallback"]
    assert result.wall_time > 0.0


def test_default_budget_is_the_docs_value():
    assert load_config().planner.time_budget == 0.05


@pytest.mark.parametrize("value", ["0", "-0.01", "0.2", "true"])
def test_invalid_budget_is_rejected(value):
    with pytest.raises(ValueError):
        load_config([f"planner.time_budget={value}"])


def test_on_time_cycles_apply_each_new_selection(monkeypatch):
    result = run_with_delays(monkeypatch, ["scene.T_sim=1.0"])
    for c in result.cycles:
        assert c["compute_time"] == {"E": 0.0, "O": 0.0}
        assert c["deadline_missed"] == {"E": False, "O": False} and not c["kept_previous"]
    info = summary(result)
    assert info["deadline_missed_cycles"] == {"E": 0, "O": 0, "any": 0}
    assert sum(info["selected_pair_counts"].values()) == len(result.cycles)


def test_one_late_vehicle_makes_both_keep_the_previous_pair(monkeypatch):
    late = 3
    result = run_with_delays(monkeypatch, ["scene.T_sim=1.0"],
                             plan_delay=lambda m, n: 0.06 if (m, n) == (late, "O") else 0.0)
    c = result.cycles[late]
    assert c["deadline_missed"] == {"E": False, "O": True} and c["kept_previous"]
    assert not c["fallback"] and result.fallback_time is None
    # Both vehicles track the trajectories selected in the previous cycle.
    np.testing.assert_array_equal(result.planned[late], result.planned[late - 1])
    info = summary(result)
    assert info["deadline_missed_cycles"] == {"E": 0, "O": 1, "any": 1}
    assert info["kept_previous_cycles"] == 1
    assert sum(info["selected_pair_counts"].values()) == len(result.cycles) - 1


def test_kept_trajectory_keeps_its_own_start_time(monkeypatch):
    """Team Step-5 a: the kept trajectory is tracked with its t0, not with t_m."""
    late = 3
    captured = []
    control = sim.control

    def spy(state, t, timed, ctrl, vehicle):
        captured.append((t, timed.t0))
        return control(state, t, timed, ctrl, vehicle)

    monkeypatch.setattr(sim, "control", spy)
    kept = run_with_delays(monkeypatch, ["scene.T_sim=0.4"],
                           plan_delay=lambda m, n: 0.06 if (m, n) == (late, "O") else 0.0)
    h, dt = kept.config.planner.h, kept.config.scene.dt_sim
    in_late_cycle = [t0 for t, t0 in captured if t >= late * h - dt / 2]
    assert in_late_cycle and all(t0 == pytest.approx((late - 1) * h) for t0 in in_late_cycle)


def test_selection_time_counts_for_each_vehicle(monkeypatch):
    """Team 5-a: E 30 ms + selection 30 ms misses; O 0 ms + selection 30 ms does not."""
    result = run_with_delays(monkeypatch, ["scene.T_sim=0.5"],
                             plan_delay=lambda m, n: 0.03 if (m, n) == (2, "E") else 0.0,
                             select_delay=lambda m: 0.03 if m == 2 else 0.0)
    c = result.cycles[2]
    assert c["compute_time"]["E"] == pytest.approx(0.06) and c["compute_time"]["O"] == pytest.approx(0.03)
    assert c["deadline_missed"] == {"E": True, "O": False} and c["kept_previous"]


def test_exactly_at_the_budget_is_on_time(monkeypatch):
    result = run_with_delays(monkeypatch, ["scene.T_sim=0.2"],
                             plan_delay=lambda m, n: 0.05 if (m, n) == (0, "E") else 0.0)
    assert result.cycles[0]["compute_time"]["E"] == 0.05
    assert not result.cycles[0]["deadline_missed"]["E"] and result.fallback_time is None


def test_late_first_cycle_enters_fallback_until_the_end(monkeypatch):
    """No previous trajectory at t = 0 -> Fallback, kept until the end (team 4-b)."""
    result = run_with_delays(monkeypatch, ["scene.T_sim=1.0"],
                             plan_delay=lambda m, n: 0.06 if m == 0 else 0.0)
    assert result.fallback_time == 0.0 and result.fallback_cause == "deadline"
    assert all(c["fallback"] for c in result.cycles)
    assert all("decision" not in c for c in result.cycles[1:])          # no planning after entry
    assert summary(result)["selected_pair_counts"] == {}


def test_exhausted_previous_trajectory_enters_fallback(monkeypatch):
    """Late from cycle 1 on: the cycle-0 trajectory covers [t_m, t_m + h] up to m = N - 1,
    so Fallback starts at t = N h (team 3-a)."""
    result = run_with_delays(monkeypatch, ["scene.T_sim=10.5"],
                             plan_delay=lambda m, n: 0.06 if m >= 1 else 0.0)
    P = result.config.planner
    assert result.fallback_cause == "deadline"
    assert result.fallback_time == pytest.approx(P.N * P.h)
    assert all(c["kept_previous"] for c in result.cycles[1:P.N])
    assert all(c["fallback"] for c in result.cycles[P.N:])
    np.testing.assert_array_equal(result.planned[P.N - 1], result.planned[0])


def test_kept_trajectory_gives_the_previous_value_at_the_current_time(monkeypatch):
    """simulation.tex step 3 with a kept trajectory (team 2026-12-03): the previous value is the
    kept trajectory's point at the current time, k = (t_m - t0) / h = 2, not its k = 1 point."""
    late = 3
    result = run_with_delays(monkeypatch, ["scene.T_sim=1.0"],
                             plan_delay=lambda m, n: 0.06 if (m, n) == (late, "O") else 0.0)
    assert result.cycles[late]["kept_previous"]
    kept = result.planned[late]                  # tracked over cycle `late`, started at t_{late-1}
    start = result.cycles[late + 1]["initial_state"]
    checked = 0
    for j, name in enumerate(("E", "O")):
        for q, col in (("p_x", 0), ("p_y", 1)):
            if start[name]["source"][q] == "previous":
                assert start[name]["value"][q] == kept[j, 2, col]
                checked += 1
    assert checked > 0

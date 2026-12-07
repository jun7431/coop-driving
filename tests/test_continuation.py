"""non_communicating_decision_making.tex: local joint record, its validity, continuation
without replanning, independent planning."""
import warnings

import numpy as np
import pytest

from coop.config import load_config
from coop.scene import initial_state
from coop.simulation import VEHICLES, JointRecord, joint_validity, run_simulation, summary

SWITCHING = ["communication.on_time=0.2", "communication.off_time=0.2"]


def run(overrides):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)          # cvxpy "may be inaccurate"
        return run_simulation(load_config(overrides))


@pytest.fixture(scope="module")
def config():
    return load_config()


# --- validity (Sec. 3) ---------------------------------------------------------------------

def stored_record(config, m0=0, feasible=True):
    """A record whose stored states are constant, equal to the states of ``world``."""
    N = config.planner.N
    world = initial_state(config.scene)
    states = {n: {q: np.full(N + 1, float(getattr(getattr(world, n), q)))
                  for q in ("p_x", "v_x", "p_y", "v_y")} for n in VEHICLES}
    states["S"] = {q: np.full(N + 1, float(getattr(world.S, q))) for q in ("p_x", "v_x", "p_y")}
    return world, JointRecord(m0, ("L", "0"), feasible, states, {"E": "OAP", "O": "FCP"})


def shifted(world, name, q, dq):
    from dataclasses import replace
    return replace(world, **{name: replace(getattr(world, name), **{q: getattr(getattr(world, name), q) + dq})})


def test_record_matching_the_measurement_is_valid(config):
    world, record = stored_record(config)
    assert joint_validity(record, 1, world, config.planner) == (True, 1, None)


@pytest.mark.parametrize("name, q", [(n, q) for n in VEHICLES for q in ("p_x", "v_x", "p_y", "v_y")]
                         + [("S", q) for q in ("p_x", "v_x", "p_y")])
def test_each_component_is_checked_against_its_tolerance(config, name, q):
    world, record = stored_record(config)
    delta = getattr(config.planner, f"delta_{q}")
    # Just inside and just outside |measured - stored| <= delta_q (an exact boundary is lost to rounding).
    assert joint_validity(record, 1, shifted(world, name, q, 0.999 * delta), config.planner)[0]
    valid, k, reason = joint_validity(record, 1, shifted(world, name, q, 1.001 * delta), config.planner)
    assert (valid, k, reason) == (False, 1, f"{name}.{q}")


def test_remaining_horizon_is_checked_before_the_states(config):
    world, record = stored_record(config)
    N = config.planner.N
    assert joint_validity(record, N - 1, world, config.planner) == (True, N - 1, None)
    assert joint_validity(record, N, world, config.planner) == (False, N, "horizon")
    assert joint_validity(record, N + 5, world, config.planner) == (False, N + 5, "horizon")


def test_pair_not_feasible_at_m0_is_invalid(config):
    world, record = stored_record(config, feasible=False)
    assert joint_validity(record, 1, world, config.planner) == (False, 1, "infeasible_pair")


# --- closed loop ---------------------------------------------------------------------------

@pytest.fixture(scope="module")
def switching():
    """Cycles 0-1 with communication, 2-3 without, 4-5 with, ..."""
    return run([*SWITCHING, "scene.T_sim=1.2"])


def last_cooperative(cycles, m):
    return max(j for j in range(m + 1) if cycles[j]["decision_mode"]["E"] == "cooperative")


def test_valid_record_is_continued_without_planning(switching):
    cycles = switching.cycles
    continued = [m for m, c in enumerate(cycles) if not c["communication"]]
    assert continued
    for m in continued:
        cycle, m0 = cycles[m], last_cooperative(cycles, m)
        assert cycle["decision_mode"] == {"E": "continuation", "O": "continuation"}
        assert "decision" not in cycle and "candidates" not in cycle
        for j, name in enumerate(VEHICLES):
            assert cycle["validity"][name] == {"valid": True, "k": m - m0, "reason": None}
            assert cycle["continuation"][name]["m0"] == m0
            assert cycle["continuation"][name]["pair"] == list(cycles[m0]["decision"]["pair"])
            # Sec. 4: the stored trajectory, with its own start time t_m0.
            np.testing.assert_array_equal(switching.planned[m, j], switching.planned[m0, j])
            assert np.all(np.isnan(switching.candidates[m, j]))


def test_cycles_with_communication_plan_cooperatively(switching):
    for cycle in switching.cycles:
        if cycle["communication"]:
            assert cycle["decision_mode"] == {"E": "cooperative", "O": "cooperative"}
            assert cycle["validity"] == {} and cycle["continuation"] == {}
            assert list(cycle["decision"]["pair"]) in cycle["decision"]["F"]
    assert summary(switching)["continuation_cycles"] == sum(
        not c["communication"] for c in switching.cycles)


def test_failed_validity_plans_independently_and_clears_the_record():
    """A tolerance below the tracking error invalidates the record in the first cycle without
    communication; the cleared record is not checked again."""
    result = run(["communication.on_time=0.1", "communication.off_time=0.4", "scene.T_sim=0.5",
                  "planner.delta_v_y=1e-12", "planner.delta_p_x=1e-12"])
    cycles = result.cycles
    assert cycles[0]["decision_mode"] == {"E": "cooperative", "O": "cooperative"}
    first = cycles[1]
    assert not first["communication"]
    for name in VEHICLES:
        assert first["validity"][name]["valid"] is False and first["validity"][name]["k"] == 1
    assert first["decision_mode"] == {"E": "independent", "O": "independent"}
    assert "own" in first["decision"] and first["continuation"] == {}
    for cycle in cycles[2:]:
        assert cycle["validity"] == {}
        assert cycle["decision_mode"] == {"E": "independent", "O": "independent"}


def test_without_any_communication_every_cycle_plans_independently():
    result = run(["communication.on_time=0.0", "communication.off_time=4.0", "scene.T_sim=0.5"])
    for cycle in result.cycles:
        assert cycle["decision_mode"] == {"E": "independent", "O": "independent"}
        assert cycle["validity"] == {} and cycle["continuation"] == {}


def test_continuation_switched_off_plans_independently_without_communication():
    """planner.continuation = false (comparison runs, team 2026-12-07): no record is checked or
    continued; every cycle without communication plans independently (Sec. 5) and every cycle
    with communication still plans cooperatively."""
    result = run([*SWITCHING, "scene.T_sim=1.2", "planner.continuation=false"])
    assert any(not c["communication"] for c in result.cycles)
    for cycle in result.cycles:
        assert cycle["validity"] == {} and cycle["continuation"] == {}
        expected = "cooperative" if cycle["communication"] else "independent"
        assert cycle["decision_mode"] == {"E": expected, "O": expected}
        if not cycle["communication"]:
            assert "own" in cycle["decision"]
    assert summary(result)["continuation_cycles"] == 0


def test_continuation_switch_does_not_change_runs_with_communication_in_every_cycle():
    """Without cycles lacking communication the switch has no effect."""
    on = run(["scene.T_sim=0.5"])
    off = run(["scene.T_sim=0.5", "planner.continuation=false"])
    np.testing.assert_array_equal(on.planned, off.planned)
    assert [c["decision"] for c in on.cycles] == [c["decision"] for c in off.cycles]


def test_record_expires_after_the_horizon():
    """0 <= k < N: with N = 5 the record of cycle 0 is continued for k = 1..4 only."""
    # T_y_min <= N h (lateral_profile.tex Sec. 3) is required for the short horizon.
    result = run(["communication.on_time=0.1", "communication.off_time=1.0", "scene.T_sim=0.8",
                  "planner.N=5", "planner.k_target=3", "planner.T_y_min=0.5"])
    cycles = result.cycles
    for m in range(1, 5):
        assert cycles[m]["decision_mode"]["E"] == "continuation"
        assert cycles[m]["validity"]["E"]["k"] == m
    assert cycles[5]["validity"]["E"] == {"valid": False, "k": 5, "reason": "horizon"}
    assert cycles[5]["decision_mode"]["E"] == "independent"

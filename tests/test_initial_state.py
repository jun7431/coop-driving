"""Initial-state selection: simulation.tex step 3 and Sec. 2 of fcp.tex, ocp_lane_keeping.tex,
ocp_lane_change.tex."""
import numpy as np
import pytest

from coop.config import load_config
from coop.control import TimedTrajectory
from coop.planners.common import Trajectory
from coop.scene import ObstacleState, VehicleState
from coop.simulation import Planners, select_initial_state


@pytest.fixture(scope="module")
def P():
    return load_config().planner


def ramp(P, t0=0.0):
    """A trajectory whose value at k is easy to read: p_x = 10 k, v_x = 30 + k, p_y = 0.01 k, v_y = 0.02 k."""
    k = np.arange(P.N + 1, dtype=float)
    return TimedTrajectory(t0, Trajectory(P.h, 10 * k, 0.01 * k, 30 + k, np.ones(P.N), 0.02 * k, np.zeros(P.N)))


def measured(p_x, p_y, v_x, v_y):
    return VehicleState(p_x, p_y, 0.0, v_x, v_x=v_x, v_y=v_y)


def test_no_previous_plan_uses_the_measurement(P):
    state = measured(1.0, 2.0, 3.0, 4.0)
    values, source = select_initial_state(state, None, 0.0, P)
    assert values == {"p_x": 1.0, "v_x": 3.0, "p_y": 2.0, "v_y": 4.0}
    assert set(source.values()) == {"measured"}


def test_each_component_is_selected_independently(P):
    """Within delta_q: the previous plan's k = 1 value; beyond it: the measurement."""
    prev = ramp(P)                                  # k = 1: p_x 10, v_x 31, p_y 0.01, v_y 0.02
    state = measured(10.0 + P.delta_p_x, 0.01 + P.delta_p_y + 1e-3, 31.0 - P.delta_v_x, 0.02 - 2 * P.delta_v_y)
    values, source = select_initial_state(state, prev, P.h, P)
    assert source == {"p_x": "previous", "v_x": "previous", "p_y": "measured", "v_y": "measured"}
    assert values["p_x"] == 10.0 and values["v_x"] == 31.0
    assert values["p_y"] == state.p_y and values["v_y"] == state.v_y


def test_kept_trajectory_is_read_at_the_current_time(P):
    """A trajectory started two periods ago is read at k = 2."""
    prev = ramp(P, t0=0.0)
    values, source = select_initial_state(measured(20.0, 0.02, 32.0, 0.04), prev, 2 * P.h, P)
    assert set(source.values()) == {"previous"}
    assert values == {"p_x": 20.0, "v_x": 32.0, "p_y": pytest.approx(0.02), "v_y": pytest.approx(0.04)}


def test_current_time_beyond_the_horizon_uses_the_measurement(P):
    prev = ramp(P, t0=0.0)
    _, source = select_initial_state(measured(0.0, 0.0, 0.0, 0.0), prev, (P.N + 1) * P.h, P)
    assert set(source.values()) == {"measured"}


def test_planners_use_the_selected_state_and_the_measured_lane():
    """Team 2026-12-03: mode and current lane from the measured state; QP start from the selected one."""
    config = load_config()
    planners = Planners(config)
    seen = {}

    def spy(p_x0, v_x0, p_cen, p_des):
        seen.update(p_x0=p_x0, v_x0=v_x0, p_cen=p_cen)
        return []
    planners.fcp.plan = spy
    W = config.scene.W_lane
    state = measured(0.0, W / 2 - 0.05, 30.0, 0.0)          # lane 2, close to lane 1
    selected = {"p_x": 0.3, "v_x": 29.8, "p_y": W / 2 + 0.05, "v_y": 0.0}   # in lane 1
    mode, _ = planners.plan("O", state, [ObstacleState(-500.0, 0.0, 0.0)], selected)
    assert mode.value == "FCP"
    assert seen == {"p_x0": 0.3, "v_x0": 29.8, "p_cen": config.scene.lane_center(2)}


@pytest.mark.parametrize("pattern", [("4.0", "0.0"), ("0.0", "4.0")], ids=["with_v2v", "without_v2v"])
def test_each_vehicle_selects_from_its_own_previous_trajectory(pattern):
    """simulation.tex step 3, with and without communication (team 2026-12-03): components
    taken from the previous plan equal the vehicle's own trajectory tracked over the last
    period, read at k = 1."""
    import warnings

    from coop.simulation import VEHICLES, run_simulation
    on, off = pattern
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        result = run_simulation(load_config([f"communication.on_time={on}",
                                             f"communication.off_time={off}", "scene.T_sim=2.0"]))
    used_previous = False
    for m, cycle in enumerate(result.cycles):
        assert set(cycle["initial_state"]) == set(VEHICLES)
        for i, name in enumerate(VEHICLES):
            start = cycle["initial_state"][name]
            if m == 0:
                assert set(start["source"].values()) == {"measured"}
                continue
            p_x1, p_y1 = result.planned[m - 1][i][1]
            for q, planned in (("p_x", p_x1), ("p_y", p_y1)):
                if start["source"][q] == "previous":
                    used_previous = True
                    assert start["value"][q] == pytest.approx(planned, abs=1e-9)
    assert used_previous

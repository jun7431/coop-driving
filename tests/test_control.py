"""Tracking controller (controller.tex) and the Fallback reference (cooperative_decision_making.tex)."""
import math
from dataclasses import replace

import numpy as np
import pytest

from coop.config import load_config
from coop.control import (
    Polyline,
    TimedTrajectory,
    control,
    longitudinal_reference,
    lookahead,
    pure_pursuit,
)
from coop.cooperation import fallback_trajectory
from coop.planners.common import Trajectory
from coop.scene import VehicleState
from coop.vehicle import step_vehicle


@pytest.fixture(scope="module")
def config():
    return load_config()


def straight(p_x0=0.0, v=30.0, p_y=0.0, N=50, h=0.1):
    k = np.arange(N + 1)
    return Trajectory(h, p_x0 + v * h * k, np.full(N + 1, p_y), np.full(N + 1, v),
                      np.zeros(N), np.zeros(N + 1), np.zeros(N))


def test_lookahead_is_clipped(config):
    ctrl = config.controller
    assert lookahead(0.0, ctrl) == ctrl.pp_min
    assert lookahead(100.0, ctrl) == ctrl.pp_max


def test_path_extension_beyond_the_end(config):
    path = Polyline(np.array([[0.0, 0.0], [10.0, 0.0], [20.0, 10.0]]))
    end = path.arc[-1]
    np.testing.assert_allclose(path.at(end + 5.0), [20.0, 10.0] + 5.0 * np.array([1, 1]) / math.sqrt(2))
    np.testing.assert_allclose(path.at(5.0), [5.0, 0.0])
    point = Polyline(np.array([[3.0, 1.0], [3.0, 1.0]]))            # vehicle at rest
    np.testing.assert_allclose(point.at(4.0), [7.0, 1.0])
    assert pure_pursuit(VehicleState(3.0, 0.0, 0.0, 0.0), point, config.controller, config.vehicle) > 0.0


def test_longitudinal_reference_is_piecewise_constant_acceleration():
    N, h = 3, 0.1
    a = np.array([1.0, -2.0, 0.5])
    v = np.r_[10.0, 10.0 + h * np.cumsum(a)]
    p = np.r_[0.0, np.cumsum(h * v[:-1] + 0.5 * h * h * a)]
    T = Trajectory(h, p, np.zeros(N + 1), v, a, np.zeros(N + 1), np.zeros(N))
    sel = TimedTrajectory(1.0, T)
    p_ref, v_ref, a_ref = longitudinal_reference(sel, 1.0 + 0.13)       # k = 1, tau = 0.03
    assert a_ref == -2.0
    assert v_ref == pytest.approx(v[1] - 2.0 * 0.03)
    assert p_ref == pytest.approx(p[1] + v[1] * 0.03 - 0.03 ** 2)
    assert longitudinal_reference(sel, 1.0 + N * h)[1] == pytest.approx(v[-1])   # end point
    with pytest.raises(ValueError):
        longitudinal_reference(sel, 0.99)
    with pytest.raises(ValueError):
        longitudinal_reference(sel, 1.0 + N * h + 0.01)


def test_feedback_terms_and_input_limits(config):
    ctrl, veh = config.controller, config.vehicle
    sel = TimedTrajectory(0.0, straight(v=30.0))
    behind = control(VehicleState(-1.0, 0.0, 0.0, 29.0), 0.0, sel, ctrl, veh)
    assert behind.a == pytest.approx(ctrl.speed_kp * 1.0 + ctrl.position_kp * 1.0)
    far_behind = control(VehicleState(-100.0, 0.0, 0.0, 0.0), 0.0, sel, ctrl, veh)
    assert far_behind.a > ctrl.accel_scale and far_behind.u[0] == ctrl.accel_scale
    assert far_behind.u[1] == far_behind.delta


def test_fallback_reference(config):
    P = config.planner
    T = fallback_trajectory(5.0, 30.0, 3.6, P)
    k = np.arange(P.N + 1)
    np.testing.assert_allclose(T.v_x, np.maximum(30.0 - k * P.h * P.a_x_max, 0.0), atol=1e-12)
    assert np.all(T.p_y == 3.6) and T.p_x[0] == 5.0
    assert np.all(T.a_x[:49] == pytest.approx(-P.a_x_max)) and T.v_x[-1] == 0.0
    slow = fallback_trajectory(0.0, 0.5, 0.0, P)            # h a_x_max = 0.6 > 0.5: stops in step 0
    assert slow.v_x[1] == 0.0 and slow.a_x[0] == pytest.approx(-5.0)
    assert np.all(slow.v_x[1:] == 0.0) and np.all(np.diff(slow.p_x[1:]) == 0.0)
    rest = fallback_trajectory(0.0, 0.0, 0.0, P)
    assert np.all(rest.v_x == 0.0) and np.all(rest.a_x == 0.0)


def test_tracking_the_fallback_reference_brakes_at_the_limit(config):
    T = fallback_trajectory(0.0, 30.0, 0.0, config.planner)
    command = control(VehicleState(0.0, 0.0, 0.0, 30.0), 0.0, TimedTrajectory(0.0, T), config.controller,
                      config.vehicle)
    assert command.a == pytest.approx(-config.planner.a_x_max)
    assert command.u[0] == pytest.approx(-config.planner.a_x_max)


def test_position_feedback_reduces_a_timing_error(config):
    """Carried over from the removed tracking tests: with k_p = 0 a position error stays
    (e'' + k_v e' = 0); with k_p > 0 it decays."""
    T = straight(v=30.0)
    selected = TimedTrajectory(0.0, T)
    start = VehicleState(-2.0, 0.0, 0.0, 30.0)                   # 2 m behind, right speed

    def final_error(position_kp):
        ctrl = replace(config.controller, position_kp=position_kp)
        state = start
        for i in range(round(T.N * T.h / config.scene.dt_sim)):
            command = control(state, i * config.scene.dt_sim, selected, ctrl, config.vehicle)
            a, delta = command.u
            state = step_vehicle(state, a, delta, config.scene.dt_sim, config.scene.v_max, config.vehicle)
        return abs(T.p_x[-1] - state.p_x)

    assert final_error(0.0) == pytest.approx(2.0, abs=1e-6)
    assert final_error(config.controller.position_kp) < 0.5 * 2.0

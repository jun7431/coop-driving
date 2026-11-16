"""Tracking controller (controller.tex) and the Fallback reference (cooperative_decision_making.tex).

The read-only, stateless and feedforward tests are regression checks of implementation
properties; controller.tex no longer states them (team decision).
"""
import math
import random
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
    steering_limit,
)
from coop.cooperation import fallback_trajectory
from coop.planners.common import Obstacle, Trajectory
from coop.planners.fcp import FcpPlanner
from coop.planners.lane_keeping import LaneKeepingPlanner
from coop.scene import VehicleState
from coop.vehicle import step_vehicle


@pytest.fixture(scope="module")
def config():
    return load_config()


def straight(p_x0=0.0, v=30.0, p_y=0.0, N=50, h=0.1):
    k = np.arange(N + 1)
    return Trajectory(h, p_x0 + v * h * k, np.full(N + 1, p_y), np.full(N + 1, v),
                      np.zeros(N), np.zeros(N + 1), np.zeros(N))


def drive(config, selected, state, gains_off=True):
    """Run the model at dt_sim for the whole trajectory; return the states at every t_k."""
    ctrl = config.controller
    if gains_off:
        ctrl = replace(ctrl, speed_kp=0.0, position_kp=0.0)
    dt, T = config.scene.dt_sim, selected.trajectory
    steps_per_k = round(T.h / dt)
    states = [state]
    for k in range(T.N):
        for i in range(steps_per_k):
            t = selected.t0 + k * T.h + i * dt
            command = control(state, t, selected, ctrl, config.vehicle)
            a, delta = command.u
            state = step_vehicle(state, a, delta, dt, config.scene.v_max, config.vehicle)
        states.append(state)
    return states


@pytest.mark.parametrize("source", ["fcp_A", "fcp_D", "lk"])
def test_feedforward_alone_reproduces_qp_trajectory(config, source):
    """Regression (not stated in docs/): QP dynamics, psi = 0, start on the reference, no saturation
    -> the feedforward alone reproduces (p_x,k, v_x,k) at every t_k."""
    if source.startswith("fcp"):
        cand = {c.label: c for c in FcpPlanner(config).plan(0.0, 30.0, 0.0, 0.0)}[source[-1]]
    else:
        cand = LaneKeepingPlanner(config).plan(0.0, 30.0, 0.0, 3.6, Obstacle(150.0, 0.0, 0.0, 5.0))
    T = cand.trajectory
    states = drive(config, TimedTrajectory(2.0, T), VehicleState(0.0, 0.0, 0.0, 30.0))
    np.testing.assert_allclose([s.p_x for s in states], T.p_x, atol=1e-8)
    np.testing.assert_allclose([s.v for s in states], T.v_x, atol=1e-10)
    assert all(s.p_y == 0.0 and s.psi == 0.0 for s in states)


def test_no_internal_state(config):
    """Regression (not stated in docs/): recorded states replayed in any order give the same commands."""
    selected = TimedTrajectory(0.0, straight(p_y=1.0))
    rng = np.random.default_rng(0)
    queries = [(VehicleState(rng.uniform(-5, 50), rng.uniform(-1, 2), rng.uniform(-0.05, 0.05),
                             rng.uniform(0, 35)), rng.uniform(0, 5)) for _ in range(30)]
    first = [control(s, t, selected, config.controller, config.vehicle) for s, t in queries]
    order = list(range(len(queries)))
    random.Random(1).shuffle(order)
    for i in order:
        again = control(*queries[i], selected, config.controller, config.vehicle)
        assert (again.a, again.delta) == (first[i].a, first[i].delta)


def test_controller_only_reads_the_trajectory(config):
    T = straight(p_y=1.0)
    for array in (T.p_x, T.p_y, T.v_x, T.a_x):
        array.flags.writeable = False              # any write would raise
    control(VehicleState(0.0, 0.0, 0.0, 30.0), 0.05, TimedTrajectory(0.0, T), config.controller,
            config.vehicle)


def test_pure_pursuit_geometry(config):
    ctrl, veh = config.controller, config.vehicle
    path = Polyline(np.column_stack((np.arange(0.0, 200.0, 1.0), np.full(200, 1.0))))
    state = VehicleState(10.0 + veh.l_r, 0.0, 0.0, 3.0)   # rear axle at (10, 0); below delta_lim
    ell = lookahead(3.0, ctrl)
    assert ell == pytest.approx(ctrl.pp_base + ctrl.pp_time * 3.0)
    # Lookahead point g = (10 + ell, 1): y_g = 1, delta = atan(2 L / (ell^2 + 1)) > 0 (turn left).
    expected = math.atan(2.0 * veh.wheelbase / (ell ** 2 + 1.0))
    assert expected < steering_limit(3.0, ctrl, veh)
    assert pure_pursuit(state, path, ctrl, veh) == pytest.approx(expected)
    mirrored = Polyline(path.points * np.array([1.0, -1.0]))
    assert pure_pursuit(state, mirrored, ctrl, veh) == pytest.approx(-expected)
    # Heading toward the path reduces the lateral offset seen from the rear axle.
    turned = replace(state, psi=0.05, v_x=None, v_y=None)
    assert pure_pursuit(turned, path, ctrl, veh) < pure_pursuit(state, path, ctrl, veh)


def test_lookahead_is_clipped(config):
    ctrl = config.controller
    assert lookahead(0.0, ctrl) == ctrl.pp_min
    assert lookahead(100.0, ctrl) == ctrl.pp_max


def test_steering_limit_depends_on_speed(config):
    ctrl, veh = config.controller, config.vehicle
    path = Polyline(np.array([[0.0, 0.0], [0.0, 100.0]]))          # path straight to the left
    # Lookahead point (0, ell) seen from the rear axle at (0, -1), heading +x: raw delta
    # atan(2 L / (ell + 1)) exceeds both limits.
    fast = VehicleState(veh.l_r, -1.0, 0.0, 30.0)
    assert pure_pursuit(fast, path, ctrl, veh) == pytest.approx(
        math.atan(veh.wheelbase * ctrl.a_y_lim / 30.0 ** 2))
    still = VehicleState(veh.l_r, -1.0, 0.0, 0.0)
    assert pure_pursuit(still, path, ctrl, veh) == pytest.approx(ctrl.delta_max)
    creeping = VehicleState(veh.l_r, -1.0, 0.0, 1e-176)            # v^2 underflows to 0
    assert pure_pursuit(creeping, path, ctrl, veh) == pytest.approx(ctrl.delta_max)


def test_path_extension_beyond_the_end(config):
    path = Polyline(np.array([[0.0, 0.0], [10.0, 0.0], [20.0, 10.0]]))
    end = path.arc[-1]
    np.testing.assert_allclose(path.at(end + 5.0), [20.0, 10.0] + 5.0 * np.array([1, 1]) / math.sqrt(2))
    np.testing.assert_allclose(path.at(5.0), [5.0, 0.0])
    point = Polyline(np.array([[3.0, 1.0], [3.0, 1.0]]))            # vehicle at rest
    np.testing.assert_allclose(point.at(4.0), [7.0, 1.0])
    assert pure_pursuit(VehicleState(3.0, 0.0, 0.0, 0.0), point, config.controller, config.vehicle) > 0.0


NOISE = 1e-14       # size of the reversed last segment seen in a Fallback path that ends at rest


def test_rounding_noise_at_rest_does_not_set_the_extension_direction(config):
    """A trajectory that ends at rest repeats its last point up to rounding noise. That
    noise must not become the last segment of P, which sets the extension (Sec. 2)."""
    ctrl, veh = config.controller, config.vehicle
    assert NOISE < ctrl.pp_min_segment
    moving = np.column_stack((np.linspace(0.0, 2.0, 11), np.zeros(11)))       # +x, ends at (2, 0)
    at_rest = np.array([[2.0, 0.0]] * 4 + [[2.0 - NOISE, 0.0]])               # last step points to -x
    clean = Polyline(moving, ctrl.pp_min_segment)
    noisy = Polyline(np.vstack((moving, at_rest)), ctrl.pp_min_segment)
    np.testing.assert_allclose(noisy.at(noisy.arc[-1] + 4.0), [6.0, 0.0])     # extended along +x
    # Rear axle at (1, 0.03): the lookahead point lies beyond the path end, ahead of the vehicle.
    state = VehicleState(1.0 + veh.l_r, 0.03, 0.0, 1.0)
    assert lookahead(state.v, ctrl) > clean.arc[-1]
    assert pure_pursuit(state, noisy, ctrl, veh) == pytest.approx(pure_pursuit(state, clean, ctrl, veh))


def test_control_ignores_rounding_noise_at_the_end_of_a_stopping_trajectory(config):
    ctrl, veh, P = config.controller, config.vehicle, config.planner
    T = fallback_trajectory(0.0, 3.0, 0.0, P)                # at rest well before the horizon
    assert T.v_x[-1] == 0.0 and T.p_x[-1] == T.p_x[-2]
    p_x = T.p_x.copy()
    p_x[-1] -= NOISE
    noisy = replace(T, p_x=p_x)
    state = VehicleState(float(T.p_x[-1]) - 1.0, 0.03, 0.0, 1.0)
    t = 0.5 * P.N * P.h
    expected = control(state, t, TimedTrajectory(0.0, T), ctrl, veh).delta
    assert control(state, t, TimedTrajectory(0.0, noisy), ctrl, veh).delta == pytest.approx(expected)
    assert expected < 0.0                                    # steers back toward the path


def test_path_within_the_threshold_is_a_path_of_zero_length(config):
    """Sec. 2: a path of zero length (vehicle at rest) is extended along +x."""
    eps = config.controller.pp_min_segment
    point = Polyline(np.array([[3.0, 1.0], [3.0 - NOISE, 1.0], [3.0 - 0.5 * eps, 1.0]]), eps)
    assert len(point.points) == 1
    np.testing.assert_allclose(point.at(4.0), [7.0, 1.0])


def test_short_steps_are_merged_and_not_lost(config):
    """Points are dropped by their distance from the last kept point, so a slowly
    advancing path keeps its length up to the threshold and its direction."""
    eps = config.controller.pp_min_segment
    x = 0.4 * eps * np.arange(26)                            # every step is shorter than eps
    path = Polyline(np.column_stack((x, np.zeros(26))), eps)
    assert np.all(path.lengths > eps)
    assert path.arc[-1] == pytest.approx(x[-1], abs=eps)
    np.testing.assert_allclose(path.at(path.arc[-1] + 1.0), [path.points[-1][0] + 1.0, 0.0])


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

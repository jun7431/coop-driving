"""Kinematic bicycle (simulation.tex Sec. 2), steering pure pursuit and input limits
(controller.tex Secs. 1-4), and the heading-aware run checks (simulation.tex Sec. 2)."""
import math

import numpy as np
import pytest

from coop.config import load_config
from coop.control import Polyline, TimedTrajectory, control, pure_pursuit, steering_limit
from coop.planners.common import Trajectory
from coop.scene import ObstacleState, VehicleState, WorldState, contacts, road_departures
from coop.simulation import Planners
from coop.vehicle import physical_inputs, rear_axle, step_vehicle


@pytest.fixture(scope="module")
def config():
    return load_config()


def test_config_has_steering_and_vehicle_geometry(config):
    assert config.controller.delta_max == 0.5
    assert (config.vehicle.wheelbase, config.vehicle.l_r) == (2.8, 1.4)
    with pytest.raises(ValueError):
        load_config(["controller.curv_scale=0.25"])          # removed key
    with pytest.raises(ValueError):
        load_config([f"controller.delta_max={math.pi / 2}"])  # tan(delta) must be finite
    with pytest.raises(ValueError):
        load_config(["vehicle.wheelbase=0.0"])


def test_default_centre_velocity_is_the_zero_steering_one():
    s = VehicleState(0.0, 0.0, 0.2, 10.0)
    assert (s.v_x, s.v_y) == pytest.approx((10.0 * math.cos(0.2), 10.0 * math.sin(0.2)))
    with pytest.raises(ValueError):
        VehicleState(0.0, 0.0, 0.0, 1.0, v_x=1.0)


def test_step_matches_the_midpoint_formulas(config):
    veh = config.vehicle
    L, l_r = veh.wheelbase, veh.l_r
    s = VehicleState(1.0, 2.0, 0.1, 20.0)
    a, delta, dt = 1.5, 0.05, 0.01
    n = step_vehicle(s, a, delta, dt, 40.0, veh)
    v1 = 20.0 + a * dt
    d = 0.5 * (20.0 + v1) * dt
    psi_m, psi1 = 0.1 + d * math.tan(delta) / (2 * L), 0.1 + d * math.tan(delta) / L
    xr, yr = 1.0 - l_r * math.cos(0.1) + d * math.cos(psi_m), 2.0 - l_r * math.sin(0.1) + d * math.sin(psi_m)
    assert (n.v, n.psi) == pytest.approx((v1, psi1))
    assert (n.p_x, n.p_y) == pytest.approx((xr + l_r * math.cos(psi1), yr + l_r * math.sin(psi1)))
    k = l_r / L * math.tan(delta)
    assert (n.v_x, n.v_y) == pytest.approx((v1 * (math.cos(psi1) - k * math.sin(psi1)),
                                            v1 * (math.sin(psi1) + k * math.cos(psi1))))
    assert rear_axle(n, veh) == pytest.approx((xr, yr))


def test_centre_velocity_is_the_rate_of_the_centre_position(config):
    veh, dt = config.vehicle, 1e-4
    s = VehicleState(0.0, 0.0, 0.3, 15.0)
    s = step_vehicle(s, 0.0, 0.2, dt, 40.0, veh)      # sets (v_x, v_y) for delta = 0.2
    n = step_vehicle(s, 0.0, 0.2, dt, 40.0, veh)
    rate = ((n.p_x - s.p_x) / dt, (n.p_y - s.p_y) / dt)
    assert rate == pytest.approx((0.5 * (s.v_x + n.v_x), 0.5 * (s.v_y + n.v_y)), rel=1e-6)


def test_constant_steering_drives_the_rear_axle_on_a_circle(config):
    veh = config.vehicle
    delta = 0.1
    radius = veh.wheelbase / math.tan(delta)
    s = VehicleState(veh.l_r, 0.0, 0.0, 10.0)          # rear axle at the origin
    for _ in range(500):
        s = step_vehicle(s, 0.0, delta, 0.01, 40.0, veh)
        xr, yr = rear_axle(s, veh)
        # The midpoint step is a straight chord of the arc: O(d dpsi^2) per step, ~1e-5 m here.
        assert math.hypot(xr, yr - radius) == pytest.approx(radius, abs=1e-4)


def test_speed_stays_in_bounds(config):
    veh = config.vehicle
    assert step_vehicle(VehicleState(0, 0, 0, 0.01), -6.0, 0.3, 0.01, 40.0, veh).v == 0.0
    assert step_vehicle(VehicleState(0, 0, 0, 39.99), 6.0, 0.0, 0.01, 40.0, veh).v == 40.0


def test_input_limits_clip_only_the_acceleration(config):
    ctrl = config.controller
    assert physical_inputs(10.0, 0.3, ctrl) == (ctrl.accel_scale, 0.3)
    assert physical_inputs(-10.0, -0.3, ctrl) == (-ctrl.accel_scale, -0.3)
    with pytest.raises(ValueError):
        physical_inputs(float("nan"), 0.0, ctrl)


def test_steering_limit_bounds_the_lateral_acceleration(config):
    ctrl, veh = config.controller, config.vehicle
    assert steering_limit(0.0, ctrl, veh) == ctrl.delta_max
    assert steering_limit(1e-176, ctrl, veh) == ctrl.delta_max     # v^2 underflows to 0
    for v in (1.0, 5.0, 10.0, 30.0, 40.0):
        limit = steering_limit(v, ctrl, veh)
        assert limit <= ctrl.delta_max
        assert v * v * math.tan(limit) / veh.wheelbase <= ctrl.a_y_lim + 1e-9
    assert steering_limit(30.0, ctrl, veh) == pytest.approx(math.atan(veh.wheelbase * ctrl.a_y_lim / 900.0))


def test_pure_pursuit_steers_the_rear_axle(config):
    ctrl, veh = config.controller, config.vehicle
    path = Polyline(np.array([[-50.0, 1.0], [200.0, 1.0]]))
    # Rear axle at (0, 0), heading +x, slow enough that delta_lim is inactive.
    state = VehicleState(veh.l_r, 0.0, 0.0, 2.0)
    ell = float(np.clip(ctrl.pp_base + ctrl.pp_time * 2.0, ctrl.pp_min, ctrl.pp_max))
    expected = math.atan(2 * veh.wheelbase * 1.0 / (ell ** 2 + 1.0))
    assert expected < steering_limit(2.0, ctrl, veh)
    assert pure_pursuit(state, path, ctrl, veh) == pytest.approx(expected)
    # The rear axle, not the centre, is projected: rear axle on the path -> no steering.
    on_path = VehicleState(veh.l_r, 1.0, 0.0, 2.0)
    assert pure_pursuit(on_path, path, ctrl, veh) == pytest.approx(0.0, abs=1e-12)
    # Fast: clipped to delta_lim.
    fast = VehicleState(veh.l_r, -5.0, 0.0, 30.0)
    assert pure_pursuit(fast, path, ctrl, veh) == pytest.approx(steering_limit(30.0, ctrl, veh))


def test_longitudinal_feedback_uses_the_centre_velocity(config):
    ctrl, veh = config.controller, config.vehicle
    N, h = 50, 0.1
    k = np.arange(N + 1)
    T = Trajectory(h, 30.0 * h * k, np.zeros(N + 1), np.full(N + 1, 30.0), np.zeros(N),
                   np.zeros(N + 1), np.zeros(N))
    state = VehicleState(0.0, 0.0, 0.0, 30.0, v_x=29.0, v_y=0.5)
    cmd = control(state, 0.0, TimedTrajectory(0.0, T), ctrl, veh)
    assert cmd.a == pytest.approx(ctrl.speed_kp * (30.0 - 29.0))
    assert cmd.u[1] == cmd.delta


def test_planner_initial_values_are_the_measured_centre_velocity(config, monkeypatch):
    planners = Planners(config)
    seen = {}

    def spy(p_x0, v_x0, p_cen, p_des, lateral):
        seen["v_x0"] = v_x0
        return []
    monkeypatch.setattr(planners.fcp, "plan", spy)
    state = VehicleState(0.0, 0.0, 0.0, 30.0, v_x=29.5, v_y=0.3)
    planners.plan("O", state, [ObstacleState(-500.0, 0.0, 0.0)])
    assert seen["v_x0"] == 29.5


def _world(E, O, S=ObstacleState(1000.0, -3.6, 0.0)):
    return WorldState(0.0, E, O, S)


def test_contact_uses_rotated_bodies(config):
    scene = config.scene
    L, W = scene.L_E, scene.W_E
    E = VehicleState(0.0, 0.0, 0.0, 0.0)
    gap = W + 0.1                                     # axis-aligned bodies are apart
    assert contacts(_world(E, VehicleState(0.0, gap, 0.0, 0.0)), scene) == []
    # Rotating O by 0.3 rad swings its corners down by about L/2 sin(0.3) > 0.1 m.
    assert contacts(_world(E, VehicleState(0.0, gap, 0.3, 0.0)), scene) == [("E", "O")]
    # Touching counts; S is never rotated.
    touching = _world(E, VehicleState(-100.0, 0.0, 0.0, 0.0), ObstacleState(L, 0.0, 0.0))
    assert contacts(touching, scene) == [("E", "S")]


def test_road_departure_accounts_for_heading(config):
    scene = config.scene
    far = VehicleState(-100.0, 0.0, 0.0, 0.0)
    psi = 0.1
    reach = 0.5 * (scene.L_E * math.sin(psi) + scene.W_E * math.cos(psi))
    edge = 1.5 * scene.W_lane - reach
    assert road_departures(_world(VehicleState(0.0, edge - 1e-9, psi, 0.0), far), scene) == []
    assert road_departures(_world(VehicleState(0.0, edge + 1e-9, psi, 0.0), far), scene) == ["E"]
    assert road_departures(_world(VehicleState(0.0, -(edge + 1e-9), -psi, 0.0), far), scene) == ["E"]

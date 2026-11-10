"""Geometry/model consistency, profile physics and closed-loop demo behavior."""
from dataclasses import replace
import math

import numpy as np
import pytest

from coop.planning import SelectedReferences, plan_once
from coop.replanning import ReplanningController
from coop.tracking import (ReferencePath, SpeedProfile, TrackingController,
                                TrackingReferences, normalize_inputs, pure_pursuit_curvature)
from coop.v3_env import V3Env, VehicleState
from coop.v3_rollout import run_simulation
from coop.v3_scene import DEFAULT_CONFIG, configure_all, configure_replanning


@pytest.mark.ai_expected
@pytest.mark.parametrize("initial,target", [(35, 20), (20, 35), (20, 20), (20, 19.5)])
def test_speed_profile_is_smooth_bounded_and_reaches_target(initial, target):
    profile = SpeedProfile(initial, target, limit=2, ramp_time=1)
    time = np.linspace(0, max(profile.duration, 1), 10001)
    speed, acceleration = profile.sample(time)
    assert speed[0] == initial
    assert speed[-1] == target
    assert acceleration[0] == 0 and acceleration[-1] == 0
    assert np.max(np.abs(acceleration)) <= 2 + 1e-12
    integrated_change = np.sum((acceleration[:-1] + acceleration[1:]) * np.diff(time) / 2)
    assert integrated_change == pytest.approx(target - initial, abs=1e-6)
    if target != initial:
        assert np.all(np.diff(speed) * np.sign(target - initial) >= -1e-12)
        for boundary in (profile.ramp, profile.duration - profile.ramp, profile.duration):
            left = float(profile.sample(boundary - 1e-7)[1])
            right = float(profile.sample(boundary + 1e-7)[1])
            assert abs(left - right) < 1e-5


@pytest.mark.ai_expected
@pytest.mark.parametrize("heading", [0, math.pi / 2])
def test_pure_pursuit_circle_uses_model_center_without_axle_offset(heading):
    _, config = configure_all(["randomization.enabled=false"])
    lookahead = math.sqrt(40)
    config = replace(config, pp_base=lookahead, pp_time=0, pp_min=lookahead, pp_max=lookahead)
    center = np.array([12.0, 7.0])
    rotate = np.array([[math.cos(heading), -math.sin(heading)],
                       [math.sin(heading), math.cos(heading)]])
    # (6,2) lies on a radius-10 circle tangent to the model heading at its center pose.
    points = np.array([[0, 0], [6, 2]]) @ rotate.T + center
    car = VehicleState("V1", *center, heading, 10, 4.5, 1.8)
    assert pure_pursuit_curvature(car, ReferencePath(points), config) == pytest.approx(0.1)


@pytest.mark.ai_expected
def test_physical_inputs_are_scaled_clipped_and_applied_by_existing_model():
    scene, _ = configure_all(["randomization.enabled=false"])
    normalized = normalize_inputs([[3, 0.125], [-12, -1]], scene)
    np.testing.assert_allclose(normalized, [[0.5, 0.5], [-1, -1]])
    result = V3Env(scene).step(normalized)
    np.testing.assert_allclose(result.inputs, [[3, 0.125], [-6, -0.25]])


@pytest.mark.ai_expected
def test_lane_change_reference_uses_total_center_speed_and_smooth_endpoints():
    scene, config = configure_all(["randomization.enabled=false"])
    ref = TrackingReferences(scene, config, "lane-change").vehicles[0]
    end = round(config.lane_change_time / scene.dt_sim)
    assert ref.states[0, 1] == scene.lane_d(scene.lane1)
    assert ref.states[end, 1] == scene.lane_d(config.target_lane)
    assert ref.states[0, 2] == 0 and ref.states[end, 2] == 0
    geometric_speed = np.linalg.norm(np.diff(ref.states[:end + 1, :2], axis=0), axis=1) / scene.dt_sim
    np.testing.assert_allclose(geometric_speed, config.v1_target_speed, atol=1e-3)
    assert ref.states[end, 0] - scene.s1 < config.v1_target_speed * config.lane_change_time


def test_controller_reacts_to_current_speed_and_lateral_state():
    scene, config = configure_all(["randomization.enabled=false"])
    references = TrackingReferences(scene, config, "combined")
    controller = TrackingController(references)
    state = V3Env(scene).get_state()
    # Place both vehicles at their reference s so the position term stays unsaturated.
    s1, s2 = (float(vehicle.at_time(12)[0]) for vehicle in references.vehicles)
    v1 = replace(state.vehicles[0], s=s1, d=scene.lane_d(config.target_lane), v=config.v1_target_speed)
    v2 = replace(state.vehicles[1], s=s2, v=config.v2_target_speed)
    state = replace(state, step=1200, time=12, vehicles=(v1, v2))
    nominal = controller(state)
    perturbed = controller(replace(state, vehicles=(replace(v1, d=v1.d + 0.2, v=v1.v - 1), v2)))
    assert perturbed[0, 0] > nominal[0, 0]  # accelerate toward target speed
    assert perturbed[0, 1] < nominal[0, 1]  # steer right toward lane center
    np.testing.assert_array_equal(perturbed[1], nominal[1])


def test_position_term_accelerates_when_behind_reference_and_is_off_at_zero_gain():
    scene, config = configure_all(["randomization.enabled=false"])
    state = V3Env(scene).get_state()
    commands = {}
    for gain in (config.position_kp, 0.0):
        references = TrackingReferences(scene, replace(config, position_kp=gain), "combined")
        s1, s2 = (float(vehicle.at_time(12)[0]) for vehicle in references.vehicles)
        v1 = replace(state.vehicles[0], s=s1, d=scene.lane_d(config.target_lane), v=config.v1_target_speed)
        v2 = replace(state.vehicles[1], s=s2, v=config.v2_target_speed)
        on_reference = replace(state, step=1200, time=12, vehicles=(v1, v2))
        behind = replace(on_reference, vehicles=(replace(v1, s=s1 - 2.0), v2))
        controller = TrackingController(references)
        commands[gain] = controller(on_reference), controller(behind)
    nominal, behind = commands[config.position_kp]
    assert behind[0, 0] > nominal[0, 0]  # behind its reference s: more acceleration
    np.testing.assert_array_equal(behind[1], nominal[1])  # the other vehicle is unaffected
    nominal, behind = commands[0.0]
    assert behind[0, 0] == nominal[0, 0]  # zero gain: the s offset does not change acceleration


@pytest.mark.parametrize("mode", ["plan", "replan"])
def test_position_feedback_reduces_max_s_tracking_error_in_the_same_scene(mode):
    """Relative comparison only (team decision 2026-11-10): no numeric threshold."""
    scene, tracking, planning, rolling = configure_replanning(["randomization.enabled=false"])
    errors = {}
    for gain in (tracking.position_kp, 0.0):
        config = replace(tracking, position_kp=gain)
        env = V3Env(scene)
        if mode == "plan":
            references = SelectedReferences(scene, config, plan_once(scene, config, planning, env.get_state()))
            result = run_simulation(env, TrackingController(references))
            references.compare(result)
        else:
            controller = ReplanningController(scene, config, planning, rolling)
            result = run_simulation(env, controller, observer=controller.observe)
            controller.compare(result)
        errors[gain] = np.abs(result.arrays["s_error"]).max(axis=0)
    assert np.all(errors[tracking.position_kp] < errors[0.0])


@pytest.mark.ai_expected
@pytest.mark.parametrize("mode", ["lane-change", "slowdown", "combined"])
def test_closed_loop_behaviors_and_runtime_judges(mode):
    scene, config = configure_all(["randomization.enabled=false"])
    # Exact speed holds below are for the speed-feedback law alone (team decision 2026-11-10);
    # the position term trades tiny speed deviations for s tracking and is tested separately.
    config = replace(config, position_kp=0.0)
    if mode == "slowdown":
        scene = replace(scene, v1=0)
    references = TrackingReferences(scene, config, mode)
    result = run_simulation(V3Env(scene), TrackingController(references))
    references.compare(result)
    assert result.metrics["duration"] == scene.T_demo
    assert not result.metrics["collision"] and not result.metrics["offroad"]
    assert result.metrics["tracking"]["reference_complete"]
    assert np.max(np.abs(result.arrays["actions"])) <= 1
    if mode in ("lane-change", "combined"):
        final = result.final_state.vehicles[0]
        half_lateral_extent = (abs(math.sin(final.yaw)) * final.length
                               + abs(math.cos(final.yaw)) * final.width) / 2
        assert abs(final.d - scene.lane_d(config.target_lane)) + half_lateral_extent < scene.W / 2
        assert np.all(result.arrays["vehicles"][:, 0, 3] == config.v1_target_speed)
    else:
        assert result.final_state.vehicles[0] == result.initial_state.vehicles[0]
    if mode in ("slowdown", "combined"):
        after = result.arrays["time"] >= references.vehicles[1].profile.duration + 2
        np.testing.assert_allclose(result.arrays["vehicles"][after, 1, 3], config.v2_target_speed, atol=1e-3)
    assert result.arrays["path_error"].shape == result.arrays["vehicles"].shape[:2]
    assert {"score", "return"}.isdisjoint(result.metrics)


@pytest.mark.ai_expected
def test_legacy_scene_file_and_tracking_overrides_remain_supported(tmp_path):
    path = tmp_path / "old_scene.toml"
    path.write_text(DEFAULT_CONFIG.read_text().split("[tracking]")[0])
    scene, tracking = configure_all(["randomization.enabled=false", "v1=0", "tracking.speed_kp=2"], path)
    assert scene.v1 == 0
    assert tracking.speed_kp == 2
    assert tracking.v2_target_speed == 20


@pytest.mark.parametrize("assignment", ["tracking.typo=1", "tracking.decel=0",
                                       "tracking.pp_min=100", "tracking.speed_kp=-1",
                                       "tracking.position_kp=-1"])
def test_invalid_tracking_settings_are_rejected(assignment):
    with pytest.raises(ValueError):
        configure_all(["randomization.enabled=false", assignment])

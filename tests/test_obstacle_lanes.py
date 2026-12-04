"""scenario.tex Sec. 3, obstacle lane assignment (delta_lane): "ahead", the planning mode and
the lane-change obstacle classes (ocp_lane_change.tex Sec. 1)."""
import numpy as np
import pytest

from coop.config import load_config
from coop.planners.common import Obstacle
from coop.planners.lane_change import LaneChangePlanner
from coop.scene import Mode, ObstacleState, VehicleState, is_ahead, obstacle_lanes, planning_mode


@pytest.fixture(scope="module")
def config():
    return load_config()


def test_lane_set_adds_the_neighbour_lane_from_delta_lane_on(config):
    scene, delta = config.scene, config.planner.delta_lane
    W = scene.W_lane
    assert obstacle_lanes(0.0, scene, delta) == {2}
    assert obstacle_lanes(np.nextafter(delta, 0.0), scene, delta) == {2}
    assert obstacle_lanes(delta, scene, delta) == {1, 2}          # boundary contact included
    assert obstacle_lanes(-delta, scene, delta) == {2, 3}
    assert obstacle_lanes(W / 2, scene, delta) == {1, 2}
    assert obstacle_lanes(W, scene, delta) == {1}
    for p_y in np.linspace(-1.5 * W, 1.5 * W, 301):
        lanes = obstacle_lanes(p_y, scene, delta)
        assert 1 <= len(lanes) <= 2


def test_obstacle_straddling_into_the_own_lane_is_ahead(config):
    scene, delta = config.scene, config.planner.delta_lane
    in_lane_1 = VehicleState(0.0, scene.lane_center(1), 0.0, 30.0)
    straddling = ObstacleState(50.0, scene.lane_center(2) + delta, 20.0)
    centred = ObstacleState(50.0, scene.lane_center(2) + 0.5 * delta, 20.0)
    assert is_ahead(in_lane_1, straddling, scene, delta)
    assert not is_ahead(in_lane_1, centred, scene, delta)
    assert planning_mode(in_lane_1, [straddling], scene, delta) is Mode.OAP
    assert planning_mode(in_lane_1, [centred], scene, delta) is Mode.FCP


def test_lane_change_sees_a_straddling_obstacle_in_both_lanes(config):
    """ocp_lane_change.tex Sec. 1: one virtual obstacle per assigned lane that is current or target."""
    scene, delta = config.scene, config.planner.delta_lane
    planner = LaneChangePlanner(config)
    straddling = Obstacle(60.0, scene.lane_center(2) + delta, 20.0, scene.L_S)
    sigma, p_cen, p_tar, *_, centre, target = planner.setup("L", scene.lane_center(2), [straddling])
    assert centre == [straddling] and target == [straddling]
    *_, centre, target = planner.setup("R", scene.lane_center(2), [straddling])
    assert centre == [straddling] and target == []

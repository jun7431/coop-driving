"""The s-t gap bands must agree with the feasibility gap check they visualize."""
import numpy as np
import pytest

from coop.feasibility import PAIR_IDS, check_trajectories, pair_gap
from coop.planning import plan_once
from coop.st_viz import lane_st_bands
from coop.v3_env import V3Env
from coop.v3_scene import configure_pipeline


@pytest.mark.parametrize("pair", [("progress", "progress"), ("yield", "progress"), ("progress", "yield")])
def test_band_entry_matches_pair_gap_violation_and_lane_sharing(pair):
    scene, tracking, planning = configure_pipeline(["randomization.enabled=false"])
    world = V3Env(scene).get_state()
    plan = plan_once(scene, tracking, planning, world)
    by_sender = {message.sender: message for message in plan.messages}
    states = np.stack([next(c for c in by_sender[name].candidates if c.id == cid).states
                       for name, cid in zip(("V1", "V2"), pair)], axis=1)
    accident = [world.accident.s, world.accident.d, world.accident.yaw, world.accident.v]
    sizes = [(car.length, car.width) for car in (*world.vehicles, world.accident)]
    actors, _, _, bands = lane_st_bands(states, accident, sizes, world.road, planning)
    report = check_trajectories(plan.time, states, world, scene, planning).report["constraints"]
    for (i, j), pair_id in zip(((0, 1), (0, 2), (1, 2)), PAIR_IDS):
        gap, required, shared = pair_gap(actors[:, i], actors[:, j], sizes[i], sizes[j], world.road, planning)
        lanes = [bands[pair_id, lane] for lane in range(len(world.road.lane_centers))]
        active = np.any([band["active"] for band in lanes], axis=0)
        inside = np.any([band["active"] & (band["follower_front"] - band["low"] > 1e-9) for band in lanes], axis=0)
        np.testing.assert_array_equal(active, shared)
        np.testing.assert_array_equal(inside, shared & (gap - required < -1e-9))
        first = report[f"safety_gap:{pair_id}"]["first_violation_time"]
        assert first == (plan.time[np.flatnonzero(inside)[0]] if inside.any() else None)

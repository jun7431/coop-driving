"""Regression checks for the simulator's public equations and episode behavior."""
import math

import numpy as np
import pytest
import torch

from coopmerge.sim import SimConfig
from coopmerge.sim.geometry import obb_overlap
from coopmerge.sim.judges import offroad_judge
from coopmerge.sim.obs import obs_dim


@pytest.mark.ai_expected
def test_configuration_preserves_student_kit_interface(sim_cfg):
    assert SimConfig.from_dict(sim_cfg.to_dict()).to_dict() == sim_cfg.to_dict()
    assert obs_dim(sim_cfg) == 271
    assert (sim_cfg.dt, sim_cfg.action.accel_scale, sim_cfg.action.curv_scale,
            sim_cfg.action.v_max) == (0.1, 6.0, 0.25, 30.0)


@pytest.mark.ai_expected
def test_simulator_step_matches_documented_equations(make_env, sim_cfg):
    env = make_env()
    x, y, yaw, v = (float(getattr(env, k)[0]) for k in ("x", "y", "yaw", "v"))
    u = torch.tensor([[0.5, -0.4]])
    env.step(u)
    a, kappa = 0.5 * sim_cfg.action.accel_scale, -0.4 * sim_cfg.action.curv_scale
    v2 = min(max(v + a * sim_cfg.dt, 0.0), sim_cfg.action.v_max)
    distance = 0.5 * (v + v2) * sim_cfg.dt
    assert float(env.v[0]) == pytest.approx(v2, abs=1e-5)
    assert float(env.x[0]) == pytest.approx(x + distance * math.cos(yaw + kappa * distance / 2), abs=1e-5)
    assert float(env.y[0]) == pytest.approx(y + distance * math.sin(yaw + kappa * distance / 2), abs=1e-5)
    assert float(env.yaw[0]) == pytest.approx(yaw + kappa * distance, abs=1e-5)


def test_collision_and_offroad_geometry_remain_active(make_env):
    env = make_env()
    values = [torch.tensor(float(v)) for v in (0, 0, 0, 4, 2, 3, 0, 0, 4, 2)]
    assert bool(obb_overlap(*values))
    assert not bool(offroad_judge(env.bank, env.sc, env.x, env.y, env.yaw,
                                 env.bank.ego_size[:, 0], env.bank.ego_size[:, 1])[0])
    assert bool(offroad_judge(env.bank, env.sc, env.x, env.y + 30, env.yaw,
                             env.bank.ego_size[:, 0], env.bank.ego_size[:, 1])[0])


@pytest.mark.ai_expected
def test_episode_freezes_after_first_failure(make_env):
    env = make_env(obstacle_x=5.0)
    _, _, done, info = env.step(torch.zeros(1, 2))
    assert bool(done[0])
    assert bool(info["episode"]["collision"][0])
    assert bool(info["episode"]["at_fault"][0])
    assert float(info["episode"]["score"][0]) == 0.0
    before = torch.stack([env.x, env.y, env.yaw, env.v, env.t], -1).clone()
    env.step(torch.ones(1, 2))
    after = torch.stack([env.x, env.y, env.yaw, env.v, env.t], -1)
    assert torch.equal(before, after)


@pytest.mark.ai_expected
def test_straight_log_replay_finishes_cleanly(make_env):
    env = make_env(steps=11)
    episode = None
    while bool(env.alive.any()):
        _, _, _, info = env.step(env.expert_action())
        episode = info.get("episode", episode)
    assert episode is not None
    assert not bool(episode["collision"][0])
    assert not bool(episode["offroad"][0])
    assert float(episode["progress_ratio"][0]) == pytest.approx(1.0, abs=1e-5)
    assert np.isfinite(float(episode["ade"][0]))

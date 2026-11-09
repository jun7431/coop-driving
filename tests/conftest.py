"""Small self-contained road scenes; no supplied dataset or checkpoint is needed."""
import numpy as np
import pytest
import torch

from coopmerge.sim import SimConfig, VecEnv
from coopmerge.sim.data import ScenarioBank
from coopmerge.sim.scenario import ScenarioProc


@pytest.fixture(scope="session", autouse=True)
def cpu_threads():
    previous = torch.get_num_threads()
    torch.set_num_threads(1)
    yield
    torch.set_num_threads(previous)


@pytest.fixture
def sim_cfg():
    return SimConfig()


@pytest.fixture
def make_env(sim_cfg):
    def factory(speed=8.0, obstacle_x=None, steps=61):
        route = np.column_stack((np.arange(0.0, 150.5, 0.5), np.zeros(301)))
        ego = np.zeros((steps, 4), np.float32)
        ego[:, 0] = np.arange(steps) * sim_cfg.dt * speed
        ego[:, 3] = speed
        agents = np.zeros((1, steps, 5), np.float32)
        if obstacle_x is not None:
            agents[0, :, 0] = obstacle_x
        data = {
            "meta": {"token": "straight", "scenario_type": "test", "dt": sim_cfg.dt},
            "ego": ego,
            "ego_size": np.array([4.6, 2.0], np.float32),
            "route": route,
            "agents": agents,
            "agents_valid": np.full((1, steps), obstacle_x is not None, bool),
            "agents_size": np.array([[4.6, 2.0]], np.float32),
            "agents_type": np.zeros(1, np.int64),
            "lanes": route[None],
            "lanes_len": np.array([len(route)]),
            "drivable": np.full((120, 800), 2, np.uint8),
            "raster_origin": np.array([-20.0, -15.0]),
            "raster_res": np.array(0.25),
        }
        bank = ScenarioBank([ScenarioProc(data, sim_cfg)], sim_cfg)
        return VecEnv(bank, sim_cfg, scenario_ids=[0], auto_reset=False)

    return factory

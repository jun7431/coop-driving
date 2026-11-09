"""The v3 initial scene, using the existing Kit simulator for a constant-speed demo.

This module defines the road and actors only. Candidate generation, negotiation
and tracking are separate future work; no expert controller is used here.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace
import math

import numpy as np

from .sim import ActionConfig, SimConfig
from .sim.data import ScenarioBank
from .sim.scenario import ROUTE_DS, ScenarioProc


@dataclass(frozen=True)
class SceneConfig:
    v1: float = 30.0       # team: v3 section 2
    D_acc: float = 300.0   # team
    D_turn: float = 2000.0 # team
    D_2: float = 100.0     # team
    v2: float = 35.0       # team
    W: float = 3.5        # PROVISIONAL: v3 section 2
    L_veh: float = 4.5    # PROVISIONAL: v3 section 2
    W_veh: float = 1.8    # PROVISIONAL: drawing and collision footprint
    dt_sim: float = 0.01  # PROVISIONAL: v3 section 2
    T_demo: float = 15.0  # PROVISIONAL: display duration, not the planning horizon
    raster_res: float = 0.25 # PROVISIONAL: original Kit map resolution
    map_margin: float = 50.0 # PROVISIONAL: map padding around all actors

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{field.name} must be a finite positive number")
        if self.W_veh >= self.W:
            raise ValueError("W_veh must be smaller than W")
        if self.D_acc <= self.L_veh or self.D_2 <= self.L_veh:
            raise ValueError("D_acc and D_2 must exceed L_veh")
        if self.D_turn <= self.D_acc:
            raise ValueError("D_turn must be beyond D_acc")
        if not math.isclose(round(self.T_demo / self.dt_sim) * self.dt_sim, self.T_demo):
            raise ValueError("T_demo must be a multiple of dt_sim")

    def to_dict(self):
        return asdict(self)


def configure(overrides: list[str]) -> SceneConfig:
    """Apply named scalar --set overrides; misspelled keys are rejected."""
    known = {field.name for field in fields(SceneConfig)}
    values = {}
    for assignment in overrides:
        name, separator, raw = assignment.partition("=")
        if not separator or name not in known:
            raise ValueError(f"Unknown or invalid parameter: {assignment!r}. Known: {', '.join(sorted(known))}")
        values[name] = float(raw)
    return replace(SceneConfig(), **values)


def build_scene(scene: SceneConfig):
    """Build exactly three lanes, V1, V2 and one stationary accident vehicle.

    Lane k has d=(2-k)*W. V1 is controlled by compute_action; V2's current
    demonstration motion is constant-velocity replay at v2, without clipping
    to the original Kit's default 30 m/s. The episode ends at first failure.
    """
    cfg = SimConfig(dt=scene.dt_sim)
    cfg.action = ActionConfig(v_max=max(cfg.action.v_max, scene.v1, scene.v2))
    time = np.arange(round(scene.T_demo / scene.dt_sim) + 1, dtype=np.float64) * scene.dt_sim
    count = len(time)
    ego = np.zeros((count, 4), np.float32)
    ego[:, 0] = scene.v1 * time
    ego[:, 3] = scene.v1
    agents = np.zeros((2, count, 5), np.float32)
    agents[0, :, 0] = -scene.D_2 + scene.v2 * time
    agents[0, :, 1] = scene.W
    agents[0, :, 3] = scene.v2
    agents[1, :, 0] = scene.D_acc

    left = -scene.D_2 - scene.map_margin
    right = max(scene.D_acc, scene.v1 * scene.T_demo,
                -scene.D_2 + scene.v2 * scene.T_demo) + scene.map_margin
    bottom = -1.5 * scene.W - scene.map_margin / 10
    top = -bottom
    height = math.ceil((top - bottom) / scene.raster_res) + 1
    width = math.ceil((right - left) / scene.raster_res) + 1
    y = bottom + np.arange(height) * scene.raster_res
    raster = np.zeros((height, width), np.uint8)
    raster[np.abs(y) <= 1.5 * scene.W] = 2
    longitudinal = np.arange(0, right + ROUTE_DS, ROUTE_DS)
    route = np.column_stack((longitudinal, np.zeros_like(longitudinal)))
    lane_s = np.array([left, right])
    lanes = np.array([np.column_stack((lane_s, np.full(2, (2 - lane) * scene.W)))
                      for lane in (1, 2, 3)], np.float32)
    data = {
        "meta": {"token": "v3_initial_velocity", "scenario_type": "v3_two_vehicle_initial",
                 "dt": scene.dt_sim, "parameters": scene.to_dict(),
                 "lane_count": 3, "actor_order": ["V2", "accident"],
                 "controller": "constant initial velocity", "negotiation": "not implemented"},
        "ego": ego, "ego_size": np.array([scene.L_veh, scene.W_veh], np.float32),
        "route": route, "agents": agents,
        "agents_valid": np.ones((2, count), bool),
        "agents_size": np.array([[scene.L_veh, scene.W_veh]] * 2, np.float32),
        "agents_type": np.array([0, 3], np.int64),
        "lanes": lanes, "lanes_len": np.array([2, 2, 2]),
        "drivable": raster, "raster_origin": np.array([left, bottom]),
        "raster_res": np.array(scene.raster_res),
    }
    return ScenarioBank([ScenarioProc(data, cfg)], cfg), cfg

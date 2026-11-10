"""Two independently controlled vehicles; no replay, reward or future trajectory.

Motion equations match sim.env.VecEnv (box-center acceleration/curvature model).
Only static road geometry uses a Kit raster adapter; no ScenarioBank is created.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from types import SimpleNamespace

import numpy as np
import torch

from .sim.geometry import obb_overlap
from .sim.judges import offroad_judge
from .sim.scenario import dilate
from .v3_scene import SceneConfig, sample_scene


VEHICLE_IDS = ("V1", "V2")


@dataclass(frozen=True)
class VehicleState:
    id: str
    s: float
    d: float
    yaw: float
    v: float
    length: float
    width: float


@dataclass(frozen=True)
class RoadState:
    lane_centers: tuple[float, float, float]  # lanes 1, 2, 3
    lane_width: float
    s_min: float
    s_max: float
    d_min: float
    d_max: float
    turn_s: float


@dataclass(frozen=True)
class WorldState:
    """Immutable current observation in world coordinates; no logs or references.

    All actors are available regardless of distance. Lane occupancy during a lane
    change is intentionally not assigned here; planners must define that rule.
    """
    step: int
    time: float
    vehicles: tuple[VehicleState, VehicleState]
    accident: VehicleState
    road: RoadState

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class StepResult:
    state: WorldState
    requested_actions: np.ndarray  # (2, 2), V1/V2 x normalized acceleration/curvature
    actions: np.ndarray            # clipped normalized actions
    inputs: np.ndarray             # scaled acceleration command [m/s^2], curvature [1/m]
    effective_acceleration: np.ndarray  # (v_next - v_previous) / dt, after speed clipping
    collisions: tuple[tuple[str, str], ...]
    offroad: tuple[str, ...]
    done: bool


class V3Env:
    def __init__(self, scene: SceneConfig):
        self.base_scene = scene
        scene, self.randomization_seed = sample_scene(scene)
        self.scene = scene
        self._states = torch.tensor([
            [scene.s1, scene.lane_d(scene.lane1), scene.yaw1, scene.v1],
            [scene.s2, scene.lane_d(scene.lane2), scene.yaw2, scene.v2],
        ], dtype=torch.float32)
        self._accident = torch.tensor([
            scene.accident_s, scene.lane_d(scene.accident_lane), scene.accident_yaw, 0.0,
        ], dtype=torch.float32)
        self._road = RoadState(
            lane_centers=tuple(scene.lane_d(lane) for lane in (1, 2, 3)),
            lane_width=scene.W,
            s_min=min(scene.s1, scene.s2, scene.accident_s, scene.turn_s) - scene.map_margin,
            s_max=max(scene.s1, scene.s2, scene.accident_s, scene.turn_s)
                  + scene.v_max * scene.T_demo + scene.map_margin,
            d_min=-1.5 * scene.W, d_max=1.5 * scene.W, turn_s=scene.turn_s,
        )
        self._road_bank = self._make_road_bank()
        self.steps = 0
        self.max_steps = round(scene.T_demo / scene.dt_sim)
        self.collisions, self.offroad = self._diagnostics()
        self.done = self._is_done()

    def _make_road_bank(self):
        """Static adapter for the unchanged Kit off-road raster test."""
        c, road = self.scene, self._road
        bottom = road.d_min - c.map_margin / 10
        top = road.d_max + c.map_margin / 10
        height = math.ceil((top - bottom) / c.raster_res) + 1
        width = math.ceil((road.s_max - road.s_min) / c.raster_res) + 1
        y = bottom + np.arange(height) * c.raster_res
        mask = np.broadcast_to(((y >= road.d_min) & (y <= road.d_max))[:, None], (height, width)).copy()
        return SimpleNamespace(
            drivable=torch.from_numpy(mask[None]),
            drivable_tol=torch.from_numpy(dilate(mask, c.offroad_tol_px)[None]),
            raster_origin=torch.tensor([[road.s_min, bottom]], dtype=torch.float32),
            raster_res=torch.tensor([c.raster_res]), raster_idx=torch.tensor([0]),
        )

    def _vehicle(self, name, row):
        return VehicleState(name, *map(float, row), self.scene.L_veh, self.scene.W_veh)

    def get_state(self) -> WorldState:
        """Return detached immutable scalar values, including both cars and static geometry."""
        return WorldState(
            self.steps, self.steps * self.scene.dt_sim,
            tuple(self._vehicle(name, row) for name, row in zip(VEHICLE_IDS, self._states)),
            self._vehicle("accident", self._accident), self._road,
        )

    def _diagnostics(self):
        rows = torch.cat((self._states, self._accident[None]), dim=0)
        names = (*VEHICLE_IDS, "accident")
        collisions = []
        for i, j in ((0, 1), (0, 2), (1, 2)):
            if bool(obb_overlap(*rows[i, :3], self.scene.L_veh, self.scene.W_veh,
                                *rows[j, :3], self.scene.L_veh, self.scene.W_veh)):
                collisions.append((names[i], names[j]))
        off = offroad_judge(self._road_bank, torch.zeros(2, dtype=torch.long),
                            *self._states[:, :3].unbind(1), self.scene.L_veh, self.scene.W_veh)
        return tuple(collisions), tuple(name for name, flag in zip(VEHICLE_IDS, off) if flag)

    def _is_done(self):
        return bool(self.steps >= self.max_steps
                    or (self.scene.terminate_on_collision and self.collisions)
                    or (self.scene.terminate_on_offroad and self.offroad))

    def step(self, actions) -> StepResult:
        """Apply one simultaneous (2, 2) normalized input, ordered V1 then V2.

        Non-finite/wrong-shaped inputs are rejected before changing state. Finite inputs
        are clipped to [-1, 1], as in Kit. A terminated environment cannot be stepped.
        """
        if self.done:
            raise RuntimeError("Episode has ended; create a new V3Env to restart")
        requested = torch.as_tensor(actions, dtype=torch.float32).detach().clone()
        if requested.shape != (2, 2) or not bool(torch.isfinite(requested).all()):
            raise ValueError("actions must be a finite (2, 2) array: rows V1, V2; columns acceleration, curvature")
        u = requested.clamp(-1.0, 1.0)
        a = u[:, 0] * self.scene.accel_scale
        k = u[:, 1] * self.scene.curv_scale
        x, y, yaw, v = self._states.unbind(1)
        dt = self.scene.dt_sim
        # Same equations and float32 arithmetic as the original Kit VecEnv.
        next_v = (v + a * dt).clamp(0.0, self.scene.v_max)
        distance = 0.5 * (v + next_v) * dt
        mid = yaw + 0.5 * k * distance
        self._states = torch.stack((x + distance * torch.cos(mid),
                                    y + distance * torch.sin(mid),
                                    yaw + k * distance, next_v), dim=1)
        self.steps += 1
        self.collisions, self.offroad = self._diagnostics()
        self.done = self._is_done()
        return StepResult(
            self.get_state(), requested.numpy().copy(), u.numpy().copy(),
            torch.stack((a, k), dim=1).numpy().copy(), ((next_v - v) / dt).numpy().copy(),
            self.collisions, self.offroad, self.done,
        )

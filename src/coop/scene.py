"""Scene of scenario.tex: initial states, current lane, "ahead", planning mode, run checks."""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from .config import Config, SceneConfig


@dataclass(frozen=True)
class VehicleState:
    """Measured state of a communicating vehicle (controller.tex Sec. 1)."""
    p_x: float
    p_y: float
    psi: float
    v: float


@dataclass(frozen=True)
class ObstacleState:
    """Non-communicating vehicle S at constant velocity (scenario.tex Sec. 1)."""
    p_x: float
    p_y: float
    v_x: float


@dataclass(frozen=True)
class Dimensions:
    length: float
    width: float


@dataclass(frozen=True)
class WorldState:
    t: float
    E: VehicleState
    O: VehicleState
    S: ObstacleState


class Mode(str, Enum):
    FCP = "FCP"
    OAP = "OAP"


def dimensions(scene: SceneConfig) -> dict[str, Dimensions]:
    return {"E": Dimensions(scene.L_E, scene.W_E), "O": Dimensions(scene.L_O, scene.W_O),
            "S": Dimensions(scene.L_S, scene.W_S)}


def sample_scene(config: Config) -> tuple[SceneConfig, int | None]:
    """Draw the initial conditions once, before the loop; identity when disabled.

    Speeds get a uniform offset whose interval is truncated so the speed stays in
    [0, v_max]. E and O positions vary independently; S = sampled p_x^E + sampled D_obs.
    """
    scene, rand = config.scene, config.randomization
    if not rand.enabled:
        return scene, None
    seed = int(np.random.SeedSequence().entropy) if rand.seed == "random" else rand.seed
    rng = np.random.default_rng(seed)

    def speed(base, span):
        return base + rng.uniform(max(-span, -base), min(span, scene.v_max - base))

    v0_E = speed(scene.v0_E, rand.v_E_range)
    v0_O = speed(scene.v0_O, rand.v_O_range)
    p_E = rng.uniform(-rand.p_E_range, rand.p_E_range)
    p_O = -scene.D_O + rng.uniform(-rand.p_O_range, rand.p_O_range)
    D_obs = scene.D_obs + rng.uniform(-rand.D_obs_range, rand.D_obs_range)
    # Positions are stored relative to E's initial centre (the origin of scenario.tex).
    return replace(scene, v0_E=v0_E, v0_O=v0_O, D_O=p_E - p_O, D_obs=D_obs), seed


def initial_state(scene: SceneConfig) -> WorldState:
    """scenario.tex Sec. 2: psi = 0 and v_y = 0 for every vehicle; origin at E."""
    return WorldState(
        t=0.0,
        E=VehicleState(0.0, scene.lane_center(scene.lane_E), 0.0, scene.v0_E),
        O=VehicleState(-scene.D_O, scene.lane_center(scene.lane_O), 0.0, scene.v0_O),
        S=ObstacleState(scene.D_obs, scene.lane_center(scene.lane_S), scene.v_obs),
    )


def current_lane(p_y: float, scene: SceneConfig) -> int:
    """scenario.tex Sec. 3: the lane whose centre is nearest to p_y.

    At a lane boundary the lane nearer to lane 2 is kept, so E becomes a lane-1
    vehicle only once p_y > W_lane/2 (as stated in scenario.tex Sec. 3).
    """
    half = scene.W_lane / 2
    if p_y > half:
        return 1
    if p_y < -half:
        return 3
    return 2


def is_ahead(vehicle: VehicleState, obstacle: ObstacleState, scene: SceneConfig) -> bool:
    """Same current lane and larger p_x; no range limit (scenario.tex open item)."""
    return (current_lane(vehicle.p_y, scene) == current_lane(obstacle.p_y, scene)
            and obstacle.p_x > vehicle.p_x)


def planning_mode(vehicle: VehicleState, obstacles, scene: SceneConfig) -> Mode:
    """OAP if a non-communicating vehicle is ahead, otherwise FCP."""
    return Mode.OAP if any(is_ahead(vehicle, obs, scene) for obs in obstacles) else Mode.FCP


def boxes_touch(p_a, p_b, dim_a: Dimensions, dim_b: Dimensions,
                margin_x: float = 0.0, margin_y: float = 0.0) -> bool:
    """Axis-aligned rectangles of cooperative_decision_making.tex Sec. 2 (<= counts)."""
    return (abs(p_a[0] - p_b[0]) <= (dim_a.length + dim_b.length) / 2 + margin_x
            and abs(p_a[1] - p_b[1]) <= (dim_a.width + dim_b.width) / 2 + margin_y)


def contacts(world: WorldState, scene: SceneConfig) -> list[tuple[str, str]]:
    """simulation.tex Sec. 2: contact check on every pair, m_x = m_y = 0."""
    dims = dimensions(scene)
    positions = {name: (getattr(world, name).p_x, getattr(world, name).p_y) for name in "EOS"}
    pairs = (("E", "O"), ("E", "S"), ("O", "S"))
    return [(a, b) for a, b in pairs if boxes_touch(positions[a], positions[b], dims[a], dims[b])]


def road_departures(world: WorldState, scene: SceneConfig) -> list[str]:
    """simulation.tex Sec. 2 [Provisional]: |p_y| > 3/2 W_lane - W/2, heading ignored."""
    dims = dimensions(scene)
    return [name for name in "EO"
            if abs(getattr(world, name).p_y) > 1.5 * scene.W_lane - dims[name].width / 2]

"""Scene of scenario.tex: initial states, current lane, "ahead", planning mode, run checks."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from .config import Config, SceneConfig


@dataclass(frozen=True)
class VehicleState:
    """Measured state of a communicating vehicle (controller.tex Sec. 1): centre
    position, heading, rear-axle speed v and centre velocity (v_x, v_y).

    If (v_x, v_y) is omitted it is the centre velocity at delta = 0, v (cos psi, sin psi),
    as at t = 0 (simulation.tex Sec. 2). The bicycle model always sets both.
    """
    p_x: float
    p_y: float
    psi: float
    v: float
    v_x: float | None = None
    v_y: float | None = None

    def __post_init__(self):
        if (self.v_x is None) != (self.v_y is None):
            raise ValueError("v_x and v_y must be given together")
        if self.v_x is None:
            object.__setattr__(self, "v_x", self.v * math.cos(self.psi))
            object.__setattr__(self, "v_y", self.v * math.sin(self.psi))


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
    extras: tuple[ObstacleState, ...] = ()   # scene.extra_obstacles, in config order

    @property
    def obstacles(self) -> tuple[ObstacleState, ...]:
        """Every non-communicating vehicle: S, then the extra obstacles."""
        return (self.S, *self.extras)


class Mode(str, Enum):
    FCP = "FCP"
    OAP = "OAP"


def dimensions(scene: SceneConfig) -> dict[str, Dimensions]:
    return {"E": Dimensions(scene.L_E, scene.W_E), "O": Dimensions(scene.L_O, scene.W_O),
            "S": Dimensions(scene.L_S, scene.W_S)}


def obstacle_names(n_extra: int) -> tuple[str, ...]:
    """S, then S1..Sn for the extra obstacles in config order."""
    return ("S", *(f"S{i + 1}" for i in range(n_extra)))


def contact_pairs(n_extra: int) -> tuple[tuple[str, str], ...]:
    """Pairs of the contact check: E-O, then E and O against every obstacle. Two
    obstacles are not checked against each other (team)."""
    return (("E", "O"), *((v, s) for s in obstacle_names(n_extra) for v in ("E", "O")))


def sample_scene(config: Config) -> tuple[SceneConfig, int | None]:
    """Draw the initial conditions once, before the loop; identity when disabled.

    Speeds get a uniform offset whose interval is truncated so the speed stays in
    [0, v_max]. E and O positions vary independently; S = sampled p_x^E + sampled D_obs.
    The extra obstacles are not varied (team).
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
        extras=tuple(ObstacleState(o.D, scene.lane_center(o.lane), o.v) for o in scene.extra_obstacles),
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


def obstacle_lanes(p_y: float, scene: SceneConfig, delta_lane: float) -> frozenset[int]:
    """scenario.tex Sec. 3, obstacle lane assignment: the lanes n with
    |p_y - p_y^lane,n| <= W_lane - delta_lane (boundary included); at most two lanes."""
    return frozenset(n for n in (1, 2, 3)
                     if abs(p_y - scene.lane_center(n)) <= scene.W_lane - delta_lane)


def is_ahead(vehicle: VehicleState, obstacle: ObstacleState, scene: SceneConfig,
             delta_lane: float) -> bool:
    """The vehicle's current lane is among the obstacle's assigned lanes and the obstacle
    has the larger p_x; no range limit (scenario.tex Sec. 3)."""
    return (current_lane(vehicle.p_y, scene) in obstacle_lanes(obstacle.p_y, scene, delta_lane)
            and obstacle.p_x > vehicle.p_x)


def planning_mode(vehicle: VehicleState, obstacles, scene: SceneConfig, delta_lane: float) -> Mode:
    """OAP if a non-communicating vehicle is ahead, otherwise FCP."""
    return (Mode.OAP if any(is_ahead(vehicle, obs, scene, delta_lane) for obs in obstacles)
            else Mode.FCP)


def boxes_touch(p_a, p_b, dim_a: Dimensions, dim_b: Dimensions,
                margin_x: float = 0.0, margin_y: float = 0.0) -> bool:
    """Axis-aligned rectangles of cooperative_decision_making.tex Sec. 2 (<= counts)."""
    return (abs(p_a[0] - p_b[0]) <= (dim_a.length + dim_b.length) / 2 + margin_x
            and abs(p_a[1] - p_b[1]) <= (dim_a.width + dim_b.width) / 2 + margin_y)


def body_corners(p_x: float, p_y: float, psi: float, dim: Dimensions) -> np.ndarray:
    """Corners of the L x W body rectangle centred at (p_x, p_y), rotated by psi."""
    c, s = math.cos(psi), math.sin(psi)
    half = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * (dim.length / 2, dim.width / 2)
    return np.array([p_x, p_y]) + half @ np.array([[c, s], [-s, c]])


def bodies_overlap(corners_a: np.ndarray, corners_b: np.ndarray) -> bool:
    """Separating-axis test for two rectangles; touching counts as overlap."""
    for corners in (corners_a, corners_b):
        for edge in (corners[1] - corners[0], corners[2] - corners[1]):
            axis = np.array([-edge[1], edge[0]])
            pa, pb = corners_a @ axis, corners_b @ axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def contacts(world: WorldState, scene: SceneConfig) -> list[tuple[str, str]]:
    """simulation.tex Sec. 2: the L_i x W_i bodies, rotated by psi (psi = 0 for S), overlap.

    Every extra obstacle is an L_S x W_S body with psi = 0, checked against E and O."""
    dims = dimensions(scene)
    corners = {name: body_corners(getattr(world, name).p_x, getattr(world, name).p_y,
                                  getattr(world, name).psi, dims[name])
               for name in "EO"}
    for name, obstacle in zip(obstacle_names(len(world.extras)), world.obstacles):
        corners[name] = body_corners(obstacle.p_x, obstacle.p_y, 0.0, dims["S"])
    return [(a, b) for a, b in contact_pairs(len(world.extras))
            if bodies_overlap(corners[a], corners[b])]


def road_departures(world: WorldState, scene: SceneConfig) -> list[str]:
    """simulation.tex Sec. 2 [Provisional]: a body corner is beyond the road edge,
    |p_y| + (L |sin psi| + W cos psi) / 2 > 3/2 W_lane."""
    dims = dimensions(scene)
    departed = []
    for name in "EO":
        state, dim = getattr(world, name), dims[name]
        reach = 0.5 * (dim.length * abs(math.sin(state.psi)) + dim.width * math.cos(state.psi))
        if abs(state.p_y) + reach > 1.5 * scene.W_lane:
            departed.append(name)
    return departed

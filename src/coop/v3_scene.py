"""Configuration and static geometry for the two controlled vehicles.

The packaged TOML file is the single source of defaults. This module creates no
vehicle logs or trajectories. The optional tracking section configures a demo.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace
import math
from pathlib import Path
import tomllib

import numpy as np


DEFAULT_CONFIG = Path(__file__).with_name("configs") / "v3.toml"


@dataclass(frozen=True)
class RandomizationConfig:
    enabled: bool
    seed: int | str
    v1_speed_range: float
    v2_speed_range: float
    v1_position_range: float
    v2_position_range: float
    accident_distance_range: float

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("randomization.enabled must be true or false")
        if self.seed != "random" and (type(self.seed) is not int or self.seed < 0):
            raise ValueError('randomization.seed must be "random" or a nonnegative integer')
        for field in fields(self):
            if field.name in ("enabled", "seed"):
                continue
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f"randomization.{field.name} must be finite and nonnegative")


@dataclass(frozen=True)
class SceneConfig:
    v1: float
    v2: float
    s1: float
    D_2: float
    lane1: int
    lane2: int
    yaw1: float
    yaw2: float
    D_acc: float
    accident_lane: int
    accident_yaw: float
    D_turn: float
    W: float
    L_veh: float
    W_veh: float
    dt_sim: float
    T_demo: float
    accel_scale: float
    curv_scale: float
    v_max: float
    raster_res: float
    map_margin: float
    offroad_tol_px: int
    terminate_on_collision: bool
    terminate_on_offroad: bool
    randomization: RandomizationConfig

    def __post_init__(self):
        for field in fields(self):
            if field.name == "randomization":
                continue
            value = getattr(self, field.name)
            if field.type == "bool":
                if type(value) is not bool:
                    raise ValueError(f"{field.name} must be true or false")
            elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{field.name} must be a finite number")
            elif field.type == "int" and int(value) != value:
                raise ValueError(f"{field.name} must be an integer")
            elif field.type == "int":
                object.__setattr__(self, field.name, int(value))
        for name in ("W", "L_veh", "W_veh", "dt_sim", "T_demo", "accel_scale",
                     "curv_scale", "v_max", "raster_res", "map_margin"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("v1", "v2"):
            if not 0 <= getattr(self, name) <= self.v_max:
                raise ValueError(f"{name} must be between 0 and v_max; adjust v_max explicitly if needed")
        for name in ("lane1", "lane2", "accident_lane"):
            if getattr(self, name) not in (1, 2, 3):
                raise ValueError(f"{name} must be 1, 2 or 3")
        if self.W_veh >= self.W:
            raise ValueError("W_veh must be smaller than W")
        if self.offroad_tol_px < 0:
            raise ValueError("offroad_tol_px must be nonnegative")
        steps = round(self.T_demo / self.dt_sim)
        if steps < 1 or not math.isclose(steps * self.dt_sim, self.T_demo, rel_tol=1e-9, abs_tol=1e-12):
            raise ValueError("T_demo must be a positive integer multiple of dt_sim")

    @property
    def s2(self):
        return self.s1 - self.D_2

    @property
    def accident_s(self):
        return self.s1 + self.D_acc

    @property
    def turn_s(self):
        return self.s1 + self.D_turn

    def lane_d(self, lane):
        return (2 - lane) * self.W

    def to_dict(self):
        return asdict(self)


def sample_scene(scene: SceneConfig) -> tuple[SceneConfig, int | None]:
    """Draw initial conditions once; keep independent position offsets and valid speeds."""
    config = scene.randomization
    if not config.enabled:
        return scene, None
    seed = np.random.SeedSequence().entropy if config.seed == "random" else config.seed
    rng = np.random.default_rng(seed)

    def speed(base, span):
        # Truncate the offset interval, not the sampled value (no mass at the cap).
        return base + rng.uniform(max(-span, -base), min(span, scene.v_max - base))

    v1 = speed(scene.v1, config.v1_speed_range)
    v2 = speed(scene.v2, config.v2_speed_range)
    s1 = scene.s1 + rng.uniform(-config.v1_position_range, config.v1_position_range)
    s2 = scene.s2 + rng.uniform(-config.v2_position_range, config.v2_position_range)
    distance = scene.D_acc + rng.uniform(-config.accident_distance_range, config.accident_distance_range)
    return replace(scene, v1=v1, v2=v2, s1=s1, D_2=s1 - s2, D_acc=distance), seed


@dataclass(frozen=True)
class TrackingConfig:
    v1_target_speed: float
    v2_target_speed: float
    target_lane: int
    lane_change_time: float
    decel: float
    speed_ramp_time: float
    pp_base: float
    pp_time: float
    pp_min: float
    pp_max: float
    speed_kp: float
    position_kp: float

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"tracking.{field.name} must be a finite number")
            if value < 0:
                raise ValueError(f"tracking.{field.name} must be nonnegative")
        if self.target_lane not in (1, 2, 3):
            raise ValueError("tracking.target_lane must be 1, 2 or 3")
        for name in ("lane_change_time", "decel", "speed_ramp_time", "pp_min", "pp_max"):
            if getattr(self, name) <= 0:
                raise ValueError(f"tracking.{name} must be positive")
        if self.pp_min > self.pp_max:
            raise ValueError("tracking.pp_min must not exceed tracking.pp_max")

    def to_dict(self):
        return asdict(self)


def configure_all(overrides=(), config_path: Path | str | None = None) -> tuple[SceneConfig, TrackingConfig]:
    """Compatibility API: keep returning scene and tracking settings."""
    scene, tracking, _ = configure_pipeline(overrides, config_path)
    return scene, tracking


def configure_pipeline(overrides=(), config_path: Path | str | None = None):
    return configure_replanning(overrides, config_path)[:3]


def configure_replanning(overrides=(), config_path: Path | str | None = None):
    """Load optional tracking/planning tables from the single default TOML.

    Overrides may index a candidate list, e.g. planning.v1_candidates.1.decel=1.
    Older complete scene files can omit both optional tables.
    """
    from .planning_config import PlanningConfig, ReplanningConfig

    path = Path(config_path) if config_path is not None else DEFAULT_CONFIG
    with path.open("rb") as stream:
        values = tomllib.load(stream)
    with DEFAULT_CONFIG.open("rb") as stream:
        defaults = tomllib.load(stream)
    sections = {}
    for name in ("tracking", "planning", "replanning", "randomization"):
        provided = values.pop(name, {})
        if not isinstance(provided, dict):
            raise ValueError(f"{name} must be a TOML table")
        sections[name] = defaults[name] | provided
    known = {field.name for field in fields(SceneConfig)} - {"randomization"}
    unknown, missing = values.keys() - known, known - values.keys()
    if unknown or missing:
        raise ValueError(f"Invalid config {path}: unknown keys={sorted(unknown)}, missing keys={sorted(missing)}")
    for name, cls in (("tracking", TrackingConfig), ("planning", PlanningConfig),
                      ("replanning", ReplanningConfig), ("randomization", RandomizationConfig)):
        unknown = sections[name].keys() - {field.name for field in fields(cls)}
        if unknown:
            raise ValueError(f"Unknown {name} keys: {sorted(unknown)}")
    for assignment in overrides:
        name, separator, raw = assignment.partition("=")
        parts = name.split(".")
        target = sections if parts[0] in sections else values
        try:
            for part in parts[:-1]:
                if isinstance(target, list) and int(part) < 0:
                    raise ValueError("negative candidate index")
                target = target[int(part)] if isinstance(target, list) else target[part]
            key = int(parts[-1]) if isinstance(target, list) else parts[-1]
            target[key]  # require an existing key/index; typos cannot add settings
        except (KeyError, IndexError, TypeError, ValueError):
            raise ValueError(f"Unknown or invalid parameter: {assignment!r}")
        if not separator or (isinstance(key, int) and key < 0):
            raise ValueError(f"Unknown or invalid parameter: {assignment!r}")
        try:
            target[key] = tomllib.loads(f"value = {raw}")["value"]
        except (tomllib.TOMLDecodeError, KeyError) as error:
            raise ValueError(f"Invalid TOML value for {name}: {raw!r}") from error
    return (SceneConfig(**values, randomization=RandomizationConfig(**sections["randomization"])),
            TrackingConfig(**sections["tracking"]),
            PlanningConfig(**sections["planning"]), ReplanningConfig(**sections["replanning"]))


def configure(overrides=(), config_path: Path | str | None = None) -> SceneConfig:
    """Compatibility entry point returning only the scene configuration."""
    return configure_all(overrides, config_path)[0]

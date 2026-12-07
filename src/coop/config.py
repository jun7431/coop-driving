"""Configuration of the docs/-based cooperative planner.

The packaged TOML file is the single source of defaults. Every table and key is
required; unknown keys and invalid values raise ``ValueError``.
"""
from __future__ import annotations

import math
import tomllib
from dataclasses import asdict, dataclass, fields
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).with_name("configs") / "v3.toml"


def _check_types(table: str, obj, skip=()) -> None:
    for field in fields(obj):
        if field.name in skip:
            continue
        value = getattr(obj, field.name)
        name = f"{table}.{field.name}"
        if field.type == "bool":
            if type(value) is not bool:
                raise ValueError(f"{name} must be true or false")
        elif field.type == "str":
            if not isinstance(value, str):
                raise ValueError(f"{name} must be a string")
        elif field.type == "int":
            if isinstance(value, bool) or not isinstance(value, int):
                raise ValueError(f"{name} must be an integer")
        else:
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name} must be a finite number")
            object.__setattr__(obj, field.name, float(value))


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _positive(table: str, obj, names) -> None:
    for name in names:
        _require(getattr(obj, name) > 0, f"{table}.{name} must be positive")


def _nonnegative(table: str, obj, names) -> None:
    for name in names:
        _require(getattr(obj, name) >= 0, f"{table}.{name} must be nonnegative")


def _extra_obstacle(item) -> "ExtraObstacle":
    if isinstance(item, ExtraObstacle):
        return item
    known = {field.name for field in fields(ExtraObstacle)}
    _require(isinstance(item, dict), "scene.extra_obstacles entries must be {lane, D, v} tables")
    unknown, missing = item.keys() - known, known - item.keys()
    _require(not unknown and not missing,
             f"Invalid scene.extra_obstacles entry: unknown keys={sorted(unknown)}, "
             f"missing keys={sorted(missing)}")
    return ExtraObstacle(**item)


@dataclass(frozen=True)
class ExtraObstacle:
    """One more non-communicating vehicle (team request; not in scenario.tex): lane,
    D = p_x from E's initial centre, constant speed v. Its size is L_S x W_S."""
    lane: int
    D: float
    v: float

    def __post_init__(self):
        _check_types("scene.extra_obstacles", self)
        _require(self.lane in (1, 2, 3), "scene.extra_obstacles.lane must be 1, 2 or 3")
        _nonnegative("scene.extra_obstacles", self, ("v",))


@dataclass(frozen=True)
class SceneConfig:
    v0_E: float
    D_O: float
    v0_O: float
    D_obs: float
    v_obs: float
    D_turn: float
    lane_E: int
    lane_O: int
    lane_S: int
    preferred_lane_E: int
    preferred_lane_O: int
    W_lane: float
    L_E: float
    L_O: float
    L_S: float
    W_E: float
    W_O: float
    W_S: float
    T_sim: float
    dt_sim: float
    v_max: float
    extra_obstacles: tuple

    def __post_init__(self):
        _check_types("scene", self, skip=("extra_obstacles",))
        _require(isinstance(self.extra_obstacles, (list, tuple)),
                 "scene.extra_obstacles must be an array of {lane, D, v} tables")
        object.__setattr__(self, "extra_obstacles",
                           tuple(_extra_obstacle(item) for item in self.extra_obstacles))
        _positive("scene", self, ("W_lane", "L_E", "L_O", "L_S", "W_E", "W_O", "W_S",
                                  "T_sim", "dt_sim", "v_max"))
        _nonnegative("scene", self, ("v_obs",))
        for name in ("lane_E", "lane_O", "lane_S", "preferred_lane_E", "preferred_lane_O"):
            _require(getattr(self, name) in (1, 2, 3), f"scene.{name} must be 1, 2 or 3")
        for name in ("v0_E", "v0_O"):
            _require(0 <= getattr(self, name) <= self.v_max, f"scene.{name} must be in [0, v_max]")
        steps = round(self.T_sim / self.dt_sim)
        _require(steps >= 1 and math.isclose(steps * self.dt_sim, self.T_sim, rel_tol=1e-9),
                 "scene.T_sim must be a positive integer multiple of scene.dt_sim")

    def lane_center(self, lane: int) -> float:
        """scenario.tex Sec. 1: p_y^{lane,n} = (2 - n) W_lane."""
        return (2 - lane) * self.W_lane


@dataclass(frozen=True)
class RandomizationConfig:
    enabled: bool
    seed: int | str
    v_E_range: float
    v_O_range: float
    p_E_range: float
    p_O_range: float
    D_obs_range: float

    def __post_init__(self):
        _require(self.seed == "random" or (type(self.seed) is int and self.seed >= 0),
                 'randomization.seed must be "random" or a nonnegative integer')
        _check_types("randomization", self, skip=("seed",))
        _nonnegative("randomization", self, ("v_E_range", "v_O_range", "p_E_range",
                                             "p_O_range", "D_obs_range"))


@dataclass(frozen=True)
class PlannerConfig:
    N: int
    h: float
    v_x_max: float
    v_x_steady: float
    a_x_max: float
    a_x_soft: float
    delta_a_x: float
    a_x_set: float
    delta_v: float
    fcp_j_max: int
    k_target: int
    a_y_max: float
    a_y_soft: float
    v_y_max: float
    eps_y: float
    d_1: float
    d_2: float
    d_x_margin: float
    d_safe: float
    window_tol: float
    delta_lane: float
    T_y_min: float
    delta_p_x: float
    delta_v_x: float
    delta_p_y: float
    delta_v_y: float
    continuation: bool
    time_budget: float

    def __post_init__(self):
        _check_types("planner", self)
        _positive("planner", self, ("N", "h", "time_budget", "v_x_max", "v_x_steady", "a_x_max",
                                    "a_x_soft", "delta_a_x", "a_x_set", "delta_v", "fcp_j_max",
                                    "a_y_max", "a_y_soft", "v_y_max",
                                    "delta_p_x", "delta_v_x", "delta_p_y", "delta_v_y", "window_tol",
                                    "delta_lane", "T_y_min"))
        _nonnegative("planner", self, ("eps_y", "d_1", "d_2", "d_x_margin", "d_safe"))
        _require(0 < self.k_target < self.N, "planner.k_target must satisfy 0 < k_target < N")
        _require(self.a_x_soft <= self.a_x_max, "planner.a_x_soft must not exceed planner.a_x_max")
        _require(self.a_y_soft <= self.a_y_max, "planner.a_y_soft must not exceed planner.a_y_max")
        _require(self.time_budget <= self.h, "planner.time_budget must not exceed planner.h")
        # simulation.tex Sec. 3: T_y^min <= N h, so the settling-time set is not empty.
        _require(self.T_y_min <= self.N * self.h,
                 "planner.T_y_min must not exceed planner.N * planner.h")

    @property
    def T_y_max(self) -> float:
        """simulation.tex Sec. 3: T_y^max = N h (horizon length)."""
        return self.N * self.h

    @property
    def delta_T_y(self) -> float:
        """simulation.tex Sec. 3: settling-time search step dT_y = h."""
        return self.h


@dataclass(frozen=True)
class SelectionConfig:
    m_x: float
    m_y: float
    tie_atol: float

    def __post_init__(self):
        _check_types("selection", self)
        _nonnegative("selection", self, ("m_x", "m_y", "tie_atol"))


@dataclass(frozen=True)
class SolverConfig:
    name: str
    accept_inaccurate: bool
    constraint_tol: float

    def __post_init__(self):
        _check_types("solver", self)
        _nonnegative("solver", self, ("constraint_tol",))
        import cvxpy as cp

        _require(self.name in cp.installed_solvers(),
                 f"solver.name {self.name!r} is not an installed cvxpy solver")


@dataclass(frozen=True)
class ControllerConfig:
    pp_base: float
    pp_time: float
    pp_min: float
    pp_max: float
    speed_kp: float
    position_kp: float
    accel_scale: float
    delta_max: float
    a_y_lim: float

    def __post_init__(self):
        _check_types("controller", self)
        _nonnegative("controller", self, ("pp_base", "pp_time", "speed_kp", "position_kp"))
        _positive("controller", self, ("pp_min", "pp_max", "accel_scale", "delta_max", "a_y_lim"))
        _require(self.pp_min <= self.pp_max, "controller.pp_min must not exceed controller.pp_max")
        _require(self.delta_max < math.pi / 2, "controller.delta_max must be below pi/2 rad")


@dataclass(frozen=True)
class VehicleConfig:
    """Kinematic bicycle of simulation.tex Sec. 2, shared by E and O (controller.tex Sec. 1)."""
    wheelbase: float   # L
    l_r: float         # rear axle to centre

    def __post_init__(self):
        _check_types("vehicle", self)
        _positive("vehicle", self, ("wheelbase",))
        _nonnegative("vehicle", self, ("l_r",))


@dataclass(frozen=True)
class CostConfig:
    w_p: float
    w_l: float
    r_a: float
    r_s: float
    T_term: float

    def __post_init__(self):
        _check_types("cost", self)
        _positive("cost", self, ("w_p", "r_a", "r_s"))
        _nonnegative("cost", self, ("w_l", "T_term"))


@dataclass(frozen=True)
class CommunicationConfig:
    """simulation.tex Sec. 1 (T_on, T_off): from t = 0 the vehicles communicate for on_time (the
    delay-free V2V of docs/), then not at all for off_time, and so on to the end of the run
    (simulation.communicating). off_time = 0 is the run of docs/, on_time = 0 a run without
    communication."""
    on_time: float
    off_time: float

    def __post_init__(self):
        _check_types("communication", self)
        _nonnegative("communication", self, ("on_time", "off_time"))
        _require(self.on_time + self.off_time > 0,
                 "communication.on_time and communication.off_time must not both be zero")


_TABLES = {
    "scene": SceneConfig,
    "randomization": RandomizationConfig,
    "communication": CommunicationConfig,
    "planner": PlannerConfig,
    "selection": SelectionConfig,
    "solver": SolverConfig,
    "controller": ControllerConfig,
    "vehicle": VehicleConfig,
    "cost": CostConfig,
}


@dataclass(frozen=True)
class Config:
    scene: SceneConfig
    randomization: RandomizationConfig
    communication: CommunicationConfig
    planner: PlannerConfig
    selection: SelectionConfig
    solver: SolverConfig
    controller: ControllerConfig
    vehicle: VehicleConfig
    cost: CostConfig

    def __post_init__(self):
        # Cross-table conditions stated in docs/.
        _require(math.isclose(self.planner.h / self.scene.dt_sim,
                              round(self.planner.h / self.scene.dt_sim), rel_tol=1e-9),
                 "planner.h must be an integer multiple of scene.dt_sim")
        # simulation.tex Sec. 1: T_sim / h is a positive integer (number of cycles).
        cycles = round(self.scene.T_sim / self.planner.h)
        _require(cycles >= 1 and math.isclose(cycles * self.planner.h, self.scene.T_sim, rel_tol=1e-9),
                 "scene.T_sim must be a positive integer multiple of planner.h")
        _require(self.planner.a_x_max <= self.controller.accel_scale,
                 "planner.a_x_max must not exceed controller.accel_scale (controller.tex Sec. 4)")
        # scenario.tex Sec. 3, obstacle lane assignment: the nearest lane is always assigned
        # (W_lane - delta_lane >= W_lane / 2) and at most two lanes are.
        _require(self.planner.delta_lane <= self.scene.W_lane / 2,
                 "planner.delta_lane must not exceed scene.W_lane / 2")
        # Team: the communication state changes only at the start of a planning cycle.
        for name in ("on_time", "off_time"):
            cycles = getattr(self.communication, name) / self.planner.h
            _require(math.isclose(cycles, round(cycles), rel_tol=1e-9, abs_tol=1e-9),
                     f"communication.{name} must be an integer multiple of planner.h")

    def to_dict(self) -> dict:
        values = asdict(self)
        # A list, as in the TOML file, so the saved config equals the loaded values.
        values["scene"]["extra_obstacles"] = list(values["scene"]["extra_obstacles"])
        return values


def load_config(overrides=(), config_path: Path | str | None = None) -> Config:
    """Load a complete config file and apply ``table.key=value`` overrides."""
    path = Path(config_path) if config_path is not None else DEFAULT_CONFIG
    with path.open("rb") as stream:
        values = tomllib.load(stream)
    unknown, missing = values.keys() - _TABLES.keys(), _TABLES.keys() - values.keys()
    if unknown or missing:
        raise ValueError(f"Invalid config {path}: unknown tables={sorted(unknown)}, "
                         f"missing tables={sorted(missing)}")
    for table, cls in _TABLES.items():
        if not isinstance(values[table], dict):
            raise ValueError(f"{table} must be a TOML table")
        known = {field.name for field in fields(cls)}
        unknown, missing = values[table].keys() - known, known - values[table].keys()
        if unknown or missing:
            raise ValueError(f"Invalid [{table}] in {path}: unknown keys={sorted(unknown)}, "
                             f"missing keys={sorted(missing)}")
    for assignment in overrides:
        name, separator, raw = assignment.partition("=")
        table, dot, key = name.partition(".")
        if not separator or not dot or table not in values or key not in values[table]:
            raise ValueError(f"Unknown or invalid parameter: {assignment!r}")
        try:
            values[table][key] = tomllib.loads(f"value = {raw}")["value"]
        except tomllib.TOMLDecodeError as error:
            raise ValueError(f"Invalid TOML value for {name}: {raw!r}") from error
    return Config(**{table: cls(**values[table]) for table, cls in _TABLES.items()})

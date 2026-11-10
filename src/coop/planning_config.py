"""Typed provisional settings for finite candidate enumeration; no solver dependency."""
from dataclasses import asdict, dataclass, fields
import math
import re


@dataclass(frozen=True)
class CandidateSpec:
    id: str
    target_speed: float | str  # number [m/s], "initial", or vehicle-specific "slow"
    target_lane: int | str    # lane number, "initial", or "preferred"
    decel: float
    lane_change_start: float
    lane_change_time: float

    def __post_init__(self):
        if not isinstance(self.id, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", self.id):
            raise ValueError("candidate.id must use letters, digits, '_' or '-'")
        if isinstance(self.target_speed, str):
            if self.target_speed not in ("initial", "slow"):
                raise ValueError("candidate.target_speed must be initial, slow, or a speed")
        elif not _number(self.target_speed) or self.target_speed < 0:
            raise ValueError("candidate.target_speed must be nonnegative and finite")
        if isinstance(self.target_lane, str):
            if self.target_lane not in ("initial", "preferred"):
                raise ValueError("candidate.target_lane must be initial, preferred, or a lane")
        elif not _number(self.target_lane) or self.target_lane not in (1, 2, 3):
            raise ValueError("candidate.target_lane must be 1, 2, or 3")
        for name in ("decel", "lane_change_start", "lane_change_time"):
            value = getattr(self, name)
            if not _number(value) or value < 0 or (name != "lane_change_start" and value == 0):
                raise ValueError(f"candidate.{name} has an invalid magnitude")


def _number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


@dataclass(frozen=True)
class PlanningConfig:
    horizon: float
    eval_dt: float
    min_gap: float
    time_headway: float
    max_accel: float
    max_lateral_accel: float
    road_margin: float
    v1_slow: float
    v2_slow: float
    preferred_lane_v1: int
    preferred_lane_v2: int
    lambda_v2: float
    tie_tolerance: float
    w_progress_v1: float
    w_speed_v1: float
    w_accel_v1: float
    w_lane_v1: float
    w_progress_v2: float
    w_speed_v2: float
    w_accel_v2: float
    w_lane_v2: float
    v1_candidates: tuple[CandidateSpec, ...]
    v2_candidates: tuple[CandidateSpec, ...]

    def __post_init__(self):
        for field in fields(self):
            if field.name.endswith("_candidates"):
                specs = getattr(self, field.name)
                if not isinstance(specs, (list, tuple)) or not specs:
                    raise ValueError(f"planning.{field.name} must be a nonempty candidate list")
                try:
                    specs = tuple(s if isinstance(s, CandidateSpec) else CandidateSpec(**s) for s in specs)
                except TypeError as error:
                    raise ValueError(f"Invalid planning.{field.name}: {error}") from error
                if len({s.id for s in specs}) != len(specs):
                    raise ValueError(f"planning.{field.name} has duplicate IDs")
                object.__setattr__(self, field.name, specs)
                continue
            value = getattr(self, field.name)
            if not _number(value) or value < 0:
                raise ValueError(f"planning.{field.name} must be finite and nonnegative")
            if field.name in ("horizon", "eval_dt", "max_accel", "max_lateral_accel") and value == 0:
                raise ValueError(f"planning.{field.name} must be positive")
            if field.name.startswith("preferred_lane") and value not in (1, 2, 3):
                raise ValueError(f"planning.{field.name} must be 1, 2, or 3")
        if self.eval_dt > self.horizon:
            raise ValueError("planning.eval_dt must not exceed horizon")

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class ReplanningConfig:
    period: float
    horizon: float
    connection_time: float
    lane_tolerance: float
    yaw_tolerance: float

    def __post_init__(self):
        for field in fields(self):
            if not _number(getattr(self, field.name)) or getattr(self, field.name) <= 0:
                raise ValueError(f"replanning.{field.name} must be finite and positive")
        if self.horizon < self.period:
            raise ValueError("replanning.horizon must cover at least one replanning period")

    def validate_grid(self, scene):
        for name in ("period", "horizon"):
            value = getattr(self, name)
            if not math.isclose(round(value/scene.dt_sim)*scene.dt_sim, value, abs_tol=1e-10):
                raise ValueError(f"replanning.{name} must be a multiple of dt_sim")

    def to_dict(self):
        return asdict(self)

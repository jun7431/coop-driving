"""One-shot, in-memory candidate sharing, finite evaluation and selection.

This enumerates the supplied candidate lists; it does not optimize a trajectory,
negotiate over a network, replan, or execute an unverified fallback.
"""
from dataclasses import asdict, dataclass, replace
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np

from .feasibility import check_trajectories
from .planning_config import CandidateSpec, PlanningConfig
from .tracking import TrackingReferences, VehicleReference, _vehicle_reference


FEATURE_UNITS = {"progress": "m", "final_speed": "m/s", "acceleration_squared_integral": "m^2/s^3",
                 "terminal_lane_error_squared": "m^2"}


def vehicle_cost(time, states, acceleration, preferred_d, weights):
    """Raw physical features, no implicit normalization or safety penalty."""
    features = {
        "progress": float(states[-1, 0] - states[0, 0]),
        "final_speed": float(states[-1, 3]),
        "acceleration_squared_integral": float(np.sum(
            (acceleration[:-1]**2 + acceleration[1:]**2) * np.diff(time) / 2)),
        "terminal_lane_error_squared": float((states[-1, 1] - preferred_d)**2),
    }
    wp, wv, wa, wl = weights
    cost = (-wp*features["progress"] - wv*features["final_speed"]
            + wa*features["acceleration_squared_integral"] + wl*features["terminal_lane_error_squared"])
    return features, float(cost)


@dataclass(frozen=True)
class Candidate:
    vehicle_id: str
    id: str
    spec: CandidateSpec
    reference: VehicleReference | None
    states: np.ndarray | None
    acceleration: np.ndarray | None
    features: dict | None
    cost: float | None
    error: str | None = None
    details: dict | None = None

    def describe(self):
        return {"vehicle_id": self.vehicle_id, "id": self.id, "parameters": asdict(self.spec),
                "features": self.features, "cost": self.cost, "generation_error": self.error,
                "details": self.details}


@dataclass(frozen=True)
class CandidateMessage:
    """Direct function-call exchange at t=0; no simulated network delay."""
    sender: str
    candidates: tuple[Candidate, ...]
    sent_at_s: float = 0.0
    received_at_s: float = 0.0


@dataclass
class PlanResult:
    config: PlanningConfig
    time: np.ndarray
    messages: tuple[CandidateMessage, ...]
    rows: list[dict]
    selected: tuple[str, str] | None
    checks: dict

    @property
    def status(self):
        return "SELECTED" if self.selected is not None else "INFEASIBLE"


def evaluation_time(horizon, dt):
    time = np.arange(math.ceil(horizon/dt), dtype=float)*dt
    return np.r_[time[time < horizon], horizon]


def generate_candidates(scene, tracking, config, world, time):
    messages = []
    # The shared reference generator needs enough lookahead beyond evaluation.
    reference_scene = replace(scene, T_demo=math.ceil(max(config.horizon, scene.T_demo)/scene.dt_sim)*scene.dt_sim)
    for i, name in enumerate(("V1", "V2")):
        car = world.vehicles[i]
        preferred_lane = getattr(config, f"preferred_lane_v{i+1}")
        initial_lane = scene.lane1 if i == 0 else scene.lane2
        weights = [getattr(config, f"w_{feature}_v{i+1}") for feature in ("progress", "speed", "accel", "lane")]
        candidates = []
        for spec in getattr(config, f"v{i+1}_candidates"):
            target_speed = {"initial": car.v, "slow": getattr(config, f"v{i+1}_slow")}.get(spec.target_speed, spec.target_speed)
            target_lane = {"initial": initial_lane, "preferred": preferred_lane}.get(spec.target_lane, spec.target_lane)
            try:
                if abs(math.remainder(car.yaw, 2*math.pi)) > 1e-6:
                    raise ValueError("reference generator supports initial yaw=0 only")
                if target_speed > scene.v_max:
                    raise ValueError("candidate target speed exceeds model v_max")
                if spec.target_speed == "slow" and target_speed > car.v:
                    raise ValueError("slow target exceeds initial speed; a yield deceleration cannot accelerate")
                controls = replace(tracking, decel=spec.decel, target_lane=int(target_lane),
                                   lane_change_time=spec.lane_change_time)
                ref = _vehicle_reference(reference_scene, controls, car.s, initial_lane, car.v,
                                         target_speed, target_lane != initial_lane, spec.lane_change_start)
                states = ref.at_time(time)
                acceleration = ref.profile.sample(time)[1]
                features, cost = vehicle_cost(time, states, acceleration, scene.lane_d(preferred_lane), weights)
                states.setflags(write=False)
                acceleration.setflags(write=False)
                candidates.append(Candidate(name, spec.id, spec, ref, states, acceleration, features, cost))
            except ValueError as error:
                # An unconstructible reference is never replaced by a different motion.
                candidates.append(Candidate(name, spec.id, spec, None, None, None, None, None, str(error)))
        messages.append(CandidateMessage(name, tuple(candidates)))
    return tuple(messages)


def select_combination(rows, tolerance):
    eligible = [row for row in rows if row["feasible"] and row["combined_cost"] is not None]
    if not eligible:
        return None
    best = min(row["combined_cost"] for row in eligible)
    tied = [row for row in eligible if row["combined_cost"] <= best+tolerance]
    return min((row["v1_id"], row["v2_id"]) for row in tied)


def evaluate_messages(scene, config, world, time, messages):
    """Candidate count is determined entirely by each sender's list."""
    by_sender = {message.sender: message.candidates for message in messages}
    if set(by_sender) != {"V1", "V2"} or len(messages) != 2:
        raise ValueError("exactly one candidate message per controlled vehicle is required")
    rows, checks = [], {}
    for v1, v2 in itertools.product(by_sender["V1"], by_sender["V2"]):
        errors = [f"{c.vehicle_id}:{c.id}: {c.error}" for c in (v1, v2) if c.error]
        if errors:
            report = {"feasible": False, "first_violation_time": 0.0,
                      "violations": [{"constraint": "reference_generation", "detail": error,
                                      "first_violation_time": 0.0} for error in errors], "constraints": {}}
        else:
            checked = check_trajectories(time, np.stack((v1.states, v2.states), axis=1), world, scene,
                                         config, np.stack((v1.acceleration, v2.acceleration), axis=1))
            checks[(v1.id, v2.id)] = checked
            report = checked.report
        rows.append({"v1_id": v1.id, "v2_id": v2.id, "v1_cost": v1.cost, "v2_cost": v2.cost,
                     "combined_cost": v1.cost+config.lambda_v2*v2.cost if not errors else None,
                     **report})
    rows.sort(key=lambda row: (row["v1_id"], row["v2_id"]))
    selected = select_combination(rows, config.tie_tolerance)
    for index, row in enumerate(rows):
        row["selected"] = (row["v1_id"], row["v2_id"]) == selected
        row["array_prefix"] = f"combination__{index:04d}" if (row["v1_id"], row["v2_id"]) in checks else None
    return PlanResult(config, time, messages, rows, selected, checks)


def plan_once(scene, tracking, config, world):
    if scene.T_demo > config.horizon + 1e-9:
        raise ValueError("--plan requires planning.horizon >= T_demo; execution must stay inside evaluation")
    time = evaluation_time(config.horizon, config.eval_dt)
    messages = generate_candidates(scene, tracking, config, world, time)
    return evaluate_messages(scene, config, world, time, messages)


class SelectedReferences(TrackingReferences):
    """Adapter reusing existing tracking controller, comparison and visualizations."""
    def __init__(self, scene, tracking, plan):
        if plan.selected is None:
            raise ValueError("INFEASIBLE plan has no executable references")
        self.scene, self.config, self.mode = scene, tracking, "one-shot selected candidates"
        # Resolve by sender even when message order is permuted.
        by_sender = {message.sender: message for message in plan.messages}
        candidates = tuple(next(c for c in by_sender[name].candidates if c.id == cid)
                           for name, cid in zip(("V1", "V2"), plan.selected))
        self.vehicles = tuple(c.reference for c in candidates)
        self.completion_time = max(max(c.reference.profile.duration,
                                      c.spec.lane_change_start+c.spec.lane_change_time
                                      if c.reference.wait_path is not None else 0) for c in candidates)


def decision_table(plan):
    lines = ["| V1 | V2 | J_V1 | J_V2 | J | Feasible | First violation [s] | Reason | Selected |",
             "|---|---|---:|---:|---:|:---:|---:|---|:---:|"]
    def number(value):
        return "—" if value is None else f"{value:.4f}"
    for row in plan.rows:
        reason = "; ".join(v["constraint"] for v in row["violations"]) or "—"
        lines.append(f"| {row['v1_id']} | {row['v2_id']} | {number(row['v1_cost'])} | {number(row['v2_cost'])} | "
                     f"{number(row['combined_cost'])} | {'yes' if row['feasible'] else 'no'} | "
                     f"{number(row['first_violation_time'])} | {reason} | {'yes' if row['selected'] else ''} |")
    return "\n".join(lines)


def save_plan(plan, out: Path, selection_time_s=0.0, print_table=True, initialization=None):
    out.mkdir(parents=True, exist_ok=True)
    metadata = {"status": plan.status, "selected": plan.selected, "selection_time_s": selection_time_s,
                "parameters": plan.config.to_dict(), "communication_delay_s": 0.0,
                "cost_formula": "J_i=-wp*progress-wv*final_speed+wa*integral(a^2 dt)+wl*(d(H)-d_preferred)^2; J=J_V1+lambda_v2*J_V2",
                "feature_units": FEATURE_UNITS,
                "candidate_array_schema": "candidates.npz: time [s]; candidate__{vehicle_id}__{id}__states (N,4): s,d,yaw,v; __acceleration (N): m/s^2",
                "combination_array_schema": "candidates.npz: {array_prefix}__pair_gap / __pair_required_gap [m] / __pair_shared_lane [bool], (N,3), order V1:V2,V1:accident,V2:accident; prefix in each decision row",
                "tie_rule": "lexicographic (V1 ID,V2 ID) among feasible costs <= minimum + tie_tolerance",
                "scope": "this decision's sampled fixed references only; no inter-sample, beyond-horizon, or tracking safety guarantee",
                "absolute_prediction_interval_s": [selection_time_s, selection_time_s+float(plan.time[-1])],
                "time_basis": "candidates.npz time and constraint first_violation_time are relative to selection_time_s",
                "occupancy": "all lane bands touched by lateral projection of rotated body; shared lane triggers longitudinal gap check",
                "gap_rule": "abs(s1-s2)-half_extent_s1-half_extent_s2 >= min_gap+time_headway*v_follower; follower recomputed by s, equal s uses max speed",
                "minimum_margins": "per constraint in native units; SAT margin is maximum separating-axis gap, not Euclidean distance",
                "messages": [{"sender": m.sender, "sent_at_s": m.sent_at_s, "received_at_s": m.received_at_s,
                              "candidates": [c.describe() for c in m.candidates]} for m in plan.messages],
                "combinations": plan.rows}
    if initialization is not None:
        metadata["initialization"] = initialization
    (out/"selection.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    (out/"decision_table.md").write_text(decision_table(plan)+"\n", encoding="utf-8")
    columns = ("v1_id", "v2_id", "v1_cost", "v2_cost", "combined_cost", "feasible", "first_violation_time", "selected")
    with (out/"decision_table.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=(*columns, "violations", "minimum_margins"))
        writer.writeheader()
        for row in plan.rows:
            writer.writerow({**{key: row[key] for key in columns},
                             "violations": json.dumps(row["violations"]),
                             "minimum_margins": json.dumps(row["constraints"])})
    arrays = {"time": plan.time}
    for message in plan.messages:
        for c in message.candidates:
            if c.error is None:
                prefix = f"candidate__{message.sender}__{c.id}"
                arrays[prefix+"__states"] = c.states
                arrays[prefix+"__acceleration"] = c.acceleration
    for row in plan.rows:
        if row["array_prefix"] is not None:
            checks = plan.checks[(row["v1_id"], row["v2_id"])]
            arrays.update({f"{row['array_prefix']}__{key}": values for key, values in checks.arrays.items()})
    np.savez_compressed(out/"candidates.npz", **arrays)
    if print_table:
        print(f"Planning status: {plan.status} | evaluated [0,{plan.time[-1]:g}] s, {len(plan.time)} samples")
        print(decision_table(plan))

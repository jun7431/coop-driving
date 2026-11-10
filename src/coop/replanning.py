"""Periodic planning from actual feedback; explicit validated continuation or failure."""
from dataclasses import asdict, dataclass, replace
import csv
import json
import time as clock

import numpy as np

from .planning import evaluate_messages, evaluation_time, save_plan
from .replanning_reference import ActionProgress, generate_current_candidates
from .tracking import TrackingController
from .v3_rollout import SimulationStop


@dataclass
class ActivePlan:
    scene: object
    config: object
    vehicles: tuple
    time_origin: float
    valid_until: float
    ids: tuple
    specs: tuple


class ReplanningController:
    def __init__(self, scene, tracking, planning, rolling):
        rolling.validate_grid(scene)
        if planning.eval_dt > rolling.horizon:
            raise ValueError("planning.eval_dt must not exceed replanning.horizon")
        self.scene, self.config, self.planning_config, self.rolling = scene, tracking, planning, rolling
        self.period_steps = round(rolling.period/scene.dt_sim)
        self.actions = (None, None)
        self.active = None
        self.active_plans, self.history, self.attempts, self.continuations = [], [], [], []
        self.records = {}
        self.acceleration, self.curvature = np.zeros(2), np.zeros(2)
        self.last_observed = None
        self.next_step = 0
        self.failed = False

    def _evaluate(self, world, horizon, only_specs=None):
        config = replace(self.planning_config, horizon=horizon,
                         eval_dt=min(self.planning_config.eval_dt, horizon))
        grid = evaluation_time(horizon, config.eval_dt)
        messages = generate_current_candidates(self.scene, self.config, config, self.rolling, world, grid,
                                               self.actions, self.active, self.acceleration, self.curvature, only_specs)
        plan = evaluate_messages(self.scene, config, world, grid, messages)
        for row in plan.rows:
            first = row["first_violation_time"]
            row["first_violation_global_time"] = None if first is None else world.time+first
        return plan

    def _accept(self, plan, world, valid_until):
        by_sender = {m.sender: m.candidates for m in plan.messages}
        candidates = tuple(next(c for c in by_sender[name] if c.id == cid)
                           for name, cid in zip(("V1", "V2"), plan.selected))
        self.actions = tuple(ActionProgress(**c.details["action"]) for c in candidates)
        self.active = ActivePlan(self.scene, self.config, tuple(c.reference for c in candidates),
                                 world.time, valid_until, plan.selected, tuple(c.spec for c in candidates))
        self.active_plans.append(self.active)
        self.tracker = TrackingController(self.active)

    def _decide(self, world):
        started = clock.perf_counter()
        previous = self.active.ids if self.active is not None else None
        entry = {"index": len(self.history), "global_time": world.time, "step": world.step,
                 "current_state": world.to_dict(), "initial_acceleration": self.acceleration.tolist(),
                 "initial_curvature": self.curvature.tolist(),
                 "actions_before": [asdict(a) if a is not None else None for a in self.actions],
                 "previous_selected": previous, "prediction_interval_global": [world.time, world.time+self.rolling.horizon]}
        plan = self._evaluate(world, self.rolling.horizon)
        self.attempts.append(plan)
        retained = None
        if plan.selected is not None:
            if previous is None:
                reason = "initial_minimum_feasible_cost"
            elif plan.selected == previous:
                reason = "same_combination_refreshed_from_actual_state"
            else:
                old_row = next((r for r in plan.rows if (r["v1_id"], r["v2_id"]) == previous), None)
                reason = "lower_feasible_cost" if old_row is not None and old_row["feasible"] else "previous_combination_infeasible"
            self._accept(plan, world, world.time+self.rolling.horizon)
            status = "SELECTED"
        else:
            remaining = 0. if self.active is None else self.active.valid_until-world.time
            if remaining > 1e-9:
                # Same selected behavior, existing maneuver/profile clocks, reconnected
                # to measured state; never extend the previous prediction deadline.
                retained = self._evaluate(world, remaining, self.active.specs)
            if retained is not None and retained.selected is not None:
                valid_until = self.active.valid_until
                self._accept(retained, world, valid_until)
                status, reason = "RETAINED", "new_candidates_infeasible_previous_remaining_revalidated"
            else:
                self.failed = True
                status, reason = "FAILED", "no_feasible_new_or_revalidated_previous_plan"
        self.continuations.append(retained)
        elapsed = clock.perf_counter()-started
        entry.update(status=status, reason=reason, selected=None if self.failed else self.active.ids,
                     selection_changed=not self.failed and previous is not None and self.active.ids != previous,
                     previous_plan_retained=status == "RETAINED", combinations=plan.rows,
                     previous_remaining_checks=None if retained is None else retained.rows,
                     valid_until_global=None if self.failed else self.active.valid_until,
                     actions_after=[asdict(a) if a is not None else None for a in self.actions],
                     planning_wall_time_s=elapsed)
        self.history.append(entry)
        print(f"Replan t={world.time:.2f}s {status}: {entry['selected']} ({reason}), {elapsed*1000:.2f} ms")
        if self.failed:
            raise SimulationStop(reason)
        # Grid-based scheduling avoids accumulated floating point clock drift.
        expiry_step = round(self.active.valid_until/self.scene.dt_sim)
        self.next_step = min(world.step+self.period_steps, expiry_step)

    def start(self, world):
        self._decide(world)
        self.capture(world)

    def __call__(self, world):
        if self.failed:
            raise SimulationStop("replanning already failed")
        if world.step >= self.next_step:
            self._decide(world)
        self.capture(world)
        command = self.tracker(world)
        self.curvature = command[:, 1]*self.scene.curv_scale
        return command

    def observe(self, world):
        if self.last_observed is not None and world.step > self.last_observed.step:
            self.acceleration = np.array([(car.v-old.v)/(world.time-self.last_observed.time)
                                          for car, old in zip(world.vehicles, self.last_observed.vehicles)])
        self.last_observed = world
        self.capture(world)

    def capture(self, world):
        if self.active is None:
            return
        local = world.time-self.active.time_origin
        refs = np.stack([ref.at_time(local) for ref in self.active.vehicles])
        acceleration = np.array([float(ref.profile.sample(local)[1]) for ref in self.active.vehicles])
        error = np.array([ref.path.project((car.s, car.d))[1] for car, ref in zip(world.vehicles, self.active.vehicles)])
        self.records[world.step] = (refs, acceleration, error, len(self.active_plans)-1)

    def compare(self, rollout):
        if self.active is not None:
            records = [self.records[i] for i in range(len(rollout.arrays["time"]))]
            refs = np.stack([r[0] for r in records])
            errors = np.stack([r[2] for r in records])
            actual = rollout.arrays["vehicles"]
            speed_error = actual[:, :, 3]-refs[:, :, 3]
            s_error = actual[:, :, 0]-refs[:, :, 0]
            rollout.arrays.update(reference_states=refs, reference_acceleration=np.stack([r[1] for r in records]),
                                  path_error=errors, speed_error=speed_error, s_error=s_error,
                                  active_plan_index=np.array([r[3] for r in records]),
                                  plan_selection_ids=np.asarray([p.ids for p in self.active_plans]),
                                  path_V1=refs[:, 0, :2], path_V2=refs[:, 1, :2])
            for index, plan in enumerate(self.active_plans):
                for i, name in enumerate(("V1", "V2")):
                    rollout.arrays[f"plan_{index:03d}_path_{name}"] = plan.vehicles[i].path.points
            metrics = {"reference_semantics": "reference active for outgoing input at each state; terminal state uses last active plan"}
            for i, name in enumerate(("V1", "V2")):
                target = self.active.vehicles[i].profile.target
                metrics[name] = {"max_path_error_m": float(errors[:, i].max()),
                                 "max_speed_tracking_error_mps": float(np.abs(speed_error[:, i]).max()),
                                 "max_s_tracking_error_m": float(np.abs(s_error[:, i]).max()),
                                 "final_speed_error_mps": abs(rollout.final_state.vehicles[i].v-target),
                                 "final_reference_speed_error_mps": float(abs(speed_error[-1, i])),
                                 "target_speed_mps": target,
                                 "final_lateral_error_m": abs(rollout.final_state.vehicles[i].d-self.scene.lane_d(self.actions[i].target_lane))}
            rollout.metrics["tracking"] = metrics
        elapsed = np.array([entry["planning_wall_time_s"] for entry in self.history])
        jumps = np.abs(np.diff(rollout.arrays["inputs"], axis=0))
        boundary = np.array([entry["step"]-1 for entry in self.history if 0 < entry["step"] < len(rollout.arrays["inputs"])], dtype=int)
        jump_max = np.max(jumps, axis=(0, 1)).tolist() if len(jumps) else [0., 0.]
        boundary_max = np.max(jumps[boundary], axis=(0, 1)).tolist() if len(boundary) else [0., 0.]
        rollout.metrics["replanning"] = {
            "status": "FAILED" if self.failed else ("COMPLETED" if rollout.metrics["duration"] >= self.scene.T_demo else "ENVIRONMENT_TERMINATED"),
            "decision_count": len(self.history), "selection_changes": sum(e["selection_changed"] for e in self.history),
            "retained_count": sum(e["previous_plan_retained"] for e in self.history),
            "failed_count": sum(e["status"] == "FAILED" for e in self.history),
            "planning_wall_time_mean_s": float(elapsed.mean()), "planning_wall_time_max_s": float(elapsed.max()),
            "planning_over_period_count": int(np.sum(elapsed > self.rolling.period)),
            "max_input_step_change": dict(acceleration_mps2=jump_max[0], curvature_per_m=jump_max[1]),
            "max_input_change_at_replan": dict(acceleration_mps2=boundary_max[0], curvature_per_m=boundary_max[1]),
            "time_model": "synchronous decisions; simulated time is frozen during CPU planning; no real-time deadline guarantee",
            "failure_semantics": "logical simulation termination, not a safe stop or verified fallback",
        }

    def save(self, out):
        for index, (entry, plan, retained) in enumerate(zip(self.history, self.attempts, self.continuations)):
            save_plan(plan, out/"plans"/f"{index:03d}", entry["global_time"], print_table=False)
            if retained is not None:
                save_plan(retained, out/"plans"/f"{index:03d}"/"previous_remaining", entry["global_time"], print_table=False)
        metadata = {"parameters": self.rolling.to_dict(), "history": self.history,
                    "time_basis": "history.global_time absolute; candidate time and check first_violation_time relative to each decision; first_violation_global_time is absolute",
                    "continuation_policy": "reconnect the previous selected behavior to actual state and recheck only its original remaining horizon; no unvalidated action",
                    "switch_policy": "minimum feasible cost and existing ID tie rule; no cost hysteresis or switch penalty",
                    "state_reset": False}
        (out/"replanning_history.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        columns = ("index", "global_time", "step", "status", "selected", "reason", "selection_changed",
                   "previous_plan_retained", "valid_until_global", "planning_wall_time_s")
        with (out/"replanning_history.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            writer.writerows({key: row[key] for key in columns} for row in self.history)

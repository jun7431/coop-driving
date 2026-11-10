"""Run the v3 controlled scene or the compatible Student Kit simulator."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path

import numpy as np
import torch

from .controller import compute_action, compute_actions
from .sim import SimConfig, VecEnv
from .sim.data import load_subset, scenario_files
from .sim.env import EPISODE_KEYS
from .sim.rollout import run_episodes
from .tracking import DEMO_MODES, TrackingController, TrackingReferences
from .v3_env import V3Env
from .v3_rollout import run_simulation
from .v3_scene import DEFAULT_CONFIG, configure_replanning


def main(argv=None):
    parser = argparse.ArgumentParser(description="Two-vehicle simulation scaffold")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "simulate"):
        command = commands.add_parser(name)
        command.add_argument("--scenario", choices=("v3", "kit"), default="v3",
                             help="v3: two controlled vehicles (default); kit: external .npz data")
        command.add_argument("--config", type=Path, help="Complete v3 TOML config; defaults to packaged configs/v3.toml")
        command.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                             help="Override a v3 config value, e.g. --set v1=0")
        command.add_argument("--data", type=Path, help="Directory containing .npz scenarios (kit only)")
        command.add_argument("--token", help="Kit scenario filename without .npz; defaults to the first file")
    simulate = commands.choices["simulate"]
    simulate.add_argument("--out", type=Path, default=Path("outputs/episode"))
    simulate.add_argument("--gif", action="store_true")
    behavior = simulate.add_mutually_exclusive_group()
    behavior.add_argument("--demo", choices=DEMO_MODES,
                          help="Automatic pure-pursuit/speed tracking demo (v3 only); default: zero-input hook")
    behavior.add_argument("--plan", action="store_true",
                          help="Share/evaluate candidate pairs once at t=0, then track the selected pair (v3 only)")
    behavior.add_argument("--replan", action="store_true", help="Periodically regenerate candidates from actual state (v3 only)")
    for vehicle in ("v1", "v2"):
        simulate.add_argument(f"--action-{vehicle}", nargs=2, type=float, metavar=("ACCEL", "CURVATURE"),
                             help=f"Constant normalized {vehicle.upper()} input for a manual experiment; clips to [-1, 1]")
        simulate.add_argument(f"--action-{vehicle}-duration", type=float, metavar="SECONDS",
                             help=f"Apply --action-{vehicle} from t=0 for SECONDS, then use zero input; "
                                  "must be a nonnegative multiple of dt_sim. Does not end the simulation.")
    args = parser.parse_args(argv)

    try:
        if args.scenario == "v3":
            if args.data is not None or args.token is not None:
                raise ValueError("The v3 scene uses --config/--set. For external data use --scenario kit.")
            scene, tracking_config, planning_config, rolling_config = configure_replanning(args.set, args.config)
            env = V3Env(scene)
            scene = env.scene
            print(f"Initial-condition seed: {env.randomization_seed if env.randomization_seed is not None else 'disabled'}")
            if args.command == "simulate":
                if args.plan or args.replan:
                    if any(getattr(args, name) is not None for name in
                           ("action_v1", "action_v2", "action_v1_duration", "action_v2_duration")):
                        raise ValueError("--plan/--replan cannot use manual input overrides")
                    if args.plan and scene.T_demo > planning_config.horizon + 1e-9:
                        raise ValueError("--plan requires planning.horizon >= T_demo")
                    if args.out.exists() and any(args.out.iterdir()):
                        raise ValueError("--plan/--replan requires an empty/new --out directory to avoid mixing old execution artifacts")
                    if args.replan:
                        rolling_config.validate_grid(scene)
                        if planning_config.eval_dt > rolling_config.horizon:
                            raise ValueError("planning.eval_dt must not exceed replanning.horizon")
                references = TrackingReferences(scene, tracking_config, args.demo) if args.demo else None
                for name in ("action_v1", "action_v2"):
                    value = getattr(args, name)
                    if value is not None and not np.isfinite(np.asarray(value, dtype=np.float32)).all():
                        raise ValueError(f"--{name.replace('_', '-')} must contain finite float32 values")
                    duration = getattr(args, name + "_duration")
                    if duration is not None:
                        flag = "--" + name.replace("_", "-")
                        if value is None:
                            raise ValueError(f"{flag}-duration requires {flag}")
                        if not math.isfinite(duration) or duration < 0:
                            raise ValueError(f"{flag}-duration must be finite and nonnegative")
                        if not math.isclose(round(duration / scene.dt_sim) * scene.dt_sim, duration,
                                            rel_tol=1e-9, abs_tol=1e-12):
                            raise ValueError(f"{flag}-duration must be a multiple of dt_sim={scene.dt_sim:g}")
        else:
            if args.data is None or args.set or args.config is not None:
                raise ValueError("--scenario kit requires --data and does not accept --config/--set")
            if getattr(args, "plan", False) or getattr(args, "replan", False) or any(getattr(args, name, None) is not None for name in
                   ("action_v1", "action_v2", "action_v1_duration", "action_v2_duration", "demo")):
                raise ValueError("Vehicle input, --demo, --plan and --replan options are available only for --scenario v3")
            files = scenario_files(str(args.data))
            if not files:
                raise ValueError(f"No .npz scenarios found in {args.data}")
            token = args.token or sorted(files)[0]
            if token not in files:
                raise ValueError(f"Unknown scenario token: {token}")
            cfg = SimConfig()
            bank = load_subset(str(args.data), [token], cfg, verbose=False)
            if not np.isclose(bank.procs[0].dt, cfg.dt):
                raise ValueError("Scenario dt does not match the simulator dt")
    except (ValueError, OSError) as error:
        parser.error(str(error))

    if args.scenario == "v3":
        if args.command == "check":
            initial = env.get_state()
            for car in initial.vehicles:
                print(f"{car.id}: s={car.s:g}, d={car.d:g}, v={car.v:g}")
            print(f"3 lanes | accident s={initial.accident.s:g}, d={initial.accident.d:g} | turn s={initial.road.turn_s:g}")
            if env.done:
                print(f"Initial state terminates the demo: collision={env.collisions}, offroad={env.offroad}")
            else:
                env.step(np.zeros((2, 2)))
                print(f"Simulation ready: two independently controlled vehicles, dt={scene.dt_sim:g}s")
                print("Checked one simultaneous step with zero input.")
            return
        if args.replan:
            from .replanning import ReplanningController
            controller = ReplanningController(scene, tracking_config, planning_config, rolling_config)
            _simulate_v3(args, env, controller, replanner=controller)
        elif args.plan:
            from .planning import SelectedReferences, plan_once, save_plan
            from .planning_viz import render_candidates
            plan = plan_once(scene, tracking_config, planning_config, env.get_state())
            save_plan(plan, args.out, initialization={
                "seed": env.randomization_seed, "baseline_config": env.base_scene.to_dict(),
                "parameters": scene.to_dict(), "initial_state": env.get_state().to_dict(),
            })
            os.environ.setdefault("MPLCONFIGDIR", str(args.out.resolve() / ".mplconfig"))
            render_candidates(scene, plan, args.out)
            if plan.selected is None:
                print(f"INFEASIBLE: execution not started. Saved evaluation: {args.out.resolve()}")
                return
            _simulate_v3(args, env, SelectedReferences(scene, tracking_config, plan), plan)
        else:
            _simulate_v3(args, env, references)
        return

    if args.command == "check":
        env = VecEnv(bank, cfg, auto_reset=False)
        obs, _, _, _ = env.step(torch.zeros((1, 2), device=env.device))
        print(f"Simulation ready: {token}, obs={tuple(obs.shape)}, dt={cfg.dt}s")
        print("Checked one step with zero input; no driving controller was used.")
        return
    _simulate_kit(args, bank, cfg, token, parser)


def _simulate_v3(args, env, references, plan=None, replanner=None):
    base_controller = TrackingController(references) if references is not None else compute_actions

    def controller(state):
        actions = torch.as_tensor(base_controller(state), dtype=torch.float32).clone()
        if actions.shape != (2, 2):
            raise ValueError("compute_actions must return shape (2, 2), rows V1 then V2")
        for i, override in enumerate((args.action_v1, args.action_v2)):
            if override is not None:
                duration = (args.action_v1_duration, args.action_v2_duration)[i]
                if duration is None or state.step < round(duration / env.scene.dt_sim):
                    actions[i] = torch.tensor(override, dtype=torch.float32)
                else:
                    actions[i] = 0.0
        return actions

    monitor = None
    if plan is not None or replanner is not None:
        from .feasibility import RuntimeSafetyMonitor
        monitor = RuntimeSafetyMonitor(plan.config if plan is not None else replanner.planning_config)
    def observe(state):
        if monitor is not None:
            monitor(state)
        if replanner is not None:
            replanner.observe(state)
    result = run_simulation(env, replanner if replanner is not None else controller,
                            observer=observe if monitor is not None else None)
    if references is not None:
        references.compare(result)
    if plan is not None or replanner is not None:
        from .feasibility import check_execution
        check_execution(result, env.scene, plan.config if plan is not None else replanner.planning_config, monitor)
    args.out.mkdir(parents=True, exist_ok=True)
    metadata = {
        "schema_version": 2, "scenario": "v3", "token": "v3_two_controlled",
        "config_file": str((args.config or DEFAULT_CONFIG).resolve()),
        "parameters": env.scene.to_dict(), "metrics": result.metrics,
        "initialization": {"seed": env.randomization_seed, "baseline_config": env.base_scene.to_dict()},
        "initial_state": result.initial_state.to_dict(), "final_state": result.final_state.to_dict(),
        "events": result.events, "mode": "two controlled vehicles; no planner or project score",
        "input_overrides": {"V1": args.action_v1, "V2": args.action_v2},
        "input_override_durations": {"V1": args.action_v1_duration, "V2": args.action_v2_duration},
        "trajectory_schema": {
            "vehicle_ids": ["V1", "V2"], "vehicles": "(N+1, 2, 4): s [m], d [m], yaw [rad], v [m/s]",
            "states": "V1 only, same columns as vehicles",
            "V2": "s, d, yaw, vx, vy (actual states; legacy column layout)",
            "accident": "s, d, yaw, vx, vy (stationary)",
            "requested_actions": "(N, 2, 2): normalized commands before clipping",
            "actions": "(N, 2, 2): normalized commands clipped to [-1, 1]",
            "inputs": "(N, 2, 2): acceleration command [m/s^2], curvature [1/m]",
            "effective_acceleration": "(N, 2): actual delta-v / dt after speed clipping",
            "timing": "input_time[k] = time[k]; input[k] advances vehicles[k] to vehicles[k+1]",
        },
    }
    if references is not None:
        metadata.update({
            "mode": f"tracking demo: {args.demo}; fixed references, pure pursuit and speed feedback",
            "tracking_parameters": references.config.to_dict(),
            "tracking_schema": {
                "reference_states": "(N+1, 2, 4): nominal vehicle-center s, d, yaw, speed at time[k]",
                "reference_acceleration": "(N+1, 2): profile acceleration [m/s^2] at time[k]",
                "path_V1/path_V2": "fixed planned center path points (including lookahead extension)",
                "path_error": "(N+1, 2): minimum Euclidean distance to the reference polyline [m]",
                "speed_error": "(N+1, 2): actual speed minus time-indexed reference speed [m/s]",
                "s_error": "(N+1, 2): actual s minus time-indexed reference s [m]",
                "final_speed_error_mps": "absolute error to the profile's final target, including early termination",
            },
        })
    if plan is not None:
        metadata.update(mode="one-shot candidate selection; fixed references, pure pursuit and speed feedback",
                        selected_candidates=plan.selected, planning_status=plan.status,
                        planning_parameters=plan.config.to_dict(), execution_performed=True)
        metadata["trajectory_schema"].update({
            "runtime_pair_gap": "(N+1,3) longitudinal projected bumper gap [m]; V1:V2,V1:accident,V2:accident",
            "runtime_pair_required_gap": "(N+1,3) min_gap+headway*follower_speed [m]",
            "runtime_pair_shared_lane": "(N+1,3) gap constraint active if any occupied lane is shared",
        })
    if replanner is not None:
        metadata.update(schema_version=3, mode="periodic candidate regeneration from actual state",
                        planning_parameters=replanner.planning_config.to_dict(),
                        replanning_parameters=replanner.rolling.to_dict(),
                        execution_performed=bool(result.metrics["length"]),
                        planning_status=result.metrics["replanning"]["status"])
        metadata["trajectory_schema"].update({
            "active_plan_index": "(N+1): index of active plan for outgoing input; terminal state uses last plan",
            "plan_selection_ids": "(P,2): candidate IDs of accepted plans; active_plan_index selects a row",
            "plan_XXX_path_V1/V2": "full paths for each accepted plan, including lookahead extension",
            "reference_states": "(N+1,2,4): time-varying active reference, relative to each plan's global origin",
            "runtime_pair_*": "same pair gap/required gap/shared-lane definitions as --plan",
        })
        replanner.save(args.out)
    (args.out / "metrics.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    np.savez_compressed(args.out / "trajectory.npz", **result.arrays)
    os.environ.setdefault("MPLCONFIGDIR", str(args.out.resolve() / ".mplconfig"))
    from .v3_viz import render_scene
    render_scene(env.scene, result, args.out, gif=args.gif)
    if "reference_states" in result.arrays:
        from .tracking_viz import render_tracking
        render_tracking(env.scene, result, args.out)
    if replanner is not None:
        from .replanning_viz import render_replanning
        from .planning_viz import render_candidates
        render_replanning(replanner, result, args.out)
        render_candidates(env.scene, replanner.attempts[0], args.out)
    if plan is not None:
        from .planning_viz import render_gaps
        render_gaps(plan, result, args.out)
    if plan is not None or replanner is not None:
        from .st_viz import render_st
        render_st(result, plan.config if plan is not None else replanner.planning_config, args.out,
                  history=replanner.history if replanner is not None else None)
        runtime = result.metrics["runtime_checks"]
        print(f"Actual sampled constraint check: {'no violation' if runtime['feasible'] else 'VIOLATION'}; "
              f"first={runtime['first_violation_time']}")
    print(f"Saved results: {args.out.resolve()}")
    print(f"Duration: {result.metrics['duration']:.2f}s | collision={result.metrics['collision']} | offroad={result.metrics['offroad']}")
    speeds = [f"{start.id} speed: {start.v:.2f} -> {end.v:.2f} m/s"
              for start, end in zip(result.initial_state.vehicles, result.final_state.vehicles)]
    print(" | ".join(speeds))
    if replanner is not None:
        summary = result.metrics["replanning"]
        print(f"Replanning: {summary['status']} | decisions={summary['decision_count']} | "
              f"changes={summary['selection_changes']} | retained={summary['retained_count']} | "
              f"CPU mean/max={1000*summary['planning_wall_time_mean_s']:.2f}/{1000*summary['planning_wall_time_max_s']:.2f} ms")
    if "tracking" in result.metrics:
        for name in ("V1", "V2"):
            tracking = result.metrics["tracking"][name]
            print(f"{name}: max path error={tracking['max_path_error_m']:.6f} m | "
                  f"final speed error={tracking['final_speed_error_mps']:.6f} m/s")


def _simulate_kit(args, bank, cfg, token, parser):
    try:
        result = run_episodes(bank, compute_action, [0], cfg, record=True)
    except NotImplementedError as error:
        parser.error(str(error))
    metrics = {key: float(result[key][0]) for key in EPISODE_KEYS}
    args.out.mkdir(parents=True, exist_ok=True)
    metadata = {"token": token, "scenario": "kit", "simulation": cfg.to_dict(), "metrics": metrics}
    (args.out / "metrics.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    length = int(metrics["length"])
    trajectory = result["traj"][0, :length + 1]
    np.savez_compressed(args.out / "trajectory.npz", states=trajectory)
    if args.gif:
        os.environ.setdefault("MPLCONFIGDIR", str(args.out.resolve() / ".mplconfig"))
        from .sim.viz import animate
        animate(bank, 0, {"controller": {"traj": trajectory, "n": length, **metrics}},
                str(args.out / "episode.gif"), dt=cfg.dt, fps=round(1 / cfg.dt))
    print(f"Saved results: {args.out.resolve()}")
    print(f"Duration: {length * cfg.dt:.2f}s | collision={bool(metrics['collision'])} | offroad={bool(metrics['offroad'])}")


if __name__ == "__main__":
    main()

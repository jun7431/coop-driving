"""Run the closed-loop cooperative planner (v3 scene) or the Student Kit simulator."""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import warnings
from pathlib import Path

import numpy as np
import torch

from .config import load_config
from .scene import initial_state, obstacle_names, sample_scene
from .sim import SimConfig, VecEnv
from .sim.data import load_subset, scenario_files
from .sim.env import EPISODE_KEYS
from .sim.rollout import run_episodes

OUTPUT_ROOT = Path("outputs")
EPISODE_PREFIX = "ep"


def kit_zero_action(obs: torch.Tensor, env) -> torch.Tensor:
    """Kit hook: zero acceleration and curvature, normalized as (N, 2)."""
    return env.v.new_zeros((env.num_envs, 2))


def next_episode_dir(root: Path = OUTPUT_ROOT) -> Path:
    """root/epN with N one above the largest existing epN (ep1 when none exist)."""
    pattern = re.compile(rf"{re.escape(EPISODE_PREFIX)}(\d+)")
    numbers = [int(m.group(1)) for p in root.glob(f"{EPISODE_PREFIX}*")
               if p.is_dir() and (m := pattern.fullmatch(p.name))] if root.is_dir() else []
    return root / f"{EPISODE_PREFIX}{max(numbers, default=0) + 1}"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Cooperative trajectory planning for two vehicles")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "simulate"):
        command = commands.add_parser(name)
        command.add_argument("--scenario", choices=("v3", "kit"), default="v3",
                             help="v3: three-lane cooperative scene (default); kit: external .npz data")
        command.add_argument("--config", type=Path, help="Complete TOML config; defaults to configs/v3.toml")
        command.add_argument("--set", action="append", default=[], metavar="TABLE.KEY=VALUE",
                             help="Override one config value, e.g. --set cost.w_l=5")
        command.add_argument("--data", type=Path, help="Directory containing .npz scenarios (kit only)")
        command.add_argument("--token", help="Kit scenario filename without .npz; defaults to the first file")
    simulate = commands.choices["simulate"]
    simulate.add_argument("--out", type=Path, default=None,
                          help="New or empty output directory; defaults to the next outputs/epN")
    simulate.add_argument("--gif", action="store_true", help="Also write episode.gif and candidates.gif")
    args = parser.parse_args(argv)

    if args.scenario == "kit":
        return _kit(args, parser)
    try:
        if args.data is not None or args.token is not None:
            raise ValueError("The v3 scene uses --config/--set. For external data use --scenario kit.")
        config = load_config(args.set, args.config)
        if (args.command == "simulate" and args.out is not None
                and args.out.exists() and any(args.out.iterdir())):
            raise ValueError(f"{args.out} is not empty; use a new output directory")
    except (ValueError, OSError) as error:
        parser.error(str(error))

    if args.command == "check":
        scene, seed = sample_scene(config)
        world = initial_state(scene)
        for name in ("E", "O"):
            state = getattr(world, name)
            print(f"{name}: p_x={state.p_x:g}, p_y={state.p_y:g}, v={state.v:g}")
        for name, obstacle in zip(obstacle_names(len(world.extras)), world.obstacles):
            print(f"{name}: p_x={obstacle.p_x:g}, p_y={obstacle.p_y:g}, v_x={obstacle.v_x:g}")
        print(f"Initial-condition seed: {seed if seed is not None else 'disabled'}")
        print(f"Simulation ready: dt={scene.dt_sim:g}s, planning period={config.planner.h:g}s")
        return

    from .cooperation import UnsupportedSelection
    from .simulation import run_simulation, save_outputs, summary
    from .viz import render_all

    try:
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Solution may be inaccurate")
            result = run_simulation(config)
    except UnsupportedSelection as error:
        print(f"Stopped: {error}", file=sys.stderr)
        raise SystemExit(1)
    if args.out is None:
        args.out = next_episode_dir()
    save_outputs(result, args.out)
    os.environ.setdefault("MPLCONFIGDIR", str(args.out.resolve() / ".mplconfig"))
    render_all(args.out, gif=args.gif)
    info = summary(result)
    print(f"Saved results: {args.out.resolve()}")
    print(f"Initial-condition seed: {result.seed if result.seed is not None else 'disabled'}")
    contacts = {k: v for k, v in info["first_contact"].items() if v is not None}
    print(f"Contact: {contacts or 'none'} | Fallback: {info['fallback_time']} | "
          f"selected pairs: {info['selected_pair_counts']} | "
          f"deadline missed cycles: {info['deadline_missed_cycles']['any']}")


def _kit(args, parser):
    try:
        if args.data is None or args.set or args.config is not None:
            raise ValueError("--scenario kit requires --data and does not accept --config/--set")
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
    if args.command == "check":
        env = VecEnv(bank, cfg, auto_reset=False)
        obs, _, _, _ = env.step(torch.zeros((1, 2), device=env.device))
        print(f"Simulation ready: {token}, obs={tuple(obs.shape)}, dt={cfg.dt}s")
        print("Checked one step with zero input; no driving controller was used.")
        return
    try:
        result = run_episodes(bank, kit_zero_action, [0], cfg, record=True)
    except NotImplementedError as error:
        parser.error(str(error))
    metrics = {key: float(result[key][0]) for key in EPISODE_KEYS}
    if args.out is None:
        args.out = next_episode_dir()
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

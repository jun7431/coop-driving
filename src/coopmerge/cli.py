"""Minimal simulator checks and an entry point for a user-supplied controller."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import numpy as np
import torch

from .controller import compute_action
from .sim import SimConfig, VecEnv
from .sim.data import load_subset, scenario_files
from .sim.env import EPISODE_KEYS
from .sim.rollout import run_episodes


def main(argv=None):
    parser = argparse.ArgumentParser(description="Student Kit simulator scaffold")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "simulate"):
        command = commands.add_parser(name)
        command.add_argument("--scenario", choices=("v3", "kit"), default="v3",
                             help="v3: parameter-defined three-lane scene (default); kit: external .npz data")
        command.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                             help="Override a v3 scene parameter, e.g. --set D_acc=400")
        command.add_argument("--data", type=Path, help="Directory containing .npz scenarios (kit only)")
        command.add_argument("--token", help="Scenario filename without .npz; defaults to the first file")
    simulate = commands.choices["simulate"]
    simulate.add_argument("--out", type=Path, default=Path("outputs/episode"))
    simulate.add_argument("--gif", action="store_true")
    args = parser.parse_args(argv)

    try:
        scene = None
        if args.scenario == "v3":
            if args.data is not None or args.token is not None:
                raise ValueError("The v3 scene uses parameters, not Kit data. Remove --data/--token, "
                                 "or use --scenario kit to replay an existing Kit scenario.")
            from .v3_scene import build_scene, configure
            scene = configure(args.set)
            bank, cfg = build_scene(scene)
            token = bank.tokens[0]
        else:
            if args.data is None or args.set:
                raise ValueError("--scenario kit requires --data and does not accept --set")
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
    except (ValueError, FileNotFoundError) as error:
        parser.error(str(error))

    if args.command == "check":
        env = VecEnv(bank, cfg, auto_reset=False)
        obs, _, _, _ = env.step(torch.zeros((1, 2), device=env.device))
        print(f"Simulation ready: {token}, obs={tuple(obs.shape)}, dt={cfg.dt}s")
        if scene:
            print(f"3 lanes | V1: lane 2, s=0, v1={scene.v1:g} | "
                  f"V2: lane 1, s=-{scene.D_2:g}, v2={scene.v2:g} | "
                  f"Accident: lane 2, s={scene.D_acc:g}")
        print("Checked one step with zero input; no driving controller was used.")
        return

    try:
        result = run_episodes(bank, compute_action, [0], cfg, record=True)
    except NotImplementedError as error:
        parser.error(str(error))
    metrics = {key: float(result[key][0]) for key in EPISODE_KEYS}
    args.out.mkdir(parents=True, exist_ok=True)
    metadata = {"token": token, "scenario": args.scenario, "simulation": cfg.to_dict(), "metrics": metrics}
    if scene:
        metadata.update({"parameters": scene.to_dict(), "lane_count": 3,
                         "initial_actors": {
                             "V1": {"s": 0.0, "d": 0.0, "v": scene.v1, "lane": 2},
                             "V2": {"s": -scene.D_2, "d": scene.W, "v": scene.v2, "lane": 1},
                             "accident": {"s": scene.D_acc, "d": 0.0, "v": 0.0, "lane": 2}},
                         "mode": "initial-velocity scene demo; negotiation not implemented",
                         "V2_motion": "constant-velocity replay"})
    (args.out / "metrics.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    length = int(metrics["length"])
    trajectory = result["traj"][0, :length + 1]
    if scene:
        np.savez_compressed(args.out / "trajectory.npz", states=trajectory,
                            V2=bank.agents[0, 0, :length + 1].cpu().numpy(),
                            accident=bank.agents[0, 1, :length + 1].cpu().numpy(),
                            time=np.arange(length + 1) * cfg.dt)
    else:
        np.savez_compressed(args.out / "trajectory.npz", states=trajectory)
    os.environ.setdefault("MPLCONFIGDIR", str(args.out.resolve() / ".mplconfig"))
    if scene:
        from .v3_viz import render_scene
        render_scene(bank, scene, trajectory, metrics, args.out, gif=args.gif)
    elif args.gif:
        from .sim.viz import animate
        animate(bank, 0, {"controller": {"traj": trajectory, "n": length, **metrics}},
                str(args.out / "episode.gif"), dt=cfg.dt, fps=round(1 / cfg.dt))
    print(f"Saved results: {args.out.resolve()}")
    print(f"Duration: {length * cfg.dt:.2f}s | collision={bool(metrics['collision'])} | offroad={bool(metrics['offroad'])}")


if __name__ == "__main__":
    main()

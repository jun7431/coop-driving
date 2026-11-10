"""Decision history, CPU timing, applied inputs and actual safety gaps."""
import numpy as np


def render_replanning(controller, rollout, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .feasibility import PAIR_IDS

    time = rollout.arrays["time"]
    history = controller.history
    decision_time = [row["global_time"] for row in history]
    choices = sorted({tuple(row["selected"]) for row in history if row["selected"] is not None})
    style = {"font.family": "DejaVu Sans", "axes.spines.top": False, "axes.spines.right": False,
             "axes.labelcolor": "#65778A", "xtick.color": "#65778A", "ytick.color": "#65778A"}
    def figure(title, rows, height=8):
        fig, axes = plt.subplots(rows, 1, figsize=(12.8, height), facecolor="#F3F5F8", squeeze=False)
        axes = axes[:, 0]
        fig.subplots_adjust(left=.13, right=.97, top=.85, bottom=.11, hspace=.5)
        fig.text(.055, .95, "COOPMERGE  /  ROLLING PLANNING", color="#65778A", fontsize=10, weight="bold")
        fig.text(.055, .90, title, color="#182534", fontsize=23, weight="bold")
        for ax in axes:
            ax.grid(axis="y", alpha=.2)
            ax.set_xlim(0, max(float(time[-1]), controller.scene.dt_sim))
        return fig, axes

    with plt.rc_context(style):
        fig, axes = figure("Selected combinations & computation time", 2)
        if choices:
            y = [choices.index(tuple(row["selected"])) if row["selected"] is not None else np.nan for row in history]
            axes[0].step(decision_time+[float(time[-1])], y+[y[-1]], where="post", color="#7158DB")
            axes[0].scatter(decision_time, y, color="#7158DB", s=20)
            axes[0].set_yticks(range(len(choices)), [" / ".join(pair) for pair in choices])
            axes[0].set_ylim(-.5, max(.5, len(choices)-.5))
        for row in history:
            if row["status"] != "SELECTED":
                axes[0].axvline(row["global_time"], color="#D95F51", ls="--", alpha=.7)
                axes[0].text(row["global_time"], .95, row["status"], transform=axes[0].get_xaxis_transform(),
                             color="#D95F51", fontsize=8, va="top")
        axes[0].set(xlabel="Global simulation time [s]", ylabel="V1 / V2 candidate IDs")
        axes[1].bar(decision_time, [row["planning_wall_time_s"]*1000 for row in history],
                    width=controller.rolling.period*.5, color="#168C9F")
        axes[1].set(xlabel="Global simulation time [s]", ylabel="CPU wall time [ms]")
        fig.text(.055, .025, f"Period {controller.rolling.period:g} s · rolling horizon {controller.rolling.horizon:g} s. "
                 "Synchronous computation; simulation clock does not advance during planning.", color="#65778A", fontsize=9)
        fig.savefig(out/"replanning.png", dpi=140)
        plt.close(fig)


        fig, axes = figure("Applied acceleration & curvature", 2)
        for i, color in enumerate(("#7158DB", "#168C9F")):
            for column, ax in enumerate(axes):
                ax.plot(rollout.arrays["input_time"], rollout.arrays["inputs"][:, i, column], color=color, label=f"V{i+1}")
                for t in decision_time:
                    ax.axvline(t, color="#DCE3EB", lw=.7, zorder=0)
        axes[0].set(ylabel="Acceleration command [m/s²]", xlabel="Global simulation time [s]")
        axes[1].set(ylabel="Curvature command [1/m]", xlabel="Global simulation time [s]")
        for ax in axes:
            ax.legend(frameon=False)
        fig.savefig(out/"inputs.png", dpi=140)
        plt.close(fig)

        fig, axes = figure("Actual longitudinal bumper gaps", 3, height=10)
        for i, (ax, name) in enumerate(zip(axes, PAIR_IDS)):
            active = rollout.arrays["runtime_pair_shared_lane"][:, i]
            gap = np.where(active, rollout.arrays["runtime_pair_gap"][:, i], np.nan)
            required = np.where(active, rollout.arrays["runtime_pair_required_gap"][:, i], np.nan)
            ax.plot(time, gap, color="#7158DB", label="Actual gap")
            ax.plot(time, required, color="#D95F51", ls="--", label="Required gap")
            if not active.any():
                ax.text(.5, .5, "No shared occupied lane", transform=ax.transAxes, ha="center", color="#65778A")
            ax.set(title=name.replace(":", " / "), ylabel="Projected gap [m]", xlabel="Global simulation time [s]")
            ax.legend(frameon=False)
        fig.text(.055, .025, "Gaps are active only when rotated body projections share a lane. Planning and actual checks are recorded separately.",
                 color="#65778A", fontsize=9)
        fig.savefig(out/"gaps.png", dpi=140)
        plt.close(fig)


def compare_runs(runs, out):
    """Compare saved runs on their actual execution interval, not rolling future J.

    runs maps (scene label, mode label) to output directories. Same cost formula
    is applied to actual recorded states/acceleration and labeled as diagnostic.
    """
    import csv
    import json
    from pathlib import Path
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .planning import vehicle_cost

    rows, records = [], {}
    for (scene_label, mode), directory in runs.items():
        directory = Path(directory)
        data = json.loads((directory/"metrics.json").read_text())
        with np.load(directory/"trajectory.npz") as arrays:
            values = {key: arrays[key].copy() for key in arrays.files}
        records[(scene_label, mode)] = values
        params, metrics = data["planning_parameters"], data["metrics"]
        costs = []
        for i in (0, 1):
            weights = [params[f"w_{key}_v{i+1}"] for key in ("progress", "speed", "accel", "lane")]
            preferred_d = (2-params[f"preferred_lane_v{i+1}"])*data["parameters"]["W"]
            acceleration = np.r_[0., values["effective_acceleration"][:, i]]
            _, cost = vehicle_cost(values["time"], values["vehicles"][:, i], acceleration, preferred_d, weights)
            costs.append(cost)
        rolling = metrics.get("replanning", {})
        rows.append({"scene": scene_label, "mode": mode, "duration_s": metrics["duration"],
                     "final_v1_mps": float(values["vehicles"][-1, 0, 3]), "final_v2_mps": float(values["vehicles"][-1, 1, 3]),
                     "progress_v1_m": float(values["vehicles"][-1, 0, 0]-values["vehicles"][0, 0, 0]),
                     "progress_v2_m": float(values["vehicles"][-1, 1, 0]-values["vehicles"][0, 1, 0]),
                     "actual_interval_cost_v1": costs[0], "actual_interval_cost_v2": costs[1],
                     "actual_interval_combined_cost": costs[0]+params["lambda_v2"]*costs[1],
                     "collision": metrics["collision"], "offroad": metrics["offroad"],
                     "runtime_constraints_passed": metrics["runtime_checks"]["feasible"],
                     "min_pair_safety_margin_m": metrics["runtime_checks"]["constraints"]["safety_gap:V1:V2"]["minimum_margin"],
                     "max_v1_path_error_m": metrics["tracking"]["V1"]["max_path_error_m"],
                     "decision_count": rolling.get("decision_count", 1), "selection_changes": rolling.get("selection_changes", 0),
                     "planning_wall_time_mean_s": rolling.get("planning_wall_time_mean_s"),
                     "planning_wall_time_max_s": rolling.get("planning_wall_time_max_s")})
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out/"comparison.json").write_text(json.dumps({"rows": rows,
        "cost_scope": "same objective applied post hoc to ACTUAL recorded interval; not predicted rolling-horizon costs",
        "path_error_scope": "distance to each mode's own active reference; paths differ across modes"}, indent=2, allow_nan=False)+"\n")
    with (out/"comparison.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    scenes = sorted({label for label, _ in runs})
    fig, axes = plt.subplots(3, len(scenes), figsize=(13, 9), squeeze=False, facecolor="#F3F5F8")
    fig.subplots_adjust(left=.08, right=.98, top=.87, bottom=.1, hspace=.45, wspace=.25)
    fig.suptitle("One-shot & rolling planning · actual execution", fontsize=21, color="#182534")
    for i, scene_label in enumerate(scenes):
        modes = [(mode, values) for (label, mode), values in records.items() if label == scene_label]
        for (mode, values), color in zip(modes, ("#7158DB", "#168C9F", "#D95F51")):
            t = values["time"]
            axes[0, i].plot(t, values["vehicles"][:, 0, 1], color=color, label=mode)
            axes[1, i].plot(t, values["vehicles"][:, 1, 3], color=color, label=mode)
            active = values["runtime_pair_shared_lane"][:, 0]
            margin = values["runtime_pair_gap"][:, 0]-values["runtime_pair_required_gap"][:, 0]
            axes[2, i].plot(t, np.where(active, margin, np.nan), color=color, label=mode)
        axes[0, i].set_title(scene_label)
        for ax, ylabel in zip(axes[:, i], ("V1 lateral position d [m]", "V2 speed [m/s]", "V1/V2 safety margin [m]")):
            ax.set(xlabel="Global simulation time [s]", ylabel=ylabel)
            ax.grid(alpha=.2)
            ax.legend(frameon=False)
    fig.text(.06, .025, "Safety margin is drawn only for shared-lane samples. Comparisons cover the actual 15 s demo, not the 2000 m goal.", color="#65778A", fontsize=9)
    fig.savefig(out/"comparison.png", dpi=140)
    plt.close(fig)

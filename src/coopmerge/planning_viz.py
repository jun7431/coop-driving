"""Candidate comparisons and selected-plan versus execution gap diagnostics."""
from pathlib import Path

import numpy as np


def render_candidates(scene, plan, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    style = {"font.family": "DejaVu Sans", "axes.spines.top": False, "axes.spines.right": False,
             "axes.labelcolor": "#65778A", "xtick.color": "#65778A", "ytick.color": "#65778A"}
    with plt.rc_context(style):
        fig, axes = plt.subplots(2, 2, figsize=(13, 8), facecolor="#F3F5F8")
        fig.subplots_adjust(left=.08, right=.97, top=.83, bottom=.12, hspace=.44, wspace=.25)
        fig.text(.06, .945, "COOPMERGE  /  CANDIDATE EVALUATION", color="#65778A", fontsize=10, weight="bold")
        fig.text(.06, .895, "Reference candidates", color="#182534", fontsize=24, weight="bold")
        messages = {message.sender: message for message in plan.messages}
        invalid = []
        for i, name in enumerate(("V1", "V2")):
            candidates = sorted(messages[name].candidates, key=lambda c: c.id)
            cmap = plt.get_cmap("Purples" if i == 0 else "GnBu")
            colors = cmap(np.linspace(.55, .88, len(candidates)))
            for candidate, color in zip(candidates, colors):
                if candidate.error:
                    invalid.append(f"{name}/{candidate.id}: {candidate.error}")
                    continue
                chosen = plan.selected is not None and plan.selected[i] == candidate.id
                label = candidate.id + (" · selected" if chosen else "")
                line = {"color": color, "lw": 2.6 if chosen else 1.5, "ls": "-" if chosen else "--", "label": label}
                axes[0, i].plot(candidate.states[:, 0], candidate.states[:, 1], **line)
                axes[1, i].plot(plan.time, candidate.states[:, 3], **line)
            for ax in axes[:, i]:
                ax.set_facecolor("white")
                ax.grid(axis="y", color="#DCE3EB", alpha=.65)
                ax.spines[["left", "bottom"]].set_color("#DCE3EB")
                if ax.lines:
                    ax.legend(frameon=False, fontsize=9)
            axes[0, i].set(title=f"{name} · center paths (lateral scale expanded)",
                           xlabel="Longitudinal position s [m]", ylabel="Lateral position d [m]",
                           ylim=(-1.6*scene.W, 1.6*scene.W))
            for boundary in (-1.5*scene.W, -.5*scene.W, .5*scene.W, 1.5*scene.W):
                axes[0, i].axhline(boundary, color="#DCE3EB", lw=1, zorder=0)
            axes[0, i].scatter(scene.accident_s, scene.lane_d(scene.accident_lane), marker="X", color="#D95F51", s=45)
            axes[1, i].set(title=f"{name} · speed profiles", xlabel="Evaluation time [s]", ylabel="Speed [m/s]")
        selection = " / ".join(plan.selected) if plan.selected is not None else "INFEASIBLE · execution not started"
        fig.text(.06, .055, f"Selected: {selection}. Checks apply to sampled references over [0, {plan.time[-1]:g}] s only.",
                 color="#65778A", fontsize=10)
        if invalid:
            fig.text(.06, .025, f"{len(invalid)} reference generation error(s); see selection.json for details.",
                     color="#D95F51", fontsize=9)
        fig.savefig(out/"candidate_comparison.png", dpi=140)
        plt.close(fig)


def render_gaps(plan, rollout, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .feasibility import PAIR_IDS

    planned = plan.checks[plan.selected].arrays
    actual = rollout.arrays
    with plt.rc_context({"font.family": "DejaVu Sans", "axes.spines.top": False, "axes.spines.right": False}):
        fig, axes = plt.subplots(3, 1, figsize=(12.8, 9), facecolor="#F3F5F8")
        fig.subplots_adjust(left=.09, right=.97, bottom=.10, top=.85, hspace=.50)
        fig.text(.06, .95, "COOPMERGE  /  PLAN & EXECUTION", color="#65778A", fontsize=10, weight="bold")
        fig.text(.06, .902, "Longitudinal bumper gaps", color="#182534", fontsize=23, weight="bold")
        for i, (ax, name) in enumerate(zip(axes, PAIR_IDS)):
            for time, values, prefix, color, title in (
                (plan.time, planned, "", "#8898AA", "Plan"),
                (actual["time"], actual, "runtime_", "#7158DB", "Actual"),
            ):
                active = values[prefix+"pair_shared_lane"][:, i]
                gap = np.where(active, values[prefix+"pair_gap"][:, i], np.nan)
                required = np.where(active, values[prefix+"pair_required_gap"][:, i], np.nan)
                ax.plot(time, gap, color=color, lw=2, label=f"{title} gap")
                ax.plot(time, required, color=color, lw=1.4, ls="--", label=f"{title} required")
            if not planned["pair_shared_lane"][:, i].any() and not actual["runtime_pair_shared_lane"][:, i].any():
                ax.text(.5, .5, "No shared occupied lane in recorded samples", transform=ax.transAxes,
                        ha="center", color="#65778A")
            ax.axhline(0, lw=.7, color="#DCE3EB")
            ax.set(title=name.replace(":", "  /  "), xlabel="Time [s]", ylabel="Projected gap [m]",
                   xlim=(0, plan.time[-1]), facecolor="white")
            ax.grid(alpha=.2)
            ax.legend(loc="best", ncol=2, frameon=False, fontsize=8)
        fig.text(.06, .035, "Only shared-lane intervals are drawn. Required gap uses the current follower at each sample; blank intervals are inactive.",
                 fontsize=9, color="#65778A")
        fig.savefig(out/"gaps.png", dpi=140)
        plt.close(fig)

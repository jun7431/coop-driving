"""Figures of a closed-loop run, drawn from the saved outputs (steps.npz, cycles.json).

scene.png      driven paths of E and O on the three-lane road (lateral axis exaggerated)
states.png     p_y, v and the commands (a, kappa) of E and O over time
decisions.png  per-cycle mode and selected candidate of E and O, Fallback and ties
compute_time.png per-cycle planning + selection time of E and O against the time budget
episode.gif    top view following E, with the trajectory each vehicle tracks (optional)
candidates.gif same view with every feasible candidate per cycle, selected pair highlighted (optional)
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

# Validated categorical slots 1-2 (dataviz reference palette); S is a neutral obstacle.
COLORS = {"E": "#2a78d6", "O": "#eb6834", "S": "#52514e"}
INK, MUTED, GRID, SURFACE, ROAD = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb", "#f0efec"
LABELS = ("L", "R", "K", "A", "C", "D")


def _style():
    import matplotlib

    matplotlib.use("Agg")
    return matplotlib.rc_context({
        "font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "axes.spines.top": False, "axes.spines.right": False,
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "legend.frameon": False, "lines.linewidth": 2.0,
    })


def load(out: Path):
    out = Path(out)
    with np.load(out / "steps.npz") as z:
        steps = {k: z[k] for k in z.files}
    cycles = json.loads((out / "cycles.json").read_text())
    metrics = json.loads((out / "metrics.json").read_text())
    return steps, cycles, metrics


def _road(ax, scene, x0, x1):
    W = scene["W_lane"]
    ax.axhspan(-1.5 * W, 1.5 * W, color=ROAD, zorder=0)
    for y in (-1.5 * W, 1.5 * W):
        ax.axhline(y, color=MUTED, linewidth=1.2, zorder=1)
    for y in (-0.5 * W, 0.5 * W):
        ax.axhline(y, color=MUTED, linewidth=0.8, linestyle=(0, (6, 6)), zorder=1)
    ax.set_xlim(x0, x1)
    ax.set_ylim(-1.5 * W - 1.0, 1.5 * W + 1.0)
    ax.set_yticks([W, 0.0, -W], ["lane 1", "lane 2", "lane 3"])
    ax.grid(False)


def _box(ax, x, y, length, width, color, label=None):
    from matplotlib.patches import FancyBboxPatch

    ax.add_patch(FancyBboxPatch((x - length / 2, y - width / 2), length, width,
                                boxstyle="round,pad=0,rounding_size=0.4", facecolor=color,
                                edgecolor=SURFACE, linewidth=1.5, zorder=4))
    if label:
        ax.text(x, y, label, color="white", ha="center", va="center", fontsize=8,
                weight="bold", zorder=5, clip_on=True)


def _point(ax, x, y, color, label):
    ax.plot(x, y, "s", color=color, markersize=9, markeredgecolor=SURFACE, markeredgewidth=2, zorder=5)
    ax.annotate(label, (x, y), xytext=(0, 9), textcoords="offset points", ha="center",
                color=INK, fontsize=8, zorder=6)


def _fallback_spans(ax, cycles, h):
    starts = [c["t"] for c in cycles if c["fallback"]]
    if starts:
        ax.axvspan(starts[0], cycles[-1]["t"] + h, color=GRID, alpha=0.6, zorder=0)


def render_scene(out: Path):
    steps, cycles, metrics = load(out)
    scene = metrics["config"]["scene"]
    import matplotlib.pyplot as plt

    with _style():
        fig, ax = plt.subplots(figsize=(11, 3.2))
        x_all = np.r_[steps["E"][:, 0], steps["O"][:, 0], steps["S"][:, 0]]
        _road(ax, scene, x_all.min() - 20, x_all.max() + 20)
        for name in ("E", "O"):
            path = steps[name]
            ax.plot(path[:, 0], path[:, 1], color=COLORS[name], zorder=3)
            for state, when in ((path[0], "start"), (path[-1], "end")):
                _point(ax, state[0], state[1], COLORS[name], f"{name} {when}")
        S = steps["S"]
        _point(ax, S[-1, 0], S[-1, 1], COLORS["S"], "S")
        stride = round(1.0 / scene["dt_sim"])
        for name in ("E", "O"):
            for x, y in steps[name][::stride * 5, :2]:
                ax.plot(x, y, "o", color=COLORS[name], markersize=4, markeredgecolor=SURFACE, zorder=4)
        ax.set_xlabel("p_x [m]   (markers every 5 s; lateral axis exaggerated)")
        ax.set_title("Driven paths", loc="left", color=INK, fontsize=11)
        fig.tight_layout()
        fig.savefig(Path(out) / "scene.png", dpi=150)
        plt.close(fig)


def render_states(out: Path):
    steps, cycles, metrics = load(out)
    h = metrics["config"]["planner"]["h"]
    import matplotlib.pyplot as plt

    t = steps["t"]
    tc = t[:-1]
    panels = [
        ("p_y [m]", lambda i, n: (t, steps[n][:, 1])),
        ("v [m/s]", lambda i, n: (t, steps[n][:, 3])),
        ("a command [m/s²]", lambda i, n: (tc, steps["command_clipped"][:, i, 0])),
        ("κ command [1/m]", lambda i, n: (tc, steps["command_clipped"][:, i, 1])),
    ]
    with _style():
        fig, axes = plt.subplots(len(panels), 1, figsize=(10, 8), sharex=True)
        for ax, (ylabel, series) in zip(axes, panels):
            _fallback_spans(ax, cycles, h)
            ends = []
            for i, name in enumerate(("E", "O")):
                x, y = series(i, name)
                ax.plot(x, y, color=COLORS[name], label=name)
                ends.append((name, x[-1], y[-1]))
            low, high = ax.get_ylim()
            if abs(ends[0][2] - ends[1][2]) < 0.06 * (high - low):
                ends = [("E, O", ends[0][1], ends[0][2])]
            for name, x_end, y_end in ends:
                ax.annotate(name, (x_end, y_end), xytext=(4, 0), textcoords="offset points",
                            color=INK, fontsize=8, va="center")
            ax.set_ylabel(ylabel)
        events = [(name, np.flatnonzero(steps["contact"][:, j])) for j, name in
                  enumerate(("contact E-O", "contact E-S", "contact O-S"))]
        for name, hits in events:
            if hits.size:
                for ax in axes:
                    ax.axvline(t[hits[0]], color=INK, linewidth=1, linestyle=":")
                axes[0].annotate(name, (t[hits[0]], axes[0].get_ylim()[1]), color=INK, fontsize=8)
        axes[0].legend(loc="upper left", ncols=2)
        axes[0].set_title("States and commands (shaded: Fallback)", loc="left", color=INK, fontsize=11)
        axes[-1].set_xlabel("t [s]")
        fig.tight_layout()
        fig.savefig(Path(out) / "states.png", dpi=150)
        plt.close(fig)


def render_decisions(out: Path):
    steps, cycles, metrics = load(out)
    h = metrics["config"]["planner"]["h"]
    import matplotlib.pyplot as plt

    t = np.array([c["t"] for c in cycles])
    with _style():
        fig, axes = plt.subplots(2, 1, figsize=(10, 4.6), sharex=True)
        for ax, (i, name) in zip(axes, enumerate(("E", "O"))):
            _fallback_spans(ax, cycles, h)
            # A cycle that kept the previous pair still drives that pair.
            labels, previous = [], None
            for c in cycles:
                pair = _applied_pair(c)
                previous = previous if c.get("kept_previous") else (pair[i] if pair else None)
                labels.append(previous)
            modes = [c.get("modes", {}).get(name) for c in cycles]
            k = 0
            while k < len(cycles):
                end = k
                while end + 1 < len(cycles) and (labels[end + 1], modes[end + 1]) == (labels[k], modes[k]):
                    end += 1
                if labels[k] is not None:
                    ax.barh(LABELS.index(labels[k]), t[end] + h - t[k], left=t[k], height=0.7,
                            color=COLORS[name], alpha=1.0 if modes[k] == "OAP" else 0.55,
                            edgecolor=SURFACE, linewidth=1.0)
                k = end + 1
            ties = [k for k, c in enumerate(cycles) if c.get("decision", {}).get("tie_broken")]
            for k in ties:
                ax.plot(t[k] + h / 2, -0.8, "v", color=INK, markersize=5)
            ax.set_yticks(range(len(LABELS)), LABELS)
            ax.set_ylim(-1.2, len(LABELS) - 0.4)
            ax.set_ylabel(f"{name}")
            ax.grid(axis="y", visible=False)
        axes[0].set_title("Selected candidate per cycle  (solid: OAP, light: FCP; "
                          "shaded: Fallback; ▼ tie-break)", loc="left", color=INK, fontsize=11)
        axes[-1].set_xlabel("t [s]")
        fig.tight_layout()
        fig.savefig(Path(out) / "decisions.png", dpi=150)
        plt.close(fig)


def render_compute_time(out: Path):
    """Per-cycle computation time of E and O (own planning + selection) against the budget."""
    steps, cycles, metrics = load(out)
    planner = metrics["config"]["planner"]
    h, budget_ms = planner["h"], planner["time_budget"] * 1e3
    import matplotlib.pyplot as plt

    t = np.array([c["t"] for c in cycles])
    with _style():
        fig, ax = plt.subplots(figsize=(10, 3.4))
        _fallback_spans(ax, cycles, h)
        ax.axhline(budget_ms, color=MUTED, linewidth=1.2, linestyle=(0, (6, 4)), zorder=1)
        ax.annotate(f"budget {budget_ms:g} ms", (0.0, budget_ms), xycoords=("axes fraction", "data"),
                    xytext=(4, 4), textcoords="offset points", color=MUTED, fontsize=8)
        peak = budget_ms
        edges = np.r_[t, t[-1] + h]
        for name, label_offset in (("E", 6), ("O", -6)):
            # Cycles without planning (Fallback) have no computation time: gaps in the line.
            ms = np.array([c["compute_time"][name] * 1e3 if "compute_time" in c else np.nan
                           for c in cycles])
            missed = np.array([c.get("deadline_missed", {}).get(name, False) for c in cycles])
            # One value per cycle, held over [t_m, t_m + h).
            ax.stairs(ms, edges, baseline=None, color=COLORS[name], linewidth=2.0, zorder=3,
                      label=name)
            if missed.any():
                ax.plot(t[missed] + h / 2, ms[missed], "o", color=COLORS[name], markersize=8,
                        markeredgecolor=SURFACE, markeredgewidth=2, zorder=4)
            valid = np.flatnonzero(~np.isnan(ms))
            if valid.size:
                peak = max(peak, np.nanmax(ms))
                ax.annotate(name, (edges[valid[-1] + 1], ms[valid[-1]]), xytext=(6, label_offset),
                            textcoords="offset points", va="center", color=INK, fontsize=9)
        ax.plot([], [], "o", color=MUTED, markersize=8, markeredgecolor=SURFACE,
                markeredgewidth=2, label="deadline missed")
        ax.set_ylim(0.0, peak * 1.15)
        ax.set_xlim(t[0], edges[-1])
        ax.set_xlabel("t [s]")
        ax.set_ylabel("computation time [ms]")
        info = metrics["summary"]
        worst = {n: v for n, v in info["max_compute_time_s"].items() if v is not None}
        worst_text = ", ".join(f"{n} {v * 1e3:.1f} ms" for n, v in worst.items()) or "none"
        ax.set_title(f"Planning + selection time per cycle  (max: {worst_text}; "
                     f"deadline missed: {info['deadline_missed_cycles']['any']} cycles; shaded: Fallback)",
                     loc="left", color=INK, fontsize=11)
        ax.legend(loc="upper right", ncols=3)
        fig.tight_layout()
        fig.savefig(Path(out) / "compute_time.png", dpi=150)
        plt.close(fig)


def _animate(out: Path, name: str, draw, fps: int, top: float = 0.86):
    """One frame per planning cycle in a window following E; draw(ax, steps, k, i, cycle) adds the overlay
    for cycle k, whose first simulation step is i."""
    steps, cycles, metrics = load(out)
    scene, h = metrics["config"]["scene"], metrics["config"]["planner"]["h"]
    import matplotlib.pyplot as plt
    from PIL import Image

    stride = round(h / scene["dt_sim"])
    frames = []
    with _style():
        fig, ax = plt.subplots(figsize=(9, 2.6), dpi=90)
        fig.subplots_adjust(left=0.09, right=0.98, top=top, bottom=0.2)
        for k, cycle in enumerate(cycles):
            ax.clear()
            i = k * stride
            x_E = steps["E"][i, 0]
            _road(ax, scene, x_E - 120, x_E + 180)
            for vehicle in ("E", "O"):
                _box(ax, steps[vehicle][i, 0], steps[vehicle][i, 1], scene[f"L_{vehicle}"],
                     scene[f"W_{vehicle}"], COLORS[vehicle], vehicle)
            _box(ax, steps["S"][i, 0], steps["S"][i, 1], scene["L_S"], scene["W_S"], COLORS["S"], "S")
            draw(ax, steps, k, i, cycle)
            ax.set_xlabel("p_x [m]")
            fig.canvas.draw()
            frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)
    frames[0].save(Path(out) / name, save_all=True, append_images=frames[1:],
                   duration=round(1000 / fps), loop=0)


def _applied_pair(cycle):
    """The pair selected in this cycle, or None if none was applied (Fallback or a missed
    deadline, where the computed decision is discarded)."""
    if cycle["fallback"] or cycle.get("kept_previous"):
        return None
    return cycle.get("decision", {}).get("pair")


def _status(cycle):
    if cycle["fallback"]:
        return "Fallback"
    if cycle.get("kept_previous"):
        return "deadline missed: previous pair kept"
    pair = _applied_pair(cycle)
    return f"E {pair[0]}  O {pair[1]}"


def render_gif(out: Path, fps: int = 10):
    def draw(ax, steps, k, i, cycle):
        for j, name in enumerate(("E", "O")):
            plan = steps["planned"][k, j]
            ax.plot(plan[:, 0], plan[:, 1], color=COLORS[name], linewidth=1.5,
                    linestyle=(0, (4, 3)), zorder=2)
        ax.set_title(f"t = {cycle['t']:5.1f} s    {_status(cycle)}    (dashed: tracked plan)",
                     loc="left", color=INK, fontsize=10)

    _animate(out, "episode.gif", draw, fps)


def render_candidates_gif(out: Path, fps: int = 10):
    """Every feasible candidate of E and O per cycle: selected pair solid, the others faint dashed.
    The dashed lines are wider than the solid one so that they stay visible where they overlap.
    End points carry the label; the second title line lists each candidate's cost
    (* selected, x infeasible)."""
    planner = load(out)[2]["config"]["planner"]
    horizon = np.arange(planner["N"] + 1) * planner["h"]

    def draw(ax, steps, k, i, cycle):
        # S over the same horizon as the candidates, constant velocity and fixed p_y
        # (the obstacle model the planners use).
        s_x, s_y, s_v = steps["S"][i]
        s_path = s_x + s_v * horizon
        ax.plot(s_path, np.full_like(s_path, s_y), color=COLORS["S"], linewidth=2.4, alpha=0.6,
                linestyle=(0, (2, 2)), zorder=2)
        ax.plot(s_path[-1], s_y, "|", color=COLORS["S"], markersize=10, markeredgewidth=2, zorder=3)
        pair = _applied_pair(cycle) or (None, None)
        costs = []
        for j, name in enumerate(("E", "O")):
            cands = cycle.get("candidates", {}).get(name, [])
            entries = []
            for s, cand in enumerate(cands):
                path = steps["candidates"][k, j, s]
                if not cand["feasible"] or np.isnan(path).any():
                    entries.append(f"{cand['label']} x")
                    continue
                chosen = cand["label"] == pair[j]
                entries.append(f"{cand['label']}{'*' if chosen else ''} {cand['cost']:.1f}")
                ax.plot(path[:, 0], path[:, 1], color=COLORS[name], zorder=3 if chosen else 2,
                        linewidth=1.8 if chosen else 3.2, alpha=1.0 if chosen else 0.45,
                        linestyle="-" if chosen else (0, (4, 3)))
                ax.annotate(cand["label"], (path[-1, 0], path[-1, 1]),
                            xytext=(3, 8 * (s - (len(cands) - 1) / 2)), textcoords="offset points",
                            va="center", fontsize=7, color=COLORS[name], clip_on=True, zorder=6,
                            weight="bold" if chosen else "normal")
            if entries:
                costs.append(f"{name}: " + "  ".join(entries))
        if _applied_pair(cycle) is None:
            for j, name in enumerate(("E", "O")):
                ax.plot(*steps["planned"][k, j].T, color=COLORS[name], linewidth=1.5,
                        linestyle=":", zorder=2)
            costs.append("kept previous trajectory (dotted)" if cycle.get("kept_previous")
                         else "Fallback reference (dotted)")
        ax.set_title(f"t = {cycle['t']:5.1f} s    {_status(cycle)}    "
                     f"(solid: selected, dashed: other feasible, grey: S predicted)\n{'    '.join(costs)}",
                     loc="left", color=INK, fontsize=9)

    _animate(out, "candidates.gif", draw, fps, top=0.80)


def render_all(out: Path, gif: bool = False):
    render_scene(out)
    render_states(out)
    render_decisions(out)
    render_compute_time(out)
    if gif:
        render_gif(out)
        render_candidates_gif(out)

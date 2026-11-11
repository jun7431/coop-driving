"""Figures of a closed-loop run, drawn from the saved outputs (steps.npz, cycles.json).

scene.png      driven paths of E and O on the three-lane road (lateral axis exaggerated)
states.png     p_y, v and the commands (a, delta) of E and O over time
decisions.png  per-cycle mode and selected candidate of E and O, Fallback and ties
compute_time.png per-cycle planning + selection time of E and O against the time budget
episode.gif    top view following E, with the trajectory each vehicle tracks (optional)
candidates.gif same view with every feasible candidate per cycle, selected pair highlighted (optional)

Each animation has a header (time, mode and selected candidate of E and O, or Fallback /
previous pair kept after a missed deadline) and two panels that follow E. In both panels
a body is the L x W rectangle of simulation.tex Sec. 2, rotated by psi, drawn in axis
units. The overview exaggerates the lateral axis so that the trajectories can be told
apart, so a body looks short and wide there; the close-up has equal axes and shows the
true shape. A bracket in the overview marks the close-up window. scene.png also
exaggerates the lateral axis and shows positions only.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .scene import Dimensions, body_corners

# Validated categorical slots 1-2 (dataviz reference palette); S is a neutral obstacle.
COLORS = {"E": "#2a78d6", "O": "#eb6834", "S": "#52514e"}
INK, MUTED, GRID, SURFACE, ROAD = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb", "#eeede9"
FAINT, LANE_LINE, ROAD_EDGE = "#8f8e88", "#b3b2ab", "#6b6a66"   # infeasible text, lane dividers, road edges
LABELS = ("L", "R", "K", "A", "C", "D")
# Animation layout. Both windows follow E.
OVERVIEW_BEHIND, OVERVIEW_AHEAD = 120.0, 180.0   # [m] behind / ahead of E, lateral axis exaggerated
CLOSEUP_BEHIND, CLOSEUP_AHEAD = 110.0, 40.0      # [m] behind / ahead of E, drawn to scale
ROAD_MARGIN = 1.0                                # [m] shown beyond each road edge
ANIM_WIDTH, ANIM_DPI = 12.0, 100                 # figure width [in], resolution
ANIM_LEFT, ANIM_RIGHT = 0.065, 0.99              # axes edges as fractions of the width
OVERVIEW_HEIGHT, ANIM_BOTTOM = 1.7, 0.5          # [in] overview axes, space below the close-up
PANEL_TITLE, TICK_SPACE = 0.3, 0.3               # [in] title line above a panel, tick labels below the overview
HEADER_ROW, HEADER_PAD = 0.3, 0.12               # [in] header line height, space above the header
HEADER_BLOCK_X, HEADER_BLOCK_WIDTH = 1.5, 3.2    # [in] first vehicle block, block pitch
HEADER_NAME, HEADER_MODE, HEADER_PICK = 0.2, 0.42, 0.85   # [in] offsets inside a vehicle block
HEADER_SLOT = 0.98                               # [in] pitch of the candidate cost slots
SIZE_TIME, SIZE_TITLE, SIZE_TEXT, SIZE_SMALL, SIZE_TAG = 12, 9.5, 9, 8, 7   # [pt]
PLAN_DASH, PREDICTION_DASH = (0, (4, 3)), (0, (2, 2))
CHIP_PITCH, CHIP_SHIFT = 12.0, 9.0               # [pt] label size used to separate end labels, shift right
MINUS = "\N{MINUS SIGN}"


def _style():
    import matplotlib

    matplotlib.use("Agg")
    return matplotlib.rc_context({
        "font.family": "DejaVu Sans", "font.size": SIZE_TEXT, "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
        "xtick.labelsize": SIZE_SMALL, "ytick.labelsize": SIZE_SMALL, "axes.titleweight": "bold",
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
    ax.axhspan(-1.5 * W, 1.5 * W, color=ROAD, linewidth=0, zorder=0)
    for y in (-1.5 * W, 1.5 * W):
        ax.axhline(y, color=ROAD_EDGE, linewidth=1.4, zorder=1)
    for y in (-0.5 * W, 0.5 * W):
        ax.axhline(y, color=LANE_LINE, linewidth=1.0, linestyle=(0, (7, 7)), zorder=1)
    ax.set_xlim(x0, x1)
    ax.set_ylim(-1.5 * W - ROAD_MARGIN, 1.5 * W + ROAD_MARGIN)
    ax.set_yticks([W, 0.0, -W], ["Lane 1", "Lane 2", "Lane 3"])
    ax.tick_params(axis="y", length=0, pad=6)
    ax.spines["left"].set_visible(False)
    ax.grid(False)


def _body(ax, x, y, psi, length, width, color, label=None):
    """Vehicle body: the L x W rectangle centred at (x, y), rotated by psi, in axis units.
    Its drawn shape is the true one only on axes with equal scale."""
    from matplotlib.patches import Polygon

    ax.add_patch(Polygon(body_corners(x, y, psi, Dimensions(length, width)), closed=True,
                         facecolor=color, edgecolor=SURFACE, linewidth=0.8, zorder=4))
    if label:
        ax.text(x, y, label, color="white", ha="center", va="center_baseline", fontsize=SIZE_TAG,
                weight="bold", zorder=5, clip_on=True)


def _bodies(ax, steps, scene, i):
    """Bodies of E, O and S at simulation step i (psi = 0 for S)."""
    for name in ("E", "O", "S"):
        p_x, p_y = steps[name][i, :2]
        psi = 0.0 if name == "S" else steps[name][i, 2]
        _body(ax, p_x, p_y, psi, scene[f"L_{name}"], scene[f"W_{name}"], COLORS[name], name)


def _point(ax, x, y, color, label):
    """Position marker (not a body: its size is not to scale)."""
    ax.plot(x, y, "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2, zorder=5)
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
        ax.set_xlabel("p_x [m]   (markers every 5 s; lateral axis exaggerated, "
                      "markers show positions, not body size)")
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
        ("δ command [rad]", lambda i, n: (tc, steps["command_clipped"][:, i, 1])),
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


def _panel_title(ax, title, note):
    """Bold panel name with a muted note after it, left-aligned above the axes."""
    head = ax.annotate(title, (0, 1), xycoords="axes fraction", xytext=(0, 6),
                       textcoords="offset points", color=INK, fontsize=SIZE_TITLE, weight="bold")
    ax.annotate(note, (1, 0), xycoords=head, xytext=(8, 0), textcoords="offset points",
                color=MUTED, fontsize=SIZE_SMALL, va="baseline")


def _closeup_bracket(ax, scene, x0, x1):
    """Marks the close-up window [x0, x1] in the margin below the road of the overview."""
    y = -1.5 * scene["W_lane"] - ROAD_MARGIN / 2
    ax.plot([x0, x1], [y, y], color=MUTED, linewidth=1.0, marker="|", markersize=5,
            markeredgewidth=1.0, solid_capstyle="butt", zorder=3)
    ax.annotate("close-up", (x1, y), xytext=(6, 0), textcoords="offset points", va="center",
                color=MUTED, fontsize=SIZE_TAG, zorder=3)


def _chips(ax, chips):
    """Candidate labels at the trajectory end points (filled: selected). A label that would
    cover one already placed moves up or down by whole label heights; selected ones are
    placed first and so stay on their end point.
    chips: (x, y, label, color, chosen) in data coordinates."""
    to_points = 72.0 / ax.figure.dpi
    placed = []
    for x, y, label, color, chosen in sorted(chips, key=lambda chip: (not chip[4], chip[0])):
        across, height = ax.transData.transform((x, y)) * to_points
        shift = next(step * CHIP_PITCH for n in range(len(chips) + 1) for step in (n, -n)
                     if all(abs(across - a) >= CHIP_PITCH or abs(height + step * CHIP_PITCH - b) >= CHIP_PITCH
                            for a, b in placed))
        placed.append((across, height + shift))
        ax.annotate(label, (x, y), xytext=(CHIP_SHIFT, shift), textcoords="offset points",
                    ha="center", va="center_baseline", fontsize=SIZE_TAG, zorder=6 if chosen else 5,
                    color="white" if chosen else INK, weight="bold" if chosen else "normal",
                    bbox={"boxstyle": "round,pad=0.25", "facecolor": color if chosen else SURFACE,
                          "edgecolor": color, "linewidth": 0.8})


def _cost_slot(cand, chosen):
    """Text and style of one candidate in the cost row of the header."""
    if not cand["feasible"]:
        return f"{cand['label']} infeasible", FAINT, "normal"
    cost = f"{cand['cost']:.1f}".replace("-", MINUS)
    return f"{cand['label']} {cost}", (INK if chosen else MUTED), ("bold" if chosen else "normal")


def _applied_pair(cycle):
    """The pair selected in this cycle, or None if none was applied (Fallback or a missed
    deadline, where the computed decision is discarded)."""
    if cycle["fallback"] or cycle.get("kept_previous"):
        return None
    return cycle.get("decision", {}).get("pair")


def _header(ax, width, rows, cycle):
    """Header in inch coordinates. Row 1: time, then mode and selected candidate of E and O
    (in bold instead: Fallback, or "previous kept" in a cycle that missed the deadline,
    followed by the vehicles that missed it).
    Row 2 (rows == 2): cost of every candidate, the selected one in bold."""
    ax.clear()
    ax.set_axis_off()
    ax.set_xlim(0, width)
    ax.set_ylim(0, rows * HEADER_ROW)
    top = (rows - 0.5) * HEADER_ROW
    ax.text(0, top, f"t = {cycle['t']:.1f} s", color=INK, fontsize=SIZE_TIME, weight="bold",
            va="center_baseline")
    names = ("E", "O")
    pair = _applied_pair(cycle) or (None, None)
    kept = bool(cycle.get("kept_previous"))
    if rows > 1 and "candidates" in cycle:
        ax.text(0, HEADER_ROW / 2, "candidate cost", color=MUTED, fontsize=SIZE_SMALL,
                va="center_baseline")
    if kept:
        missed = ", ".join(n for n in names if cycle.get("deadline_missed", {}).get(n))
        ax.text(HEADER_BLOCK_X + len(names) * HEADER_BLOCK_WIDTH, top, f"deadline missed: {missed}",
                color=MUTED, fontsize=SIZE_TEXT, va="center_baseline")
    for j, name in enumerate(names):
        x = HEADER_BLOCK_X + j * HEADER_BLOCK_WIDTH
        ax.plot(x + 0.06, top, "s", color=COLORS[name], markersize=8, clip_on=False)
        ax.text(x + HEADER_NAME, top, name, color=INK, fontsize=SIZE_TEXT + 1, weight="bold",
                va="center_baseline")
        ax.text(x + HEADER_MODE, top, cycle.get("modes", {}).get(name, ""), color=MUTED,
                fontsize=SIZE_TEXT, va="center_baseline")
        pick = "previous kept" if kept else "Fallback" if pair[j] is None else f"selected {pair[j]}"
        ax.text(x + HEADER_PICK, top, pick, color=INK, fontsize=SIZE_TEXT,
                weight="bold" if pair[j] is None else "normal", va="center_baseline")
        if rows > 1:
            for slot, cand in enumerate(cycle.get("candidates", {}).get(name, [])):
                text, color, weight = _cost_slot(cand, cand["label"] == pair[j])
                ax.text(x + HEADER_NAME + slot * HEADER_SLOT, HEADER_ROW / 2, text, color=color,
                        fontsize=SIZE_SMALL, weight=weight, va="center_baseline")


def _animate(out: Path, name: str, draw, legend, fps: int, cost_row: bool = False):
    """One frame per planning cycle: a header and two panels following E.

    Both panels show the bodies as L x W rectangles in axis units. The overview exaggerates
    the lateral axis; the close-up has equal axes. draw(overview, closeup, steps, k, i, cycle)
    adds the trajectories of cycle k, whose first simulation step is i. ``legend`` lists
    (label, Line2D properties) of the line styles that draw uses."""
    steps, cycles, metrics = load(out)
    scene, h = metrics["config"]["scene"], metrics["config"]["planner"]["h"]
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from PIL import Image

    stride = round(h / scene["dt_sim"])
    rows = 2 if cost_row else 1
    handles = [Line2D([], [], **style) for _, style in legend]
    frames = []
    with _style():
        # Equal scale in the close-up: its height follows from its width and the data ranges.
        span = ANIM_RIGHT - ANIM_LEFT
        width = ANIM_WIDTH * span
        y_range = 3 * scene["W_lane"] + 2 * ROAD_MARGIN
        closeup_height = width * y_range / (CLOSEUP_BEHIND + CLOSEUP_AHEAD)
        exaggeration = (OVERVIEW_HEIGHT / y_range) * (OVERVIEW_BEHIND + OVERVIEW_AHEAD) / width
        closeup_bottom = ANIM_BOTTOM
        overview_bottom = closeup_bottom + closeup_height + PANEL_TITLE + TICK_SPACE
        header_bottom = overview_bottom + OVERVIEW_HEIGHT + PANEL_TITLE
        height = header_bottom + rows * HEADER_ROW + HEADER_PAD
        fig = plt.figure(figsize=(ANIM_WIDTH, height), dpi=ANIM_DPI)
        closeup, overview, header = (
            fig.add_axes((ANIM_LEFT, bottom / height, span, size / height))
            for bottom, size in ((closeup_bottom, closeup_height), (overview_bottom, OVERVIEW_HEIGHT),
                                 (header_bottom, rows * HEADER_ROW)))
        for k, cycle in enumerate(cycles):
            overview.clear()
            closeup.clear()
            i = k * stride
            x_E = steps["E"][i, 0]
            _road(overview, scene, x_E - OVERVIEW_BEHIND, x_E + OVERVIEW_AHEAD)
            _road(closeup, scene, x_E - CLOSEUP_BEHIND, x_E + CLOSEUP_AHEAD)
            closeup.set_aspect("equal")
            _closeup_bracket(overview, scene, x_E - CLOSEUP_BEHIND, x_E + CLOSEUP_AHEAD)
            for ax in (overview, closeup):
                _bodies(ax, steps, scene, i)
            draw(overview, closeup, steps, k, i, cycle)
            _header(header, width, rows, cycle)
            _panel_title(overview, "Overview",
                         f"lateral axis exaggerated \N{MULTIPLICATION SIGN}{exaggeration:.1f}"
                         "  \N{MIDDLE DOT}  bodies are L \N{MULTIPLICATION SIGN} W in axis units")
            _panel_title(closeup, "Close-up", "to scale (equal axes)")
            overview.legend(handles, [label for label, _ in legend], loc="lower right",
                            bbox_to_anchor=(1.0, 1.0), ncols=len(legend), borderaxespad=0.3,
                            borderpad=0, handlelength=2.6, columnspacing=1.6,
                            fontsize=SIZE_SMALL, labelcolor=MUTED)
            closeup.set_xlabel("p_x [m]")
            fig.canvas.draw()
            frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)
    frames[0].save(Path(out) / name, save_all=True, append_images=frames[1:],
                   duration=round(1000 / fps), loop=0)


def render_gif(out: Path, fps: int = 10):
    style = {"linewidth": 1.5, "linestyle": PLAN_DASH}

    def draw(overview, closeup, steps, k, i, cycle):
        for j, name in enumerate(("E", "O")):
            for ax in (overview, closeup):
                ax.plot(*steps["planned"][k, j].T, color=COLORS[name], zorder=2, **style)

    _animate(out, "episode.gif", draw, [("tracked plan", {"color": MUTED, **style})], fps)


def render_candidates_gif(out: Path, fps: int = 10):
    """Every feasible candidate of E and O per cycle: selected pair solid, the others faint dashed.
    The dashed lines are wider than the solid one so that they stay visible where they overlap.
    End points carry the label (filled: selected); the header lists each candidate's cost
    (bold: selected). The close-up shows the selected pair, which is the tracked plan.
    In a cycle that applies no new pair (Fallback, or a missed deadline that keeps the previous
    pair) the tracked trajectory is dotted in both panels and no candidate is highlighted."""
    steps, cycles, metrics = load(out)
    planner = metrics["config"]["planner"]
    horizon = np.arange(planner["N"] + 1) * planner["h"]
    selected = {"linewidth": 1.8, "linestyle": "-"}
    other = {"linewidth": 3.2, "linestyle": PLAN_DASH, "alpha": 0.45}
    prediction = {"color": COLORS["S"], "linewidth": 2.4, "linestyle": PREDICTION_DASH, "alpha": 0.6}
    reference = {"linewidth": 1.5, "linestyle": ":"}
    legend = [("selected", {"color": MUTED, **selected}), ("other feasible", {"color": MUTED, **other}),
              ("S predicted", prediction)]
    dotted = [label for key, label in (("fallback", "Fallback reference"),
                                       ("kept_previous", "kept previous trajectory"))
              if any(c.get(key) for c in cycles)]
    if dotted:
        legend.append((" / ".join(dotted), {"color": MUTED, **reference}))

    def draw(overview, closeup, steps, k, i, cycle):
        # S over the same horizon as the candidates, constant velocity and fixed p_y
        # (the obstacle model the planners use).
        s_x, s_y, s_v = steps["S"][i]
        s_path = s_x + s_v * horizon
        overview.plot(s_path, np.full_like(s_path, s_y), zorder=2, **prediction)
        overview.plot(s_path[-1], s_y, "|", color=COLORS["S"], markersize=10, markeredgewidth=2, zorder=3)
        applied = _applied_pair(cycle)
        pair = applied or (None, None)
        tracked = selected if applied else reference
        chips = []
        for j, name in enumerate(("E", "O")):
            color = COLORS[name]
            closeup.plot(*steps["planned"][k, j].T, color=color, zorder=2, **tracked)
            if tracked is reference:
                overview.plot(*steps["planned"][k, j].T, color=color, zorder=3, **reference)
            for s, cand in enumerate(cycle.get("candidates", {}).get(name, [])):
                path = steps["candidates"][k, j, s]
                if not cand["feasible"] or np.isnan(path).any():
                    continue
                chosen = cand["label"] == pair[j]
                overview.plot(path[:, 0], path[:, 1], color=color, zorder=3 if chosen else 2,
                              **(selected if chosen else other))
                chips.append((path[-1, 0], path[-1, 1], cand["label"], color, chosen))
        _chips(overview, chips)

    _animate(out, "candidates.gif", draw, legend, fps, cost_row=True)


def render_all(out: Path, gif: bool = False):
    render_scene(out)
    render_states(out)
    render_decisions(out)
    render_compute_time(out)
    if gif:
        render_gif(out)
        render_candidates_gif(out)

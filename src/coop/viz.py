"""Figures of a closed-loop run, drawn from the saved outputs (steps.npz, cycles.json).

scene.png      driven paths of E and O on the three-lane road (lateral axis exaggerated)
states.png     p_y, v and the commands (a, delta) of E and O over time
decisions.png  per-cycle mode and selected candidate of E and O, Fallback and ties
compute_time.png per-cycle planning + selection time of E and O against the time budget
episode.gif    close-up following E and the whole range, with the trajectory each vehicle tracks (optional)
candidates.gif same views with every feasible candidate per cycle, selected pair highlighted (optional)

Each animation has a header, a close-up and the whole range below it. The header gives the
time and, for E and O, the planning mode as a badge (OAP filled, FCP outlined, Fallback in
the critical colour), what the vehicle drives and its speed. Both views follow E and have
equal axes: a body is the L x W rectangle of simulation.tex Sec. 2, rotated by psi, and
every distance is to scale. The close-up shows CLOSE_BEHIND behind and CLOSE_AHEAD ahead of
E, with the mode badge behind E and O; a vehicle beyond it is named at the edge it is
beyond, with its distance from E. The whole range is the same in every frame and holds the
close-up, E, O and every trajectory drawn in the run; it marks the close-up with a box and
names a vehicle outside it in its title line. scene.png exaggerates the lateral axis and
shows positions only. Every extra obstacle (S1, S2, ...) is drawn and named like S.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .planners.fcp import fcp_index, fcp_labels, is_fcp_label
from .scene import Dimensions, body_corners, contact_pairs, obstacle_names

# Validated categorical slots 1-2 (dataviz reference palette); S is a neutral obstacle.
COLORS = {"E": "#2a78d6", "O": "#eb6834", "S": "#52514e"}
INK, MUTED, GRID, SURFACE, ROAD = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb", "#e6e5e0"
FAINT, LANE_LINE, ROAD_EDGE = "#8f8e88", "#ffffff", "#6b6a66"   # infeasible text, lane dividers, road edges
OAP_LABELS = ("L", "R", "K")                     # FCP labels "-J".."+J" follow (planner.fcp_j_max)
# Planning modes and candidates in words (cooperative_decision_making.tex Sec. 1 and 3).
FALLBACK = "Fallback"
MODE_NAMES = {"FCP": "free cruise", "OAP": "obstacle-aware", FALLBACK: "max braking in lane"}
OAP_NAMES = {"L": "left change", "R": "right change", "K": "keep lane"}
CRITICAL = "#d03b3b"                             # Fallback badge: critical status colour (dataviz reference palette)
# Animations: a header, a close-up that follows E and, below it, the whole range as a strip.
# Both views are drawn to scale (equal axes).
CLOSE_BEHIND, CLOSE_AHEAD = 20.0, 60.0           # [m] close-up window behind / ahead of E
VIEW_MARGIN, VIEW_STEP = 6.0, 5.0                # [m] whole range: free space beyond the rearmost body and the
                                                 # furthest trajectory end; edges are rounded outwards to VIEW_STEP
VIEW_BEHIND_MAX, VIEW_AHEAD_MAX = 150.0, 450.0   # [m] largest whole range behind / ahead of E; ahead holds
                                                 # v_max N h = 400 m (simulation.tex) plus 50 m
CLOSE_RULER_STEP, RULER_STEP = 10.0, 50.0        # [m] tick spacing of the distance ruler: close-up, whole range
LANE_MARK, LANE_GAP = 3.0, 9.0                   # [m] painted / unpainted length of a lane divider
ROAD_MARGIN = 1.0                                # [m] shown beyond each road edge
MARK_PERIOD = 1.0                                # [s] spacing of the position marks on a tracked trajectory
MARK_SIZE, MARK_RING = 8.0, 1.8                  # [pt] diameter and surface ring of a position mark
STRIP_LINE = 0.55                                # line widths in the whole range as a fraction of the close-up
OTHER_TINT = 0.6                                 # share of the vehicle colour in the line of a candidate not selected
LAYER = 0.1                                      # zorder step between the lines of the two vehicles
BOX_LINE = 1.4                                   # [pt] box that marks the close-up in the whole range
ANIM_WIDTH, ANIM_DPI = 12.8, 100                 # figure width [in], resolution
ANIM_LEFT, ANIM_RIGHT = 0.72, 0.2                # [in] space left (lane names) and right of the axes
ANIM_BOTTOM, RULER_SPACE = 0.36, 0.52            # [in] below the whole range (ruler); below the close-up (ruler, legend)
LEGEND_DROP = 0.26                               # [in] top of the legend below the close-up
PANEL_TITLE, STRIP_TITLE = 0.42, 0.36            # [in] title line above the close-up, above the whole range
HEADER_ROW, COST_ROW, HEADER_PAD = 0.55, 0.34, 0.1   # [in] header line, candidate cost line, space above the header
HEADER_BLOCK_X, HEADER_BLOCK_WIDTH = 1.55, 5.25  # [in] first vehicle block, block pitch
HEADER_SWATCH, HEADER_NAME, HEADER_MODE = 0.07, 0.22, 0.62   # [in] offsets inside a block
HEADER_GAP = 12.0                                # [pt] between the mode badge, the text after it and the speed
HEADER_SLOT = 1.2                                # [in] largest pitch of the candidate cost slots
HEADER_SLOT_GAP = 0.25                           # [in] free space between the last cost slot and the next block
SIZE_TEXT, SIZE_SMALL = 9, 8                     # [pt] static figures: text, tick labels
ANIM_TIME, ANIM_NAME, ANIM_MODE = 15, 14, 12.5   # [pt] animations: time, vehicle names, mode badges
ANIM_TITLE, ANIM_TEXT, ANIM_SMALL = 11, 11, 9.5  # [pt] animations: panel titles, text, notes
ANIM_BODY, ANIM_TAG, ANIM_CHIP = 10, 9, 8        # [pt] close-up: names inside bodies, mode badges at bodies, candidate labels
STRIP_TEXT, STRIP_CHIP = 8.5, 7                  # [pt] whole range: vehicle names and tick labels, candidate labels
SIZE_TAG = 7                                     # [pt] default size of a name inside a body
BADGE_PAD, TAG_PAD, EDGE_PAD = 0.32, 0.25, 0.3   # padding as a fraction of the font size: header badge, body badge, edge chip
BADGE_LINE = 1.8                                 # [pt] outline of a mode badge
BESIDE_GAP, TAG_GAP, EDGE_GAP = 3.0, 7.0, 5.0    # [pt] name behind a body, badge behind a body, chip from the window edge
EDGE_PITCH = 21.0                                # [pt] vertical pitch of edge chips stacked in one lane
EDGE_GID = "edge"                                # marks the edge chips, which the candidate labels keep clear of
PLAN_DASH, PREDICTION_DASH = (0, (4, 3)), (0, (2, 2))
CHIP_PITCH, STRIP_CHIP_PITCH = 14.0, 12.0        # [pt] label size used to separate candidate labels: close-up, whole range
CHIP_SHIFT = 9.0                                 # [pt] shift of a candidate label from its anchor
MINUS, SEPARATOR = "\N{MINUS SIGN}", " \N{MIDDLE DOT} "
LEFT_ARROW, RIGHT_ARROW = "\N{BLACK LEFT-POINTING TRIANGLE}", "\N{BLACK RIGHT-POINTING TRIANGLE}"


def _style(text=SIZE_TEXT, small=SIZE_SMALL):
    import matplotlib

    matplotlib.use("Agg")
    return matplotlib.rc_context({
        "font.family": "DejaVu Sans", "font.size": text, "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
        "xtick.labelsize": small, "ytick.labelsize": small, "axes.titleweight": "bold",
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


def _road(ax, scene, x0, x1, marks=False):
    """Road surface, edges and lane dividers on [x0, x1]. With ``marks`` the dividers are
    painted at fixed road positions (LANE_MARK painted, LANE_GAP free), so they move through
    a window that follows a vehicle; otherwise they are plain dashed lines."""
    W = scene["W_lane"]
    ax.axhspan(-1.5 * W, 1.5 * W, color=ROAD, linewidth=0, zorder=0)
    for y in (-1.5 * W, 1.5 * W):
        ax.axhline(y, color=ROAD_EDGE, linewidth=1.4, zorder=1)
    period = LANE_MARK + LANE_GAP
    starts = np.arange(np.floor(x0 / period), np.ceil(x1 / period)) * period
    for y in (-0.5 * W, 0.5 * W):
        if marks:
            ax.hlines(np.full(starts.shape, y), starts, starts + LANE_MARK, color=LANE_LINE,
                      linewidth=1.2, zorder=1)
        else:
            ax.axhline(y, color=LANE_LINE, linewidth=1.2, linestyle=(0, (7, 7)), zorder=1)
    ax.set_xlim(x0, x1)
    ax.set_ylim(-1.5 * W - ROAD_MARGIN, 1.5 * W + ROAD_MARGIN)
    ax.set_yticks([W, 0.0, -W], ["Lane 1", "Lane 2", "Lane 3"])
    ax.tick_params(axis="y", length=0, pad=6)
    ax.spines["left"].set_visible(False)
    ax.grid(False)


def _body(ax, x, y, psi, length, width, color, label=None, size=SIZE_TAG, beside=False):
    """Vehicle body: the L x W rectangle centred at (x, y), rotated by psi, in axis units.
    Its drawn shape is the true one only on axes with equal scale. The label is written
    inside the body, or behind it (``beside``) where the body is too small to hold it."""
    from matplotlib.patches import Polygon

    ax.add_patch(Polygon(body_corners(x, y, psi, Dimensions(length, width)), closed=True,
                         facecolor=color, edgecolor=SURFACE, linewidth=0.8, zorder=4))
    if label and beside:
        ax.annotate(label, (x - length / 2, y), xytext=(-BESIDE_GAP, 0), textcoords="offset points",
                    color=INK, ha="right", va="center", fontsize=size, weight="bold", zorder=5)
    elif label:
        ax.text(x, y, label, color="white", ha="center", va="center_baseline", fontsize=size,
                weight="bold", zorder=5, clip_on=True)


def _obstacle_states(steps):
    """States (p_x, p_y, v_x) of S and every extra obstacle: (n_states, 1 + n_extra, 3).
    Steps saved before the extra obstacles have no "S_extra" and hold S only."""
    S = steps["S"][:, None]
    return np.concatenate((S, steps["S_extra"]), axis=1) if "S_extra" in steps else S


def _obstacles(steps, i):
    """(name, p_x, p_y, v_x) of S and of every extra obstacle (S1, S2, ...) at simulation step i."""
    states = _obstacle_states(steps)[i]
    for name, state in zip(obstacle_names(len(states) - 1), states):
        yield (name, *state)


def _bodies(ax, steps, scene, i, size=SIZE_TAG, beside=False):
    """Bodies of E, O, S and the extra obstacles at simulation step i (psi = 0 and the size of
    S for every obstacle), named as in _body."""
    for name in ("E", "O"):
        p_x, p_y, psi = steps[name][i, :3]
        _body(ax, p_x, p_y, psi, scene[f"L_{name}"], scene[f"W_{name}"], COLORS[name], name, size, beside)
    for name, p_x, p_y, _ in _obstacles(steps, i):
        _body(ax, p_x, p_y, 0.0, scene["L_S"], scene["W_S"], COLORS["S"], name, size, beside)


def _point(ax, x, y, color, label):
    """Position marker (not a body: its size is not to scale)."""
    ax.plot(x, y, "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2, zorder=5)
    ax.annotate(label, (x, y), xytext=(0, 9), textcoords="offset points", ha="center",
                color=INK, fontsize=8, zorder=6)


def _flag(cycle, key, name):
    """State of one vehicle in a cycle, ``key`` "fallback" or "kept_previous": its own in a run
    without communication, otherwise the state shared by the pair."""
    return cycle.get(f"{key}_vehicles", {}).get(name, bool(cycle.get(key)))


def _continued(cycle, name):
    """Whether vehicle ``name`` continued its stored joint trajectory in this cycle
    (non_communicating_decision_making.tex Sec. 4)."""
    return name in cycle.get("continuation", {})


def _plan_mode(cycle, name):
    """FCP/OAP of the trajectory a vehicle drives: planned in this cycle, or the mode at m0 of
    a continued joint trajectory."""
    return cycle.get("modes", {}).get(name) or cycle.get("continuation", {}).get(name, {}).get("mode")


def _fallback_spans(ax, cycles, h, name=None):
    """Shade from the first Fallback cycle on: of vehicle ``name``, or of either vehicle."""
    starts = [c["t"] for c in cycles if (c["fallback"] if name is None else _flag(c, "fallback", name))]
    if starts:
        ax.axvspan(starts[0], cycles[-1]["t"] + h, color=GRID, alpha=0.6, zorder=0)


def render_scene(out: Path):
    steps, cycles, metrics = load(out)
    scene = metrics["config"]["scene"]
    import matplotlib.pyplot as plt

    with _style():
        fig, ax = plt.subplots(figsize=(11, 3.2))
        x_all = np.r_[steps["E"][:, 0], steps["O"][:, 0], _obstacle_states(steps)[..., 0].ravel()]
        _road(ax, scene, x_all.min() - 20, x_all.max() + 20)
        for name in ("E", "O"):
            path = steps[name]
            ax.plot(path[:, 0], path[:, 1], color=COLORS[name], zorder=3)
            for state, when in ((path[0], "start"), (path[-1], "end")):
                _point(ax, state[0], state[1], COLORS[name], f"{name} {when}")
        for name, x, y, _ in _obstacles(steps, -1):
            _point(ax, x, y, COLORS["S"], name)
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
        n_extra = _obstacle_states(steps).shape[1] - 1
        events = [("contact " + "-".join(pair), np.flatnonzero(steps["contact"][:, j]))
                  for j, pair in enumerate(contact_pairs(n_extra))]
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
    rows = _label_rows(cycles, metrics["config"]["planner"].get("fcp_j_max"))
    with _style():
        fig, axes = plt.subplots(2, 1, figsize=(10, 6.4), sharex=True)
        for ax, (i, name) in zip(axes, enumerate(("E", "O"))):
            _fallback_spans(ax, cycles, h, name)
            # A cycle that kept the previous pair or continued the joint trajectory still drives it.
            labels = _driven_labels(cycles, i)
            modes = [_plan_mode(c, name) for c in cycles]
            k = 0
            while k < len(cycles):
                end = k
                while end + 1 < len(cycles) and (labels[end + 1], modes[end + 1]) == (labels[k], modes[k]):
                    end += 1
                if labels[k] is not None:
                    ax.barh(rows.index(labels[k]), t[end] + h - t[k], left=t[k], height=0.7,
                            color=COLORS[name], alpha=1.0 if modes[k] == "OAP" else 0.55,
                            edgecolor=SURFACE, linewidth=1.0)
                k = end + 1
            ties = [k for k, c in enumerate(cycles)
                    if c.get("decision", {}).get("own", {}).get(name, c.get("decision", {})).get("tie_broken")]
            for k in ties:
                ax.plot(t[k] + h / 2, -0.8, "v", color=INK, markersize=5)
            ax.set_yticks(range(len(rows)), rows)
            ax.set_ylim(-1.2, len(rows) - 0.4)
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


def _panel_title(ax, title, notes, alert=None):
    """Bold panel name, the muted notes after it and, in ink, an ``alert``; left-aligned
    above the axes."""
    head = ax.annotate(title, (0, 1), xycoords="axes fraction", xytext=(0, 6),
                       textcoords="offset points", color=INK, fontsize=ANIM_TITLE, weight="bold")
    note = ax.annotate(SEPARATOR.join(notes), (1, 0), xycoords=head, xytext=(8, 0),
                       textcoords="offset points", color=MUTED, fontsize=ANIM_SMALL, va="baseline")
    if alert:
        ax.annotate(alert, (1, 0), xycoords=note, xytext=(8, 0), textcoords="offset points",
                    color=INK, fontsize=ANIM_SMALL, weight="bold", va="baseline")


def _applied_pair(cycle):
    """Labels (E, O) selected and applied in this cycle; None for a vehicle that applied none
    (Fallback or a missed deadline, where the computed decision is discarded)."""
    pair = cycle.get("decision", {}).get("pair") or (None, None)
    return tuple(None if _flag(cycle, "fallback", name) or _flag(cycle, "kept_previous", name) else label
                 for name, label in zip(("E", "O"), pair))


def _driven_labels(cycles, j):
    """Label of the candidate that vehicle j (0: E, 1: O) drives in each cycle: the one selected
    in that cycle, the previous one where the previous pair was kept or the joint trajectory
    continued, None in Fallback."""
    labels, previous = [], None
    for cycle in cycles:
        name = ("E", "O")[j]
        if _continued(cycle, name):
            previous = cycle["continuation"][name]["pair"][j]
        elif not _flag(cycle, "kept_previous", name):
            previous = _applied_pair(cycle)[j]
        labels.append(previous)
    return labels


def _mode(cycle, name):
    """Planning mode of a vehicle in a cycle: FCP or OAP, or Fallback once the pair is in it."""
    return FALLBACK if _flag(cycle, "fallback", name) else (_plan_mode(cycle, name) or "")


def _badge(mode, name, pad):
    """Text of a mode badge and its text properties: OAP filled with the vehicle colour, FCP
    outlined in it, Fallback filled with the critical colour and marked with a warning sign
    (so the mode is never told by colour alone)."""
    color = COLORS[name]
    face, edge, ink = {"OAP": (color, color, "white"),
                       FALLBACK: (CRITICAL, CRITICAL, "white")}.get(mode, (SURFACE, color, INK))
    text = f"\N{WARNING SIGN} {mode.upper()}" if mode == FALLBACK else mode
    return text, {"color": ink, "weight": "bold",
                  "bbox": {"boxstyle": f"round,pad={pad}", "facecolor": face, "edgecolor": edge,
                           "linewidth": BADGE_LINE}}


def _label_rows(cycles, j_max=None):
    """Rows of the decisions timeline: L, R, K, then the FCP labels j = -j_max..j_max in
    order. Labels driven in the run but not in that list (outputs of older versions) follow."""
    rows = list(OAP_LABELS) + list(fcp_labels(j_max) if j_max else ())
    seen = {label for i in range(2) for label in _driven_labels(cycles, i) if label is not None}
    extra = sorted(seen - set(rows), key=lambda label: (not is_fcp_label(label),
                                                        fcp_index(label) if is_fcp_label(label) else 0, label))
    return tuple(rows + extra)


def candidate_name(label):
    """A candidate in words (cooperative_decision_making.tex Sec. 1): L, R, K, or FCP j by its sign."""
    if label in OAP_NAMES:
        return OAP_NAMES[label]
    if is_fcp_label(label):
        j = fcp_index(label)
        return "constant speed" if j == 0 else ("accelerate" if j > 0 else "decelerate")
    return ""


def _driving(cycle, mode, label):
    """What a vehicle does in a cycle, in words: its mode, then the candidate it drives
    (``label``; the kept one in a cycle that keeps the previous pair, none in Fallback)."""
    text = MODE_NAMES.get(mode, "")
    if mode == FALLBACK or label is None:
        return text
    return f"{text}  \N{RIGHTWARDS ARROW}  {label} {candidate_name(label)}"


def _view(steps, scene, stride, n_cycles):
    """Whole range (behind, ahead) around E in metres, the same in every frame. It holds the
    close-up, the bodies of E and O and every trajectory drawn in any cycle, up to the largest
    range."""
    x_E = steps["E"][: n_cycles * stride : stride, 0]
    rel_O = steps["O"][: n_cycles * stride : stride, 0] - x_E
    paths = [steps[key][..., 0] - x_E.reshape((-1,) + (1,) * (steps[key].ndim - 2))
             for key in ("planned", "candidates")]
    drawn = np.concatenate([path[np.isfinite(path)] for path in paths])
    rear = max(scene["L_E"] / 2, scene["L_O"] / 2 - rel_O.min(), -drawn.min())
    front = max(scene["L_E"] / 2, scene["L_O"] / 2 + rel_O.max(), drawn.max())
    behind, ahead = (min(np.ceil((reach + VIEW_MARGIN) / VIEW_STEP) * VIEW_STEP, limit)
                     for reach, limit in ((rear, VIEW_BEHIND_MAX), (front, VIEW_AHEAD_MAX)))
    return float(max(behind, CLOSE_BEHIND)), float(max(ahead, CLOSE_AHEAD))


def _layout(scene, behind, ahead, rows):
    """Figure height and the boxes (left, bottom, width, height) of the whole range ("road"),
    the close-up and the header, in inches. The height of each view follows from its width, so
    that one metre has the same length along and across the road."""
    width = ANIM_WIDTH - ANIM_LEFT - ANIM_RIGHT
    across = 3 * scene["W_lane"] + 2 * ROAD_MARGIN
    road = width * across / (behind + ahead)
    closeup = width * across / (CLOSE_BEHIND + CLOSE_AHEAD)
    closeup_bottom = ANIM_BOTTOM + road + STRIP_TITLE + RULER_SPACE
    header_bottom = closeup_bottom + closeup + PANEL_TITLE
    header = HEADER_ROW + (rows - 1) * COST_ROW
    boxes = {"road": (ANIM_LEFT, ANIM_BOTTOM, width, road),
             "closeup": (ANIM_LEFT, closeup_bottom, width, closeup),
             "header": (ANIM_LEFT, header_bottom, width, header)}
    return header_bottom + header + HEADER_PAD, boxes


def _ruler(ax, x_E, behind, ahead, step):
    """Longitudinal axis of a view: distance from E, which stays at the same place."""
    offsets = np.arange(np.ceil(-behind / step), np.floor(ahead / step) + 1) * step
    ax.set_xticks(x_E + offsets, [f"{offset:+.0f}".replace("-", MINUS) if offset else "0" for offset in offsets])


def _beyond(steps, scene, i, x0, x1):
    """(name, p_x, p_y, colour) of O, S and the extra obstacles where the body is outside the
    window [x0, x1]."""
    others = [("O", *steps["O"][i, :2], scene["L_O"], COLORS["O"])]
    others += [(name, x, y, scene["L_S"], COLORS["S"]) for name, x, y, _ in _obstacles(steps, i)]
    for name, x, y, length, color in others:
        half = length / 2
        if x + half < x0 or x1 < x - half:
            yield name, x, y, color


def _outside(steps, scene, i, x0, x1):
    """One note per vehicle whose body is outside the window [x0, x1]: its distance from E
    and its lane, e.g. "S 340 m ahead in lane 2"."""
    x_E = steps["E"][i, 0]
    notes = []
    for name, x, y, _ in _beyond(steps, scene, i, x0, x1):
        side = "ahead" if x > x_E else "behind"
        lane = 2 - round(y / scene["W_lane"])       # lane centres are (2 - n) W_lane (scenario.tex Sec. 1)
        notes.append(f"{name} {abs(x - x_E):.0f} m {side} in lane {lane}")
    return notes


def _edge_chips(ax, steps, scene, i, x0, x1):
    """Names O, S and the extra obstacles at the edge of the window [x0, x1] that they are
    beyond, at their lateral position, with the distance from E, e.g. "S 340 m ahead of E".
    Chips at the same edge and in the same lane are stacked downwards."""
    x_E = steps["E"][i, 0]
    low, high = ax.get_ylim()
    placed = []
    for name, x, y, color in _beyond(steps, scene, i, x0, x1):
        behind = x < x0
        text = f"{name} {abs(x - x_E):.0f} m " + ("behind E" if behind else "ahead of E")
        text = f"{LEFT_ARROW} {text}" if behind else f"{text} {RIGHT_ARROW}"
        below = sum(side == behind and abs(lane - y) < scene["W_lane"] / 2 for side, lane in placed)
        placed.append((behind, y))
        ax.annotate(text, (x0 if behind else x1, min(max(y, low), high)),
                    xytext=(EDGE_GAP if behind else -EDGE_GAP, -below * EDGE_PITCH),
                    textcoords="offset points", ha="left" if behind else "right", va="center",
                    color="white", fontsize=ANIM_SMALL, weight="bold", zorder=7, gid=EDGE_GID,
                    annotation_clip=False,
                    bbox={"boxstyle": f"round,pad={EDGE_PAD}", "facecolor": color,
                          "edgecolor": color})


def _mode_tags(ax, steps, scene, i, cycle):
    """Mode badge behind the bodies of E and O, the same badge as in the header."""
    for name in ("E", "O"):
        x, y = steps[name][i, :2]
        text, style = _badge(_mode(cycle, name), name, TAG_PAD)
        ax.annotate(text, (x - scene[f"L_{name}"] / 2, y), xytext=(-TAG_GAP, 0),
                    textcoords="offset points", ha="right", va="center", fontsize=ANIM_TAG,
                    zorder=6, annotation_clip=False, clip_on=True, **style)


def _chips(ax, paths, size=ANIM_CHIP, pitch=CHIP_PITCH):
    """Candidate labels (filled: selected). A label sits at the end point of its trajectory, or
    where the trajectory leaves the window at the right edge. A label that would cover one
    already placed, or a vehicle named at the edge (_edge_chips), moves along the road, away
    from the right edge if it is next to it, so it stays at the lateral position of its
    anchor; selected ones are placed first and so stay next to their anchor. A trajectory that
    does not enter the window has no label. ``size`` is the font size of a label and ``pitch``
    the size used to keep labels apart.
    paths: (path, label, color, chosen), path with rows (p_x, p_y)."""
    to_points = 72.0 / ax.figure.dpi
    x0, x1 = ax.get_xlim()
    edge = ax.transData.transform((x1, 0.0))[0] * to_points
    renderer = ax.figure.canvas.get_renderer()
    taken = [text.get_window_extent(renderer).extents * to_points
             for text in ax.texts if text.get_gid() == EDGE_GID]      # (left, bottom, right, top)
    half = pitch / 2
    for path, label, color, chosen in sorted(paths, key=lambda item: (not item[3], item[0][-1, 0])):
        if path[-1, 0] < x0 or x1 < path[0, 0]:
            continue
        x, y = path[-1] if path[-1, 0] <= x1 else (x1, np.interp(x1, path[:, 0], path[:, 1]))
        across, height = ax.transData.transform((x, y)) * to_points
        step = pitch if across + CHIP_SHIFT + pitch <= edge else -pitch
        shift = CHIP_SHIFT if step > 0 else -CHIP_SHIFT
        while any(left - half < across + shift < right + half and bottom - half < height < top + half
                  for left, bottom, right, top in taken):
            shift += step
        taken.append((across + shift - half, height - half, across + shift + half, height + half))
        ax.annotate(label, (x, y), xytext=(shift, 0), textcoords="offset points",
                    ha="center", va="center_baseline", fontsize=size, zorder=6 if chosen else 5,
                    color="white" if chosen else INK, weight="bold" if chosen else "normal",
                    annotation_clip=False,
                    bbox={"boxstyle": "round,pad=0.2", "facecolor": color if chosen else SURFACE,
                          "edgecolor": color, "linewidth": 0.8})


def _cost_slot(cand, chosen, short=False):
    """Text and style of one candidate in the cost row of the header (``short``: the cost is
    rounded to a whole number and an infeasible candidate is marked with a cross)."""
    if not cand["feasible"]:
        return f"{cand['label']} {'×' if short else 'infeasible'}", FAINT, "normal"
    cost = f"{cand['cost']:.0f}" if short else f"{cand['cost']:.1f}"
    cost = cost.replace("-", MINUS)
    return f"{cand['label']} {cost}", (INK if chosen else MUTED), ("bold" if chosen else "normal")


def _header(ax, width, rows, cycle, speeds, driven):
    """Header in inch coordinates. Row 1: time, then for E and O the mode badge, the mode and
    the candidate the vehicle drives in words (``driven``: its label) and the speed.
    Row 2 (rows == 2): cost of every candidate, the selected one in bold."""
    ax.clear()
    ax.set_axis_off()
    ax.set_xlim(0, width)
    ax.set_ylim(0, HEADER_ROW + (rows - 1) * COST_ROW)
    top = (rows - 1) * COST_ROW + HEADER_ROW / 2
    ax.text(0, top, f"t = {cycle['t']:.1f} s", color=INK, fontsize=ANIM_TIME, weight="bold",
            va="center_baseline")
    pair = _applied_pair(cycle)
    if rows > 1 and "candidates" in cycle:
        ax.text(0, COST_ROW / 2, "candidate cost", color=MUTED, fontsize=ANIM_SMALL,
                va="center_baseline")
    for j, name in enumerate(("E", "O")):
        x = HEADER_BLOCK_X + j * HEADER_BLOCK_WIDTH
        ax.plot(x + HEADER_SWATCH, top, "s", color=COLORS[name], markersize=ANIM_TITLE, clip_on=False)
        ax.text(x + HEADER_NAME, top, name, color=INK, fontsize=ANIM_NAME, weight="bold",
                va="center_baseline")
        mode = _mode(cycle, name)
        text, style = _badge(mode, name, BADGE_PAD)
        badge = ax.text(x + HEADER_MODE, top, text, fontsize=ANIM_MODE, va="center_baseline", **style)
        doing = ax.annotate(_driving(cycle, mode, driven[name]), (1, 0), xycoords=badge,
                            xytext=(HEADER_GAP, 0), textcoords="offset points", color=INK,
                            fontsize=ANIM_TEXT, va="bottom")
        ax.annotate(f"{speeds[name]:.1f} m/s", (1, 0), xycoords=doing, xytext=(HEADER_GAP, 0),
                    textcoords="offset points", color=MUTED, fontsize=ANIM_TEXT, va="bottom")
        if rows > 1:
            cands = cycle.get("candidates", {}).get(name, [])
            # Seven FCP candidates share the width that three OAP candidates use at HEADER_SLOT.
            room = HEADER_BLOCK_WIDTH - HEADER_MODE - HEADER_SLOT_GAP
            pitch = min(HEADER_SLOT, room / max(len(cands), 1))
            short = pitch < HEADER_SLOT
            for slot, cand in enumerate(cands):
                text, color, weight = _cost_slot(cand, cand["label"] == pair[j], short)
                ax.text(x + HEADER_MODE + slot * pitch, COST_ROW / 2, text, color=color,
                        fontsize=ANIM_CHIP if short else ANIM_SMALL, weight=weight, va="center_baseline")


def _tint(color, ground, share=OTHER_TINT):
    """Opaque lighter shade of a colour: ``share`` of it mixed with the ground it is drawn on.
    Unlike a transparent line, lines of this shade do not darken where they overlap."""
    from matplotlib.colors import to_rgb

    return tuple(share * c + (1 - share) * g for c, g in zip(to_rgb(color), to_rgb(ground)))


def _stroke(style, detail):
    """Line style of a view: as given in the close-up (``detail``), thinner in the whole range."""
    return style if detail else {**style, "linewidth": style["linewidth"] * STRIP_LINE}


def _animate(out: Path, name: str, draw, legend, fps: int, cost_row: bool = False):
    """One frame per planning cycle: a header, a close-up that follows E and the whole range.

    Both views have equal axes, so bodies and distances are drawn to scale. The close-up shows
    CLOSE_BEHIND behind and CLOSE_AHEAD ahead of E; the whole range is the same in every frame
    (see _view) and marks the close-up with a box. draw(ax, steps, k, i, cycle, mark) adds the
    trajectories of cycle k, whose first simulation step is i, to a view. In the close-up,
    mark(plan, color) puts the position marks of a tracked trajectory every MARK_PERIOD from
    the time of the frame; in the whole range mark is None and draw uses thin lines, no marks.
    ``legend`` lists (label, Line2D properties) of the line styles that draw uses."""
    steps, cycles, metrics = load(out)
    scene, h = metrics["config"]["scene"], metrics["config"]["planner"]["h"]
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle
    from PIL import Image

    names = ("E", "O")
    stride = round(h / scene["dt_sim"])
    per = max(round(MARK_PERIOD / h), 1)
    rows = 2 if cost_row else 1
    dot = {"linestyle": "none", "marker": "o", "markersize": MARK_SIZE, "markeredgecolor": SURFACE,
           "markeredgewidth": MARK_RING}
    legend = [*legend, (f"planned position every {MARK_PERIOD:g} s", {"color": MUTED, **dot})]
    handles = [Line2D([], [], **style) for _, style in legend]
    behind, ahead = _view(steps, scene, stride, len(cycles))
    driven = [_driven_labels(cycles, j) for j in range(len(names))]
    # A kept or continued trajectory started `age` planning periods before the frame.
    ages, age = [], 0
    for cycle in cycles:
        continued = [c["k"] for c in cycle.get("continuation", {}).values()]
        age = continued[0] if continued else age + 1 if cycle.get("kept_previous") else 0
        ages.append(age)
    frames = []
    with _style(ANIM_TEXT, ANIM_SMALL):
        height, boxes = _layout(scene, behind, ahead, rows)
        fig = plt.figure(figsize=(ANIM_WIDTH, height), dpi=ANIM_DPI)
        road, close, header = (
            fig.add_axes((left / ANIM_WIDTH, bottom / height, width / ANIM_WIDTH, size / height))
            for left, bottom, width, size in (boxes[key] for key in ("road", "closeup", "header")))
        for k, cycle in enumerate(cycles):
            i = k * stride
            x_E = steps["E"][i, 0]
            x0, x1 = x_E - CLOSE_BEHIND, x_E + CLOSE_AHEAD

            close.clear()
            _road(close, scene, x0, x1, marks=True)
            _ruler(close, x_E, CLOSE_BEHIND, CLOSE_AHEAD, CLOSE_RULER_STEP)
            _bodies(close, steps, scene, i, size=ANIM_BODY)
            _mode_tags(close, steps, scene, i, cycle)
            _edge_chips(close, steps, scene, i, x0, x1)

            def mark(plan, color, first=ages[k] + per):
                close.plot(plan[first::per, 0], plan[first::per, 1], color=color, zorder=3.5, **dot)

            draw(close, steps, k, i, cycle, mark)
            missed = ", ".join(n for n in names if cycle.get("deadline_missed", {}).get(n))
            _panel_title(close, "Close-up", ["drawn to scale", "follows E", "distance from E [m]"],
                         f"deadline missed: {missed} \N{RIGHTWARDS ARROW} previous pair kept"
                         if cycle.get("kept_previous") else None)
            close.legend(handles, [label for label, _ in legend], loc="upper right",
                         bbox_to_anchor=(1.0, -LEGEND_DROP / boxes["closeup"][3]), ncols=len(legend),
                         borderaxespad=0, borderpad=0, handlelength=3.4, columnspacing=1.6,
                         fontsize=ANIM_SMALL, labelcolor=MUTED)

            road.clear()
            _road(road, scene, x_E - behind, x_E + ahead, marks=True)
            road.set_yticks([])
            _ruler(road, x_E, behind, ahead, RULER_STEP)
            road.tick_params(axis="x", labelsize=STRIP_TEXT)
            _bodies(road, steps, scene, i, size=STRIP_TEXT, beside=True)
            draw(road, steps, k, i, cycle, None)
            low, high = road.get_ylim()
            road.add_patch(Rectangle((x0, low), x1 - x0, high - low, fill=False, edgecolor=INK,
                                     linewidth=BOX_LINE, zorder=6, clip_on=False))
            outside = _outside(steps, scene, i, x_E - behind, x_E + ahead)
            _panel_title(road, "Whole range",
                         ["drawn to scale", "box: close-up", "distance from E [m]"]
                         + (["outside: " + ", ".join(outside)] if outside else []))

            _header(header, boxes["header"][2], rows, cycle, {n: steps[n][i, 3] for n in names},
                    {n: driven[j][k] for j, n in enumerate(names)})
            fig.canvas.draw()
            frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)
    frames[0].save(Path(out) / name, save_all=True, append_images=frames[1:],
                   duration=round(1000 / fps), loop=0)


def render_gif(out: Path, fps: int = 10):
    style = {"linewidth": 2.0, "linestyle": PLAN_DASH}

    def draw(ax, steps, k, i, cycle, mark):
        for j, name in enumerate(("E", "O")):
            ax.plot(*steps["planned"][k, j].T, color=COLORS[name], zorder=2, **_stroke(style, mark))
            if mark:
                mark(steps["planned"][k, j], COLORS[name])

    _animate(out, "episode.gif", draw, [("tracked plan", {"color": MUTED, **style})], fps)


def render_candidates_gif(out: Path, fps: int = 10):
    """Every feasible candidate of E and O per cycle: the selected pair as bold lines, the others
    as thin lines in a lighter shade under them, so a candidate that shares its path with the
    selected one shows where it runs on beyond it. Where the lines of E and O share a lane, the
    vehicle ahead is drawn on top, so each vehicle's own line is seen from its body on.
    In both views a candidate carries its label at its end point, or where it leaves the view
    (filled: selected); the header lists each candidate's cost (bold: selected). The selected
    pair is the tracked plan and carries the position marks in the close-up.
    In a cycle that applies no new pair (Fallback, or a missed deadline that keeps the previous
    pair) the tracked trajectory is dotted and no candidate is highlighted."""
    steps, cycles, metrics = load(out)
    planner = metrics["config"]["planner"]
    horizon = np.arange(planner["N"] + 1) * planner["h"]
    selected = {"linewidth": 2.6, "linestyle": "-", "solid_capstyle": "round"}
    other = {"linewidth": 1.8, "linestyle": "-"}
    prediction = {"color": COLORS["S"], "linewidth": 2.4, "linestyle": PREDICTION_DASH, "alpha": 0.6}
    reference = {"linewidth": 2.0, "linestyle": ":"}
    end = {"marker": "|", "markersize": 10, "markeredgewidth": 2}
    legend = [("selected", {"color": MUTED, **selected}),
              ("other feasible", {"color": _tint(MUTED, SURFACE), **other})]
    if np.any(_obstacle_states(steps)[..., 2] != 0.0):      # a stopped obstacle has no path to draw
        legend.append(("S predicted", prediction))
    dotted = [label for key, label in (("fallback", "Fallback reference"),
                                       ("kept_previous", "kept previous trajectory"),
                                       ("continuation", "continued joint trajectory"))
              if any(c.get(key) for c in cycles)]
    if dotted:
        legend.append((" / ".join(dotted), {"color": MUTED, **reference}))

    def draw(ax, steps, k, i, cycle, mark):
        # Every obstacle over the same horizon as the candidates, constant velocity and fixed
        # p_y (the obstacle model the planners use).
        for _, s_x, s_y, s_v in _obstacles(steps, i):
            s_path = s_x + s_v * horizon
            ax.plot(s_path, np.full_like(s_path, s_y), zorder=2, **_stroke(prediction, mark))
            ax.plot(s_path[-1], s_y, color=COLORS["S"], zorder=3,
                    **(end if mark else {**end, "markersize": end["markersize"] * STRIP_LINE}))
        pair = _applied_pair(cycle)
        labels = []
        names = ("E", "O")
        ranks = np.argsort(np.argsort([steps[name][i, 0] for name in names]))   # 0: rear vehicle
        for j, name in enumerate(names):
            color, lift = COLORS[name], LAYER * ranks[j]
            if pair[j] is None:
                ax.plot(*steps["planned"][k, j].T, color=color, zorder=3 + lift, **_stroke(reference, mark))
            if mark:
                mark(steps["planned"][k, j], color)
            for s, cand in enumerate(cycle.get("candidates", {}).get(name, [])):
                path = steps["candidates"][k, j, s]
                if not cand["feasible"] or np.isnan(path).any():
                    continue
                chosen = cand["label"] == pair[j]
                ax.plot(path[:, 0], path[:, 1], color=color if chosen else _tint(color, ROAD),
                        zorder=(3 if chosen else 2) + lift, **_stroke(selected if chosen else other, mark))
                labels.append((path, cand["label"], color, chosen))
        if mark:
            _chips(ax, labels)
        else:
            _chips(ax, labels, STRIP_CHIP, STRIP_CHIP_PITCH)

    _animate(out, "candidates.gif", draw, legend, fps, cost_row=True)


def render_all(out: Path, gif: bool = False):
    render_scene(out)
    render_states(out)
    render_decisions(out)
    render_compute_time(out)
    if gif:
        render_gif(out)
        render_candidates_gif(out)

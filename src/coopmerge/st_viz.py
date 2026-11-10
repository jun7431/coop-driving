"""Per-lane s-t diagram of executed states with the required-gap bands.

The bands use the same definitions as feasibility.pair_gap: a pair is active
in a lane when both bodies' lateral projections touch it, the leader is the
actor with the larger center s, and the band spans
[leader rear - (min_gap + time_headway * follower speed), leader rear].
A follower violates the gap rule exactly when its front bumper enters the band.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .feasibility import PAIR_IDS, occupied_lanes, projected_extents

ACTORS = ("V1", "V2", "accident")
PAIRS = ((0, 1), (0, 2), (1, 2))


def lane_st_bands(states, accident, sizes, road, config):
    """Occupancy, longitudinal half extents and per-lane gap bands.

    states: (N, 2, 4) rows V1, V2 with columns s, d, yaw, v.
    accident: (4,) static accident state. sizes: three (length, width) pairs.
    Returns (actors, occupancy, half_extent, bands): actors (N, 3, 4),
    occupancy (N, 3, lanes) bool, half_extent (N, 3) and bands, a dict keyed by
    (pair_id, lane_index) with arrays low, high, follower_front, active (N,).
    """
    states = np.asarray(states, dtype=float)
    static = np.broadcast_to(np.asarray(accident, dtype=float), (len(states), 4))
    actors = np.stack([states[:, 0], states[:, 1], static], axis=1)
    occupancy = np.stack([occupied_lanes(actors[:, i], sizes[i], road) for i in range(3)], axis=1)
    half_extent = np.stack([projected_extents(actors[:, i], *sizes[i])[0] for i in range(3)], axis=1)
    bands = {}
    for (i, j), pair_id in zip(PAIRS, PAIR_IDS):
        s_i, s_j = actors[:, i, 0], actors[:, j, 0]
        i_leads = s_i > s_j
        leader_s = np.where(i_leads, s_i, s_j)
        leader_half = np.where(i_leads, half_extent[:, i], half_extent[:, j])
        follower_s = np.where(i_leads, s_j, s_i)
        follower_half = np.where(i_leads, half_extent[:, j], half_extent[:, i])
        follower_speed = np.where(i_leads, actors[:, j, 3], actors[:, i, 3])
        follower_speed = np.where(s_i == s_j, np.maximum(actors[:, i, 3], actors[:, j, 3]), follower_speed)
        high = leader_s - leader_half
        low = high - (config.min_gap + config.time_headway * follower_speed)
        for lane in range(occupancy.shape[2]):
            bands[pair_id, lane] = {"low": low, "high": high, "follower_front": follower_s + follower_half,
                                    "active": occupancy[:, i, lane] & occupancy[:, j, lane]}
    return actors, occupancy, half_extent, bands


def render_st(rollout, config, out: Path, history=None):
    """Write fig_st.png: one panel per lane, lane 1 (leftmost) on top.

    Solid strips are executed body extents along s while the body touches the
    lane; dashed lines are the active reference centers; shaded bands are the
    required gaps behind the leader; x marks follower front bumpers inside a band.
    history (replanning only) adds decision times and selection changes.
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    time = np.asarray(rollout.arrays["time"], dtype=float)
    initial = rollout.initial_state
    road = initial.road
    accident = initial.accident
    sizes = [(car.length, car.width) for car in (*initial.vehicles, accident)]
    accident_state = [accident.s, accident.d, accident.yaw, accident.v]
    actors, occupancy, half_extent, bands = lane_st_bands(
        rollout.arrays["vehicles"], accident_state, sizes, road, config)
    reference = rollout.arrays.get("reference_states")
    if reference is not None:
        reference_occupancy = np.stack([occupied_lanes(np.asarray(reference)[:, i], sizes[i], road)
                                        for i in range(2)], axis=1)
    colors = {"V1": "#7158DB", "V2": "#168C9F", "accident": "#D95F51"}
    band_color, ink, muted, grid = "#E8A33D", "#182534", "#65778A", "#DCE3EB"
    lanes = occupancy.shape[2]
    style = {"font.family": "DejaVu Sans", "axes.spines.top": False, "axes.spines.right": False,
             "axes.labelcolor": muted, "xtick.color": muted, "ytick.color": muted}
    with plt.rc_context(style):
        fig, axes = plt.subplots(lanes, 1, figsize=(12, 3.0 * lanes + 1.6), sharex=True, sharey=True,
                                 facecolor="#F3F5F8")
        fig.subplots_adjust(left=.08, right=.97, top=.86, bottom=.08, hspace=.18)
        fig.text(.06, .955, "COOPMERGE  /  S-T BY LANE", color=muted, fontsize=10, weight="bold")
        fig.text(.06, .915, "Executed motion and required gaps", color=ink, fontsize=20, weight="bold")
        fig.text(.06, .885, f"Band = leader rear - ({config.min_gap:g} m + {config.time_headway:g} s x follower speed). "
                 "Solid: executed body extent; dashed: active reference center.", color=muted, fontsize=9)
        for lane, ax in enumerate(axes):
            ax.set_facecolor("white")
            ax.grid(color=grid, alpha=.65)
            ax.spines[["left", "bottom"]].set_color(grid)
            ax.set_ylabel(f"Lane {lane + 1}\ns [m]", color=ink)
            for pair_id in PAIR_IDS:
                band = bands[pair_id, lane]
                if band["active"].any():
                    ax.fill_between(time, band["low"], band["high"], where=band["active"], color=band_color,
                                    alpha=.25, linewidth=0, step="mid")
                    inside = band["active"] & (band["follower_front"] > band["low"] + 1e-9)
                    if inside.any():
                        ax.scatter(time[inside], band["follower_front"][inside], marker="x", s=10,
                                   color="#B94738", linewidths=.8, zorder=5)
            for i, name in enumerate(ACTORS):
                present = occupancy[:, i, lane]
                if present.any():
                    s = actors[:, i, 0]
                    ax.fill_between(time, s - half_extent[:, i], s + half_extent[:, i], where=present,
                                    color=colors[name], alpha=.9, linewidth=0, step="mid")
                    ax.plot(time, np.where(present, s, np.nan), color=colors[name], lw=1.0)
                if reference is not None and i < 2 and reference_occupancy[:, i, lane].any():
                    ax.plot(time, np.where(reference_occupancy[:, i, lane], reference[:, i, 0], np.nan),
                            color=colors[name], lw=1.0, ls="--", alpha=.8)
            for entry in history or ():
                changed = entry.get("selection_changed")
                ax.axvline(entry["global_time"], color=ink if changed else grid, lw=.9 if changed else .6,
                           alpha=.6 if changed else 1, zorder=0)
        for entry in history or ():
            if entry.get("selection_changed") or entry["index"] == 0:
                label = "/".join(entry["selected"]) if entry.get("selected") else entry["status"]
                axes[0].annotate(label, (entry["global_time"], .98), xycoords=("data", "axes fraction"),
                                 xytext=(2, 0), textcoords="offset points", fontsize=7, color=ink, rotation=90,
                                 ha="left", va="top", bbox={"fc": "white", "ec": "none", "alpha": .8, "pad": 1})
        axes[-1].set_xlabel("Time [s]")
        handles = [plt.Line2D([], [], color=colors[name], lw=5, label=name) for name in ACTORS]
        handles.append(plt.Line2D([], [], color=muted, lw=1, ls="--", label="reference center"))
        handles.append(plt.Rectangle((0, 0), 1, 1, color=band_color, alpha=.25, label="required gap"))
        handles.append(plt.Line2D([], [], color="#B94738", marker="x", lw=0, label="front bumper in band"))
        if history:
            handles.append(plt.Line2D([], [], color=ink, lw=.9, alpha=.6, label="selection change"))
        fig.legend(handles=handles, loc="upper right", bbox_to_anchor=(.97, .955), ncol=3, frameon=False, fontsize=8)
        fig.savefig(Path(out) / "fig_st.png", dpi=140)
        plt.close(fig)

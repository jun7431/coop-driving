"""Render recorded states as a road view and vehicle telemetry dashboard."""
from __future__ import annotations

from pathlib import Path

import numpy as np


def render_scene(scene, rollout, out: Path, gif=False):
    import matplotlib
    matplotlib.use("Agg")

    # Scope styling to these figures; the original Kit renderer keeps its style.
    with matplotlib.rc_context({"font.family": "DejaVu Sans", "font.size": 10,
                                "axes.unicode_minus": False, "savefig.facecolor": "auto"}):
        _render_scene(scene, rollout, out, gif)


def _render_scene(scene, rollout, out, gif):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.offsetbox import AnnotationBbox, DrawingArea
    from matplotlib.patches import FancyBboxPatch, Rectangle
    from PIL import Image

    ink, muted, border = "#182534", "#65778A", "#DCE3EB"
    colors = {"V1": "#7158DB", "V2": "#168C9F", "accident": "#D95F51"}
    trail_colors = ("#BEAEFF", "#65D5DF")
    vehicles = rollout.arrays["vehicles"]
    times = rollout.arrays["time"]
    accident = rollout.initial_state.accident
    reference = rollout.arrays.get("reference_states")
    fig = plt.figure(figsize=(14.4, 9), dpi=100, facecolor="#F3F5F8")

    def label(x, y, text, size=10, color=muted, weight="normal", **kwargs):
        return fig.text(x, y, text, fontsize=size, color=color, weight=weight, **kwargs)

    def card(x, y, width, height):
        fig.add_artist(FancyBboxPatch((x, y - .003), width, height,
                       boxstyle="round,pad=0,rounding_size=0.012", transform=fig.transFigure,
                       facecolor="#E8EDF3", edgecolor="none", zorder=-3))
        fig.add_artist(FancyBboxPatch((x, y), width, height,
                       boxstyle="round,pad=0,rounding_size=0.012", transform=fig.transFigure,
                       facecolor="white", edgecolor=border, linewidth=.7, zorder=-2))

    label(.035, .957, "COOPMERGE   /   SIMULATION", 10, weight="bold")
    label(.035, .912, "Three-lane driving demo", 25, ink, "bold")
    label(.036, .879, "Recorded vehicle states  /  rolling-reference tracking" if "active_plan_index" in rollout.arrays
          else "Recorded vehicle states  /  fixed-reference tracking" if reference is not None
          else "Recorded vehicle states  /  acceleration & curvature inputs", 10)
    time_label = label(.742, .918, "", 23, ink, "bold")
    status = label(.967, .958, "", 9, ink, "bold", ha="right",
                   bbox={"boxstyle": "round,pad=.5", "fc": "#E5EBF2", "ec": "none"})
    label(.743, .881, f"Simulation time  /  {scene.T_demo:g} s configured", 9)
    fig.add_artist(Rectangle((.742, .867), .225, .004, transform=fig.transFigure,
                            facecolor=border, edgecolor="none"))
    progress = Rectangle((.742, .867), 0, .004, transform=fig.transFigure,
                         facecolor=colors["V1"], edgecolor="none")
    fig.add_artist(progress)

    card(.025, .51, .69, .32)
    card(.025, .17, .69, .32)
    label(.047, .797, "01   SCENE OVERVIEW", 11, ink, "bold")
    label(.047, .772, "All actors  /  longitudinal position in metres", 9)
    label(.047, .457, "02   VEHICLE 1 FOLLOW CAMERA", 11, ink, "bold")
    label(.047, .432, "Local view  /  vehicle center positions", 9)
    axes = [fig.add_axes((.100, .578, .593, .170)),
            fig.add_axes((.100, .238, .593, .170))]
    global_min = min(accident.s, float(vehicles[:, :, 0].min())) - scene.map_margin
    global_max = max(accident.s, float(vehicles[:, :, 0].max())) + scene.map_margin
    # Accommodate even a fully stationary scene without a configured margin.
    if global_max <= global_min:
        global_min, global_max = global_min - 25, global_max + 25

    def road(ax):
        ax.set_facecolor("#E4EAD0")
        for lane in (1, 2, 3):
            d = (2 - lane) * scene.W
            ax.axhspan(d - scene.W / 2, d + scene.W / 2,
                       color="#354354" if lane % 2 else "#303D4D", zorder=0)
        for d in (-scene.W / 2, scene.W / 2):
            ax.axhline(d, color="#CDD8E5", lw=1.4, ls=(0, (10, 8)), alpha=.8, zorder=1)
        for d in (-1.5 * scene.W, 1.5 * scene.W):
            ax.axhline(d, color="#DDC994", lw=2, zorder=2)
        ax.set_ylim(-1.62 * scene.W, 1.62 * scene.W)
        ax.set_yticks([scene.W, 0, -scene.W], ["LANE 1", "LANE 2", "LANE 3"])
        ax.tick_params(axis="y", length=0, pad=12, labelsize=8, colors=muted)
        ax.tick_params(axis="x", length=0, pad=9, labelsize=8, colors=muted)
        ax.spines[:].set_visible(False)

    def car_icon(color, width):
        # Fixed-size symbols remain readable in the compressed overview.
        height = width * .47
        icon = DrawingArea(width, height, 0, 0)
        for x in (.18, .70):
            for y in (0, .84):
                icon.add_artist(Rectangle((width*x, height*y), width*.17, height*.16,
                                         facecolor="#101D2B", edgecolor="none"))
        icon.add_artist(FancyBboxPatch((0, height*.06), width, height*.88,
                        boxstyle=f"round,pad=0,rounding_size={height*.24}",
                        facecolor=color, edgecolor="#FFFFFF", linewidth=.85))
        icon.add_artist(FancyBboxPatch((width*.24, height*.2), width*.49, height*.6,
                        boxstyle="round,pad=0,rounding_size=1.8", facecolor="#203547",
                        edgecolor="none"))
        icon.add_artist(Rectangle((width*.39, height*.23), width*.16, height*.54,
                                 facecolor=color, edgecolor="none"))
        for y in (.18, .70):
            icon.add_artist(Rectangle((width*.91, height*y), width*.045, height*.12,
                                     facecolor="#FFF2C8", edgecolor="none"))
            icon.add_artist(Rectangle((width*.035, height*y), width*.035, height*.12,
                                     facecolor="#F6B4A8", edgecolor="none"))
        return icon

    annotations, traces, reference_lines = [], [], []
    for view_index, ax in enumerate(axes):
        road(ax)
        current_traces = []
        current_references = []
        for i, name in enumerate(("V1", "V2")):
            if reference is not None:
                path = rollout.arrays[f"path_{name}"]
                ref_line, = ax.plot(path[:, 0], path[:, 1], color=trail_colors[i], lw=1.3,
                                   ls=(0, (4, 4)), alpha=.55, zorder=2)
                current_references.append(ref_line)
            line, = ax.plot([], [], color=trail_colors[i], lw=2, alpha=.95, zorder=3)
            current_traces.append(line)
        traces.append(current_traces)
        reference_lines.append(current_references)
        current = {}
        for name, color in colors.items():
            box = AnnotationBbox(car_icon(color, 29 if view_index == 0 else 38),
                                 (0, 0), frameon=False, pad=0, annotation_clip=True, zorder=5)
            ax.add_artist(box)
            text = ax.annotate("STOPPED" if name == "accident" else name, (0, 0),
                               xytext=(0, -22 if name == "accident" else 15),
                               textcoords="offset points", ha="center", va="center",
                               color="#FFFFFF", fontsize=7, weight="bold", annotation_clip=True,
                               bbox={"boxstyle": "round,pad=.25", "fc": "#23303F", "ec": "none", "alpha": .9},
                               zorder=6)
            current[name] = (box, text)
        annotations.append(current)
    axes[0].set_xlim(global_min, global_max)

    # Keep the legend outside the road, away from vehicles and paths.
    for x, name in ((.047, "V1"), (.109, "V2")):
        fig.add_artist(Line2D([x, x+.018], [.529, .529], transform=fig.transFigure,
                             color=colors[name], lw=2.5))
        label(x+.023, .525, name, 8)
    label(.183, .525, "Solid: actual path", 8)
    if reference is not None:
        fig.add_artist(Line2D([.315, .337], [.529, .529], transform=fig.transFigure,
                             color="#8898AA", lw=1.5, ls="--"))
        label(.345, .525, "Dashed: reference", 8)
    label(.693, .525, "Travel direction  +s  →", 8, ha="right")
    camera_note = label(.047, .185, "", 9)
    selection_note = label(.693, .797, "", 9, ha="right")
    label(.693, .185, "110 m viewing window", 8, ha="right")

    telemetry = []
    for i, (name, y) in enumerate((("V1", .595), ("V2", .34))):
        card(.735, y, .24, .235)
        fig.add_artist(Rectangle((.753, y+.191), .004, .018, transform=fig.transFigure,
                                facecolor=colors[name], edgecolor="none"))
        label(.765, y+.193, f"VEHICLE {i+1}", 10, ink, "bold")
        label(.955, y+.194, "CURRENT", 8, ha="right")
        speed = label(.753, y+.125, "", 34, colors[name], "bold")
        label(.900, y+.132, "m/s", 12)
        ref = label(.755, y+.092, "", 9)
        accel = label(.755, y+.060, "", 10, ink)
        position = label(.755, y+.026, "", 9)
        telemetry.append((speed, ref, accel, position))

    card(.735, .17, .24, .15)
    label(.755, .288, "SCENE LANDMARKS", 10, ink, "bold")
    label(.755, .253, f"Accident · lane {scene.accident_lane}", 9, colors["accident"])
    accident_delta = label(.955, .253, "", 10, ink, ha="right")
    label(.755, .222, "Left turn", 9)
    turn_delta = label(.955, .222, "", 10, ink, ha="right")
    label(.755, .189, "Δs from V1 · + ahead / − behind", 8)
    label(.035, .111, "READING THE VIEW", 9, ink, "bold")
    label(.035, .082, "The overview compresses longitudinal distance. Vehicle symbols show center positions; size and heading are schematic.", 9)
    label(.035, .055, "Speed and acceleration come from recorded states. Reference values are shown only when a tracking demo is active.", 9)
    label(.965, .111, f"3 LANES   /   {scene.W:g} m EACH", 9, ha="right")

    def update(index):
        time = float(times[index])
        state = vehicles[index]
        if "active_plan_index" in rollout.arrays:
            active_index = int(rollout.arrays["active_plan_index"][index])
            ids = rollout.arrays["plan_selection_ids"][active_index]
            selection_note.set_text(f"Active: {ids[0]} / {ids[1]}")
            for view in reference_lines:
                for i, line in enumerate(view):
                    path = rollout.arrays[f"plan_{active_index:03d}_path_V{i+1}"]
                    line.set_data(path[:, 0], path[:, 1])
        positions = {"V1": tuple(state[0, :2]), "V2": tuple(state[1, :2]),
                     "accident": (accident.s, accident.d)}
        for view in annotations:
            for name, (box, text) in view.items():
                box.xy = positions[name]
                box.xybox = positions[name]
                text.xy = positions[name]
        for view in traces:
            for i, line in enumerate(view):
                line.set_data(vehicles[:index+1, i, 0], vehicles[:index+1, i, 1])
        axes[1].set_xlim(state[0, 0] - 35, state[0, 0] + 75)
        camera_note.set_text(f"V1 center  s = {state[0, 0]:.1f} m    /    d = {state[0, 1]:+.2f} m")
        accident_delta.set_text(f"{accident.s - state[0, 0]:+.1f} m")
        turn_delta.set_text(f"{scene.turn_s - state[0, 0]:+.1f} m")
        # State i follows interval i-1; no acceleration has acted at t=0.
        acceleration = rollout.arrays["effective_acceleration"][index-1] if index else None
        for i, (speed, ref, accel, position) in enumerate(telemetry):
            speed.set_text(f"{state[i, 3]:.2f}")
            ref.set_text(f"Reference now  {reference[index, i, 3]:.2f} m/s" if reference is not None
                         else f"Initial speed  {vehicles[0, i, 3]:.2f} m/s")
            accel.set_text(f"Acceleration  {acceleration[i]:+.2f} m/s²" if acceleration is not None
                           else "Acceleration  —  (initial state)")
            position.set_text(f"s  {state[i, 0]:.1f} m     d  {state[i, 1]:+.2f} m")
        time_label.set_text(f"{time:05.2f} s")
        progress.set_width(.225 * min(1., time / scene.T_demo))
        occurred = {event["kind"] for event in rollout.events if event["time"] <= time}
        if {"collision", "offroad"} <= occurred:
            message, bg, fg = "COLLISION / OFF ROAD", "#FBE7E3", "#B94738"
        elif "collision" in occurred:
            message, bg, fg = "COLLISION", "#FBE7E3", "#B94738"
        elif "offroad" in occurred:
            message, bg, fg = "OFF ROAD", "#FBE7E3", "#B94738"
        elif "replanning_failed" in occurred:
            message, bg, fg = "REPLAN FAILED", "#FBE7E3", "#B94738"
        elif index == len(vehicles)-1:
            message, bg, fg = "PLAYBACK ENDED", "#E5EBF2", ink
        else:
            message, bg, fg = "PLAYBACK", "#E5EBF2", ink
        status.set_text(message)
        status.set_color(fg)
        status.get_bbox_patch().set_facecolor(bg)

    try:
        update(0)
        fig.savefig(out / "initial_scene.png", dpi=140)
        update(len(vehicles)-1)
        fig.savefig(out / "final_scene.png", dpi=140)
        if gif:
            fps = 10  # Display cadence only; physics and saved states are unchanged.
            stride = max(1, round(1 / (fps * scene.dt_sim)))
            indices = list(range(0, len(vehicles), stride))
            if indices[-1] != len(vehicles)-1:
                indices.append(len(vehicles)-1)
            frames = []
            for index in indices:
                update(index)
                fig.canvas.draw()
                frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
            frames.extend([frames[-1]] * fps)
            # Include the terminal status colors in the shared GIF palette.
            palette_sample = Image.new("RGB", (frames[0].width, frames[0].height * 2))
            palette_sample.paste(frames[0], (0, 0))
            palette_sample.paste(frames[-1], (0, frames[0].height))
            palette = palette_sample.quantize(colors=128)
            frames = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in frames]
            frames[0].save(out / "episode.gif", save_all=True, append_images=frames[1:],
                           duration=round(1000 / fps), loop=0, disposal=2, optimize=True)
    finally:
        plt.close(fig)

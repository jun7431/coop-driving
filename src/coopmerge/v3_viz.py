"""Show the complete v3 initial arrangement and a moving detailed view."""
from __future__ import annotations

from pathlib import Path

import numpy as np


def render_scene(bank, scene, trajectory, metrics, out: Path, gif=False):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.offsetbox import AnnotationBbox, DrawingArea
    from matplotlib.patches import FancyBboxPatch, Rectangle
    from PIL import Image

    colors = {"V1": "#6750C5", "V2": "#167CBA", "accident": "#C8463F"}
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.6), gridspec_kw={"height_ratios": [1, 1.3]})
    fig.subplots_adjust(left=.13, right=.98, top=.86, bottom=.10, hspace=.45)
    fig.suptitle("v3 initial scene: 3 lanes, obstacle in lane 2", fontsize=15)
    clock = fig.text(.5, .91, "", ha="center", fontsize=11)
    global_min = -scene.D_2 - scene.map_margin
    global_max = max(scene.D_acc, float(trajectory[-1, 0]),
                     float(bank.agents[0, 0, len(trajectory) - 1, 0])) + scene.map_margin

    def road(ax):
        for lane in (1, 2, 3):
            d = (2 - lane) * scene.W
            ax.axhspan(d - scene.W / 2, d + scene.W / 2,
                       color="#E6E9ED" if lane % 2 else "#D9DDE2", zorder=0)
        for d in (-scene.W / 2, scene.W / 2):
            ax.axhline(d, color="white", lw=2, ls=(0, (8, 5)), zorder=1)
        for d in (-1.5 * scene.W, 1.5 * scene.W):
            ax.axhline(d, color="#7A818A", lw=1.5)
        ax.set_ylim(-1.7 * scene.W, 1.7 * scene.W)
        ax.set_yticks([scene.W, 0, -scene.W], ["Lane 1\nd=+W", "Lane 2\nd=0", "Lane 3\nd=-W"])
        ax.set_xlabel("s [m] — vehicle center")
        ax.spines[["top", "right"]].set_visible(False)

    annotations = []
    for ax in axes:
        road(ax)
        current = {}
        for name in colors:
            icon = DrawingArea(32, 14, 0, 0)
            icon.add_artist(FancyBboxPatch((0, 0), 32, 14, boxstyle="round,pad=0,rounding_size=3",
                                           facecolor=colors[name], edgecolor="white", linewidth=1))
            icon.add_artist(Rectangle((21, 2), 4, 10, facecolor="white", alpha=.7, edgecolor="none"))
            box = AnnotationBbox(icon, (0, 0), frameon=False, annotation_clip=True, zorder=5)
            ax.add_artist(box)
            text = ax.annotate("", (0, 0), xytext=(0, -25 if name == "accident" else 15), textcoords="offset points",
                               ha="center", color=colors[name], fontsize=9, annotation_clip=True)
            current[name] = (box, text)
        annotations.append(current)
    axes[0].set_xlim(global_min, global_max)
    axes[0].set_title("Overview: V1 starts at 0; V2 at -D_2; accident at D_acc", fontsize=10)
    axes[1].set_title("Moving view around V1", fontsize=10)
    ahead = axes[1].text(.98, 1.03, "", transform=axes[1].transAxes, ha="right", fontsize=10,
                         color=colors["accident"])
    fig.text(.13, .02,
             f"v1={scene.v1:g} m/s | v2={scene.v2:g} m/s | D_acc={scene.D_acc:g} m | "
             f"D_2={scene.D_2:g} m | D_turn={scene.D_turn:g} m (beyond view). Vehicle icons not to scale.",
             fontsize=9)

    def update(index):
        time = index * scene.dt_sim
        state = trajectory[index]
        v2 = bank.agents[0, 0, index].cpu().numpy()
        positions = {"V1": (state[0], state[1]), "V2": (v2[0], v2[1]),
                     "accident": (scene.D_acc, 0)}
        labels = {"V1": f"V1  {state[3]:g} m/s", "V2": f"V2  {scene.v2:g} m/s", "accident": "Accident (stopped)"}
        for view in annotations:
            for name, (box, text) in view.items():
                box.xy = positions[name]
                box.xybox = positions[name]
                text.xy = positions[name]
                text.set_text(labels[name])
        axes[1].set_xlim(state[0] - 35, state[0] + 75)  # PROVISIONAL: display window only
        gap = scene.D_acc - state[0] - scene.L_veh
        ahead.set_text(f"Accident bumper gap: {gap:.2f} m")
        status = " — COLLISION" if metrics["collision"] and index == len(trajectory) - 1 else ""
        clock.set_text(f"t={time:.2f} s | zero acceleration and curvature{status}")

    update(0)
    fig.savefig(out / "initial_scene.png", dpi=140)
    update(len(trajectory) - 1)
    fig.savefig(out / "final_scene.png", dpi=140)
    if gif:
        fps = 10  # PROVISIONAL: visual playback rate, independent of physics dt_sim
        stride = max(1, round(1 / (fps * scene.dt_sim)))
        indices = list(range(0, len(trajectory), stride))
        if indices[-1] != len(trajectory) - 1:
            indices.append(len(trajectory) - 1)
        frames = []
        for index in indices:
            update(index)
            fig.canvas.draw()
            frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
        frames.extend([frames[-1]] * fps)
        palette = frames[0].quantize(colors=128)
        frames = [frame.quantize(palette=palette) for frame in frames]
        frames[0].save(out / "episode.gif", save_all=True, append_images=frames[1:],
                       duration=round(1000 / fps), loop=0, disposal=2, optimize=True)
    plt.close(fig)

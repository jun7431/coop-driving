"""Standalone comparisons of fixed references and actual closed-loop motion."""
from pathlib import Path


def render_tracking(scene, rollout, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyBboxPatch
    from matplotlib.ticker import MaxNLocator, ScalarFormatter

    actual = rollout.arrays["vehicles"]
    reference = rollout.arrays["reference_states"]
    time = rollout.arrays["time"]
    colors = ("#7158DB", "#168C9F")
    ink, muted, border = "#182534", "#65778A", "#DCE3EB"
    reference_color = "#8898AA"

    def canvas(title, subtitle, height):
        fig = plt.figure(figsize=(12.8, height), facecolor="#F3F5F8")
        fig.text(.045, .965, "COOPMERGE  /  DEMO ANALYSIS", fontsize=9,
                 color=muted, weight="bold", va="top")
        fig.text(.045, .925, title, fontsize=23, color=ink, weight="bold", va="top")
        fig.text(.045, .878, subtitle, fontsize=10, color=muted, va="top")
        return fig

    def panel(fig, bounds, title, subtitle, color=ink):
        x, y, width, height = bounds
        card = FancyBboxPatch((x - .045, y - .055), width + .065, height + .12,
                             transform=fig.transFigure, clip_on=False,
                             boxstyle="round,pad=0.008,rounding_size=0.012",
                             facecolor="white", edgecolor=border, linewidth=.7, zorder=-1)
        fig.add_artist(card)
        ax = fig.add_axes(bounds, facecolor="white")
        fig.text(x, y + height + .042, title, fontsize=12,
                 color=color, weight="bold", va="bottom")
        fig.text(x, y + height + .018, subtitle, fontsize=8.5,
                 color=muted, va="bottom")
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color(border)
        ax.tick_params(colors=muted, labelsize=9, length=0, pad=7)
        ax.grid(axis="y", color=border, linewidth=.7, alpha=.65)
        ax.set_axisbelow(True)
        ax.xaxis.set_major_locator(MaxNLocator(nbins=6))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
        ax.yaxis.set_major_formatter(ScalarFormatter(useOffset=False))
        ax.xaxis.set_major_formatter(ScalarFormatter(useOffset=False))
        ax.margins(x=.035)
        return ax

    def legend(ax, columns=2):
        ax.legend(loc="best", ncol=columns, frameon=True, facecolor="white",
                  edgecolor="none", framealpha=.92, fontsize=8,
                  handlelength=2.6, columnspacing=1.5, labelcolor=muted)

    def compare(ax, x_ref, y_ref, x_actual, y_actual, color):
        ax.plot(x_ref, y_ref, color=reference_color, lw=3.2,
                ls=(0, (4, 3)), label="Reference", alpha=.8)
        ax.plot(x_actual, y_actual, color=color, lw=1.6, label="Actual")
        ax.plot(x_actual[0], y_actual[0], "o", ms=5, color=color,
                markerfacecolor="white", markeredgewidth=1.2, zorder=4)
        ax.plot(x_actual[-1], y_actual[-1], "o", ms=5, color=color, zorder=4)
        legend(ax)

    style = {"font.family": "DejaVu Sans", "axes.labelsize": 9,
             "axes.labelcolor": muted, "axes.labelpad": 9,
             "text.color": ink, "savefig.facecolor": "auto"}
    with plt.rc_context(style):
        fig = canvas("Trajectory tracking",
                     f"{'Active rolling references' if 'active_plan_index' in rollout.arrays else 'Fixed references'} and measured motion  /  {time[-1]:.2f} s recorded"
                     "  /  Open marker: start · filled marker: finish", 8.8)
        for i, name in enumerate(("V1", "V2")):
            left = .09 + i * .48
            ax = panel(fig, [left, .525, .37, .23], f"{name}  /  Center path",
                       "Lateral scale expanded to show tracking detail", colors[i])
            compare(ax, reference[:, i, 0], reference[:, i, 1],
                    actual[:, i, 0], actual[:, i, 1], colors[i])
            ax.set(xlabel="Longitudinal position s [m]", ylabel="Lateral position d [m]")
            low = min(actual[:, i, 1].min(), reference[:, i, 1].min())
            high = max(actual[:, i, 1].max(), reference[:, i, 1].max())
            ax.set_ylim(low - scene.W / 5, high + scene.W / 5)
            s_low = min(actual[:, i, 0].min(), reference[:, i, 0].min())
            s_high = max(actual[:, i, 0].max(), reference[:, i, 0].max())
            if s_high - s_low < 10:
                ax.set_xlim((s_low + s_high) / 2 - 5, (s_low + s_high) / 2 + 5)

            ax = panel(fig, [left, .125, .37, .23], f"{name}  /  Speed",
                       "Target profile and actual vehicle speed", colors[i])
            compare(ax, time, reference[:, i, 3], time, actual[:, i, 3], colors[i])
            ax.set(xlabel="Simulation time [s]", ylabel="Speed [m/s]")
            low = min(actual[:, i, 3].min(), reference[:, i, 3].min())
            high = max(actual[:, i, 3].max(), reference[:, i, 3].max())
            pad = max(.5, (high - low) * .15)
            ax.set_ylim(low - pad, high + pad)
        fig.text(.045, .025, "Paths use vehicle-center coordinates. Reference and actual curves may overlap.",
                 fontsize=8.5, color=muted)
        fig.savefig(out / "tracking.png", dpi=150)
        plt.close(fig)

        fig = canvas("Tracking diagnostics",
                     "Measured errors and applied acceleration  /  V1 purple · V2 teal", 10)
        axes = [
            panel(fig, [.09, .655, .85, .12], "01  /  Path error",
                  "Shortest distance from the vehicle center to its reference path"),
            panel(fig, [.09, .385, .85, .12], "02  /  Speed error",
                  "Actual speed minus the reference speed at the same simulation time"),
            panel(fig, [.09, .115, .85, .12], "03  /  Longitudinal acceleration",
                  "Reference profile and effective acceleration after model limits"),
        ]
        for i, name in enumerate(("V1", "V2")):
            axes[0].plot(time, rollout.arrays["path_error"][:, i], color=colors[i], lw=1.8, label=name)
            axes[1].plot(time, rollout.arrays["speed_error"][:, i], color=colors[i], lw=1.8, label=name)
            axes[2].plot(time, rollout.arrays["reference_acceleration"][:, i],
                         color=colors[i], ls=(0, (4, 3)), lw=3.2, alpha=.45, label=f"{name} reference")
            axes[2].plot(rollout.arrays["input_time"], rollout.arrays["effective_acceleration"][:, i],
                         color=colors[i], lw=1.5, label=f"{name} actual")
        for ax in axes:
            ax.set_xlim(float(time[0]), max(float(time[-1]), float(time[0]) + scene.dt_sim))
            ax.axhline(0, color=border, lw=1, zorder=0)
            ax.set_xlabel("Simulation time [s]")
            legend(ax, columns=4 if ax is axes[2] else 2)
        axes[0].set_ylabel("Distance [m]")
        axes[1].set_ylabel("Speed error [m/s]")
        axes[2].set_ylabel("Acceleration [m/s²]")
        fig.text(.045, .025, "Acceleration is measured over each input interval; errors are measured at state timestamps.",
                 fontsize=8.5, color=muted)
        fig.savefig(out / "tracking_errors.png", dpi=150)
        plt.close(fig)

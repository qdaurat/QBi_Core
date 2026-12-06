"""The three PNGs of the report. One axis per chart, always."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

INK, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
REFERENCE = "#b9b8b1"           # the prediction: neutral, so "measured" stands out
MEASURED = "#2a78d6"
COLORS = {"yolo": "#2a78d6", "camera": "#eb6834", "stream": "#1baf7a",
          "map": "#eda100", "lidar": "#e87ba4", "control": "#008300",
          "system": "#b9b8b1"}
NAMES = {"yolo": "YOLO", "camera": "Camera", "stream": "Web stream",
         "map": "Lidar map", "lidar": "Lidar driver", "control": "50 Hz gait",
         "system": "OS + kernel"}


def _style(ax):
    ax.set_facecolor(SURFACE)
    ax.tick_params(colors=MUTED, labelsize=9, length=0)
    for side, spine in ax.spines.items():
        spine.set_visible(side in ("left", "bottom"))
        spine.set_color(GRID)


def predicted_vs_measured(rows, png):
    """rows: [(label, predicted, measured)], largest first."""
    fig, ax = plt.subplots(figsize=(9.5, 5.2), facecolor=SURFACE, layout="constrained")
    y = range(len(rows))
    ax.barh([i - 0.19 for i in y], [r[1] for r in rows], 0.34, color=REFERENCE,
            label="Predicted before measuring")
    ax.barh([i + 0.19 for i in y], [r[2] for r in rows], 0.34, color=MEASURED,
            label="Measured (mean of 4 runs)")
    for i, (_, pred, meas) in enumerate(rows):
        ax.text(pred + 1.5, i - 0.19, f"{pred:.1f}", va="center", color=MUTED, fontsize=8.5)
        ax.text(meas + 1.5, i + 0.19, f"{meas:.1f}", va="center", color=INK, fontsize=8.5)
    ax.set_yticks(list(y), [r[0] for r in rows], color=INK)
    ax.invert_yaxis()
    ax.set_xlabel("% of one core (the whole Pi 5 = 400%)", color=MUTED, fontsize=9)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.set_title("Predicted vs measured, by component", loc="left", color=INK, fontsize=13)
    ax.legend(frameon=False, fontsize=9, labelcolor=MUTED, loc="lower right")
    _style(ax)
    fig.savefig(png, dpi=130, facecolor=SURFACE)
    plt.close(fig)


def ladder(steps, png):
    """steps: [(label, {component: pct})], in build-up order."""
    fig, ax = plt.subplots(figsize=(10.5, 5.4), facecolor=SURFACE, layout="constrained")
    for i, (_, parts) in enumerate(steps):
        left = 0.0
        for key in COLORS:
            width = parts.get(key, 0.0)
            ax.barh(i, width, 0.62, left=left, color=COLORS[key], edgecolor=SURFACE,
                    linewidth=1.2, label=NAMES[key] if i == 0 else None)
            left += width
        ax.text(left + 3, i, f"{left:.0f}%  ({left / 4:.0f}% of Pi)", va="center",
                color=INK, fontsize=9)
    ax.set_yticks(range(len(steps)), [s[0] for s in steps], color=INK)
    ax.invert_yaxis()
    ax.set_xlim(0, 400)
    ax.set_xlabel("% of one core (the whole Pi 5 = 400%)", color=MUTED, fontsize=9)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.set_title("What each part adds", loc="left", color=INK, fontsize=13)
    handles = [plt.Rectangle((0, 0), 1, 1, color=COLORS[k]) for k in COLORS]
    ax.legend(handles, [NAMES[k] for k in COLORS], frameon=False, fontsize=8.5,
              labelcolor=MUTED, ncol=7, loc="upper center",
              bbox_to_anchor=(0.42, -0.1), columnspacing=1.1, handlelength=1.1)
    _style(ax)
    fig.savefig(png, dpi=130, facecolor=SURFACE)
    plt.close(fig)


def knobs(panels, png):
    """panels: [(title, y label, [(x label, value, note)])]."""
    fig, axes = plt.subplots(2, 3, figsize=(13, 7.2), facecolor=SURFACE,
                             layout="constrained")
    for ax, (title, ylabel, bars) in zip(axes.flat, panels):
        x = range(len(bars))
        ax.bar(x, [b[1] for b in bars], 0.62, color=MEASURED)
        top = max(b[1] for b in bars)
        for i, (_, value, note) in enumerate(bars):
            ax.text(i, value + top * 0.02, note, ha="center", va="bottom",
                    color=INK, fontsize=8.5)
        ax.set_xticks(list(x), [b[0] for b in bars], color=INK, fontsize=8)
        ax.set_ylim(0, top * 1.17)
        ax.set_ylabel(ylabel, color=MUTED, fontsize=8.5)
        ax.set_title(title, loc="left", color=INK, fontsize=10.5)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        _style(ax)
    fig.savefig(png, dpi=125, facecolor=SURFACE)
    plt.close(fig)

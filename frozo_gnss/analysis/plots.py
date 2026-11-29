"""Comparison plots: baseline against fallback, with the denial event marked.

Design choices here are deliberate, because these figures are the deliverable an
engineer at a drone or defence company will actually scrutinise:

  - the GNSS-denial instant is marked on every time axis, so the reader can see
    what is cause and what is consequence
  - error is plotted on a log scale where it spans orders of magnitude, since a
    linear axis hides the first few seconds of divergence entirely
  - the ground track shows truth and estimate together, which is how a
    confidently-wrong filter gives itself away
  - thresholds are drawn as reference lines rather than described in a caption
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # headless: no display on a build machine
import matplotlib.pyplot as plt
import numpy as np

from .ulog_error import ErrorSeries

# A restrained, colour-blind-safe pair. Baseline reads as the warning case.
COLOR_BASELINE = "#d1495b"
COLOR_FALLBACK = "#0f7173"
COLOR_TRUTH = "#2b2d42"
COLOR_DENIAL = "#e0a106"
THRESHOLDS_M = (5.0, 10.0, 25.0)

plt.rcParams.update({
    "figure.dpi": 130,
    "savefig.dpi": 130,
    "font.size": 9,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "grid.linewidth": 0.6,
    "legend.frameon": False,
})


@dataclass(frozen=True)
class RunPlotData:
    """One run's series plus the denial time on the same time base."""

    label: str
    series: ErrorSeries
    denial_t_s: float | None
    color: str


def _mark_denial(ax, t: float | None, *, label: bool = False) -> None:
    if t is None:
        return
    ax.axvline(t, color=COLOR_DENIAL, lw=1.4, ls="--", zorder=1,
               label="GNSS denied" if label else None)


def plot_error_comparison(runs: list[RunPlotData], out_path: str | Path) -> Path:
    """Horizontal and vertical estimation error over time, both runs overlaid."""
    fig, (ax_h, ax_v) = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True)

    for i, run in enumerate(runs):
        s = run.series
        ax_h.plot(s.t_s, s.horiz_error_m, color=run.color, lw=1.5, label=run.label)
        ax_v.plot(s.t_s, s.vert_error_m, color=run.color, lw=1.5, label=run.label)
        _mark_denial(ax_h, run.denial_t_s, label=(i == 0))
        _mark_denial(ax_v, run.denial_t_s)

    for thr in THRESHOLDS_M:
        ax_h.axhline(thr, color="#9aa0a6", lw=0.7, ls=":", zorder=0)
        # Right-aligned: the legend lives top-left and the labels collided with it.
        ax_h.annotate(f"{thr:g} m", (0.997, thr), xycoords=("axes fraction", "data"),
                      fontsize=7, color="#6b7076", va="bottom", ha="right")

    ax_h.set_ylabel("horizontal error (m)")
    ax_h.set_title("Position estimation error vs ground truth", loc="left", fontsize=11, pad=8)
    ax_h.set_yscale("log")
    # Clamp the floor: pre-takeoff error is ~1e-6 m and an unclamped log axis spends
    # most of its height on numbers nobody cares about.
    peak = max(float(np.nanmax(r.series.horiz_error_m)) for r in runs)
    ax_h.set_ylim(1e-2, peak * 3.0)
    ax_h.legend(loc="upper left", ncol=3)

    ax_v.set_ylabel("vertical error (m)")
    ax_v.set_xlabel("time since log start (s)")
    ax_v.legend(loc="upper left")

    fig.tight_layout()
    out_path = Path(out_path)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_ground_tracks(runs: list[RunPlotData], out_path: str | Path) -> Path:
    """Truth vs estimated ground track, one panel per run.

    Plotted on a shared, equal-aspect extent so the two runs are visually
    comparable rather than each auto-scaled to its own divergence.
    """
    fig, axes = plt.subplots(1, len(runs), figsize=(5.2 * len(runs), 5.0), squeeze=False)

    all_e = np.concatenate([np.concatenate([r.series.est_e, r.series.truth_e]) for r in runs])
    all_n = np.concatenate([np.concatenate([r.series.est_n, r.series.truth_n]) for r in runs])
    pad = 5.0
    lim = (min(all_e.min(), all_n.min()) - pad, max(all_e.max(), all_n.max()) + pad)

    for ax, run in zip(axes[0], runs):
        s = run.series
        ax.plot(s.truth_e, s.truth_n, color=COLOR_TRUTH, lw=2.0, label="truth", zorder=3)
        ax.plot(s.est_e, s.est_n, color=run.color, lw=1.3, ls="--", label="EKF2 estimate", zorder=4)

        if run.denial_t_s is not None:
            k = int(np.argmin(np.abs(s.t_s - run.denial_t_s)))
            ax.scatter([s.truth_e[k]], [s.truth_n[k]], s=55, color=COLOR_DENIAL,
                       zorder=5, label="GNSS denied", edgecolor="white", linewidth=1.0)

        ax.set_title(run.label, loc="left", fontsize=11)
        ax.set_xlabel("east (m)")
        ax.set_ylabel("north (m)")
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(*lim)
        ax.set_ylim(*lim)
        ax.legend(loc="upper left", fontsize=8)

    fig.suptitle("Ground track: where the aircraft was, and where it thought it was",
                 x=0.01, ha="left", fontsize=12)
    fig.tight_layout()
    out_path = Path(out_path)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    return out_path

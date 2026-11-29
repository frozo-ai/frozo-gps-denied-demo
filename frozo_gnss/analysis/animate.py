"""Animated side-by-side comparison, rendered to mp4.

Headless SITL has no window to screen-record, and a terminal capture would show
scrolling text rather than the result. This instead animates the measured logs:
the two ground tracks build up in step with the error curve, and the GNSS-denial
instant lands visibly on both. Every frame is drawn from the .ulg, so the video
is a view of the data rather than a dramatisation of it.

Requires ffmpeg on PATH (matplotlib's FFMpegWriter).
"""
from __future__ import annotations

import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter

from .plots import COLOR_DENIAL, COLOR_TRUTH, RunPlotData

FPS = 20
TARGET_SECONDS = 24.0


def render_comparison(runs: list[RunPlotData], out_path: str | Path, *,
                      fps: int = FPS, target_seconds: float = TARGET_SECONDS,
                      layout: str = "row") -> Path:
    """Render the comparison.

    layout "row" puts every panel on one line, which suits a wide screen but gives
    a ~3.2:1 frame that is illegible when embedded at half the width of a web page.
    layout "stacked" puts the ground tracks on the top row and the error chart
    across the bottom, giving roughly 6:5, which stays readable in a page column.
    """
    if shutil.which("ffmpeg") is None:
        raise RuntimeError("ffmpeg not found on PATH - needed to encode the comparison video")
    if not runs:
        raise ValueError("no runs to animate")

    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    # One shared, uniform time base so both runs advance together on screen.
    t_end = min(float(r.series.t_s[-1]) for r in runs)
    n_frames = int(fps * target_seconds)
    t_frames = np.linspace(0.0, t_end, n_frames)

    n = len(runs)
    if layout == "stacked":
        fig = plt.figure(figsize=(5.6 * n, 9.4))
        gs = fig.add_gridspec(2, n, height_ratios=[1.32, 1.0], hspace=0.30, wspace=0.26)
        track_axes = [fig.add_subplot(gs[0, i]) for i in range(n)]
        ax_err = fig.add_subplot(gs[1, :])
    else:
        fig = plt.figure(figsize=(6.0 * n + 5.2, 5.4))
        gs = fig.add_gridspec(1, n + 1, width_ratios=[1.0] * n + [1.1], wspace=0.28)
        track_axes = [fig.add_subplot(gs[0, i]) for i in range(n)]
        ax_err = fig.add_subplot(gs[0, n])

    all_e = np.concatenate([np.concatenate([r.series.est_e, r.series.truth_e]) for r in runs])
    all_n = np.concatenate([np.concatenate([r.series.est_n, r.series.truth_n]) for r in runs])
    pad = 6.0
    lim = (min(all_e.min(), all_n.min()) - pad, max(all_e.max(), all_n.max()) + pad)

    truth_lines, est_lines, heads, denial_marks = [], [], [], []
    for ax, run in zip(track_axes, runs):
        ax.set_title(run.label, loc="left", fontsize=12, color=run.color, fontweight="bold")
        ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)")
        ax.set_xlim(*lim); ax.set_ylim(*lim)
        ax.set_aspect("equal", adjustable="box")
        tl, = ax.plot([], [], color=COLOR_TRUTH, lw=2.2, label="truth", zorder=3)
        el, = ax.plot([], [], color=run.color, lw=1.4, ls="--", label="EKF2 estimate", zorder=4)
        hd = ax.scatter([], [], s=50, color=run.color, zorder=6, edgecolor="white", linewidth=1.0)
        dm = ax.scatter([], [], s=70, color=COLOR_DENIAL, marker="X", zorder=5,
                        edgecolor="white", linewidth=1.0, label="GNSS denied")
        ax.legend(loc="upper left", fontsize=8)
        truth_lines.append(tl); est_lines.append(el); heads.append(hd); denial_marks.append(dm)

    ax_err.set_title("horizontal estimation error", loc="left", fontsize=12, pad=8)
    ax_err.set_xlabel("time (s)"); ax_err.set_ylabel("error (m)")
    ax_err.set_xlim(0, t_end)
    peak = max(float(np.nanmax(r.series.horiz_error_m)) for r in runs)
    ax_err.set_ylim(0.0, max(2.0, peak * 1.12))
    err_lines = [ax_err.plot([], [], color=r.color, lw=1.8, label=r.label)[0] for r in runs]
    for r in runs:
        if r.denial_t_s is not None:
            ax_err.axvline(r.denial_t_s, color=COLOR_DENIAL, lw=1.4, ls="--")
    ax_err.legend(loc="upper left", fontsize=9)

    banner = fig.text(0.5, 0.965, "", ha="center", fontsize=14, fontweight="bold",
                      color=COLOR_DENIAL)
    clock = fig.text(0.012, 0.965, "", ha="left", fontsize=10, color="#555555")

    writer = FFMpegWriter(fps=fps, bitrate=2600, metadata={"title": "GNSS-denied navigation"})
    with writer.saving(fig, str(out_path), dpi=120):
        for tf in t_frames:
            denied_any = False
            for i, run in enumerate(runs):
                s = run.series
                k = int(np.searchsorted(s.t_s, tf))
                k = max(1, min(k, s.t_s.size))
                truth_lines[i].set_data(s.truth_e[:k], s.truth_n[:k])
                est_lines[i].set_data(s.est_e[:k], s.est_n[:k])
                heads[i].set_offsets([[s.truth_e[k - 1], s.truth_n[k - 1]]])
                err_lines[i].set_data(s.t_s[:k], s.horiz_error_m[:k])

                if run.denial_t_s is not None and tf >= run.denial_t_s:
                    j = int(np.argmin(np.abs(s.t_s - run.denial_t_s)))
                    denial_marks[i].set_offsets([[s.truth_e[j], s.truth_n[j]]])
                    denied_any = True

            banner.set_text("GNSS DENIED" if denied_any else "")
            clock.set_text(f"t = {tf:5.1f} s")
            writer.grab_frame()

    plt.close(fig)
    return out_path

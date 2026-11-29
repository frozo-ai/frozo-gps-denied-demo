"""CLI: render the side-by-side comparison video from completed runs.

    python -m frozo_gnss.analysis.make_video --out media/comparison.mp4
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .animate import render_comparison
from .plots import COLOR_BASELINE, COLOR_FALLBACK, RunPlotData
from .report import _denial_time_in_log
from .ulog_error import load_error_series

COLORS = {"baseline": COLOR_BASELINE, "fallback": COLOR_FALLBACK, "fallback_flow": "#5f0f40"}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Render the GNSS-denial comparison video")
    ap.add_argument("--out", default="media/comparison.mp4")
    ap.add_argument("--seconds", type=float, default=24.0, help="target video duration")
    ap.add_argument("--layout", choices=("row", "stacked"), default="row",
                    help="stacked suits embedding in a page column")
    ap.add_argument("--runs", nargs="*", default=["baseline", "fallback"],
                    help="run names to include, in order")
    args = ap.parse_args(argv)

    runs: list[RunPlotData] = []
    for name in args.runs:
        meta_path = Path("logs") / f"{name}_meta.json"
        if not meta_path.exists():
            print(f"skipping {name}: {meta_path} missing", file=sys.stderr)
            continue
        meta = json.loads(meta_path.read_text())
        ulog = meta.get("ulog")
        if not ulog or not Path(ulog).exists():
            print(f"skipping {name}: ulog missing", file=sys.stderr)
            continue
        series = load_error_series(ulog)
        runs.append(RunPlotData(
            label=name, series=series,
            denial_t_s=_denial_time_in_log(series, meta, ulog_path=ulog),
            color=COLORS.get(name, "#444444"),
        ))

    if not runs:
        print("no usable runs - run scripts/run_experiments.sh first", file=sys.stderr)
        return 1

    out = render_comparison(runs, args.out, target_seconds=args.seconds, layout=args.layout)
    size_mb = out.stat().st_size / 1e6
    print(f"wrote {out} ({size_mb:.1f} MB, {len(runs)} runs, ~{args.seconds:.0f}s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

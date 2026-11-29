"""Export a compact error-vs-time series for the web landing page.

The full logs are ~9000 samples per run, which is far more than a chart needs and
far more than is reasonable to ship to a browser. This downsamples to a fixed
number of points on a shared time base and writes a single small JSON file.

    python -m frozo_gnss.analysis.export_web --out web/error_series.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .report import _denial_time_in_log
from .ulog_error import load_error_series

RUNS = ("baseline", "fallback")
POINTS = 220


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Export a compact series for the web page")
    ap.add_argument("--out", default="web/error_series.json")
    ap.add_argument("--points", type=int, default=POINTS)
    args = ap.parse_args(argv)

    series, denial = {}, {}
    for name in RUNS:
        meta_path = Path("logs") / f"{name}_meta.json"
        meta = json.loads(meta_path.read_text())
        ulog = Path(meta["ulog"])
        s = load_error_series(ulog)
        series[name] = s
        denial[name] = _denial_time_in_log(s, meta, ulog_path=ulog)

    # Span the LONGER run. Each series is emitted as null past its own end rather
    # than truncating everything to the shortest: the baseline log stops at 51s
    # because that flight stopped early, and that is part of the result, not an
    # artefact to hide. Truncating would also have shown the fallback at 1.96m
    # instead of its actual 1.19m final error.
    t_end = max(float(s.t_s[-1]) for s in series.values())
    grid = np.linspace(0.0, t_end, args.points)

    rows = []
    for t in grid:
        row = {"t": round(float(t), 2)}
        for name, s in series.items():
            row[name] = (round(float(np.interp(t, s.t_s, s.horiz_error_m)), 3)
                         if t <= float(s.t_s[-1]) else None)
        rows.append(row)

    payload = {
        "run_ends_s": {name: round(float(s.t_s[-1]), 2) for name, s in series.items()},
        "denial_t_s": round(float(np.mean([d for d in denial.values() if d])), 2),
        "t_end_s": round(float(t_end), 2),
        "units": "metres, horizontal position error against simulator ground truth",
        "series": rows,
        "summary": json.loads((Path("plots") / "results.json").read_text()),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, separators=(",", ":")))
    print(f"wrote {out} ({out.stat().st_size/1024:.1f} KB, {len(rows)} points, "
          f"denial at {payload['denial_t_s']}s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

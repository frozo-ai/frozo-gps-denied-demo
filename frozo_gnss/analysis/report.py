"""Build the comparison plots and a results table from completed runs.

Reads each run's *_meta.json (for the denial timestamp and configuration) and the
.ulg it references (for estimate and ground truth), then writes plots/ and a
machine-readable results.json next to them.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from .plots import COLOR_BASELINE, COLOR_FALLBACK, RunPlotData, plot_error_comparison, plot_ground_tracks
from .ulog_error import load_error_series

COLORS = {"baseline": COLOR_BASELINE, "fallback": COLOR_FALLBACK, "fallback_flow": "#5f0f40"}
THRESHOLDS_M = (5.0, 10.0, 25.0)


def _denial_time_in_log(series, meta: dict, ulog_path=None) -> float | None:
    """Locate the GNSS-denial instant on the LOG's own time base.

    Measured from the data rather than inferred from clocks. In the sensor_off and
    spoof modes the simulated receiver is stopped, so the last sample on
    vehicle_gps_position IS the moment of denial, to within one GPS update.

    An earlier version aligned the end of the telemetry CSV with the end of the log
    and worked backwards. That silently failed on the baseline run, whose log is
    shorter than its telemetry record because the aircraft stopped logging early,
    and reported denial at t=0.0. Reading it out of the log removes the guesswork.
    """
    if meta.get("t_denied_s") is None:
        return None

    if ulog_path is not None:
        try:
            from pyulog import ULog
            import numpy as np
            u = ULog(str(ulog_path), message_name_filter_list=[
                "vehicle_gps_position", "vehicle_local_position"])
            gps = next((d for d in u.data_list if d.name == "vehicle_gps_position"), None)
            est = next((d for d in u.data_list if d.name == "vehicle_local_position"), None)
            if gps is not None and est is not None:
                t_gps = np.asarray(gps.data["timestamp"], dtype=float)
                t_est = np.asarray(est.data["timestamp"], dtype=float)
                if t_gps.size > 2 and t_est.size:
                    # series.t_s is measured from the first estimate sample inside
                    # the estimate/truth overlap, so rebase onto that same origin.
                    t0 = t_est[-1] - (series.t_s[-1] * 1e6)

                    # Denial shows up as a long GAP in the GPS stream, not as the
                    # last sample: run_demo restarts the receiver when the run ends
                    # so the vehicle is left in a sane state, which puts fresh GPS
                    # samples at the end of the log. Taking the last sample reported
                    # the fallback run's denial at 71.4s instead of 19.5s. The start
                    # of the largest gap is the moment the receiver went silent.
                    MIN_OUTAGE_US = 3e6  # a real outage, not a dropped update
                    gaps = np.diff(t_gps)
                    k = int(np.argmax(gaps)) if gaps.size else -1

                    candidate = None
                    if k >= 0 and gaps[k] > MIN_OUTAGE_US:
                        # GPS came back before the log closed: gap start is denial.
                        candidate = t_gps[k]
                    elif (t_est[-1] - t_gps[-1]) > MIN_OUTAGE_US:
                        # GPS never came back: the stream simply ends at denial.
                        # This is the baseline shape, where the aircraft stopped
                        # logging before the receiver was restored.
                        candidate = t_gps[-1]

                    if candidate is not None:
                        denial = (candidate - t0) / 1e6
                        if 0.0 < denial < float(series.t_s[-1]):
                            return float(denial)
        except Exception:
            pass  # fall through to the clock-based estimate

    # Fallback: align the end of both records and work backwards.
    csv_path = Path("logs") / f"{meta['run']}_telemetry.csv"
    if not csv_path.exists():
        return None
    import csv as _csv
    with csv_path.open() as fh:
        rows = list(_csv.DictReader(fh))
    if not rows:
        return None
    telemetry_span = float(rows[-1]["t_s"])
    if telemetry_span <= 0:
        return None
    log_span = float(series.t_s[-1])
    est = log_span - (telemetry_span - float(meta["t_denied_s"]))
    return est if est > 0 else None


def main(argv: list[str] | None = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="Build comparison plots and results table")
    ap.add_argument("--plot-runs", nargs="*", default=["baseline", "fallback"],
                    help="runs to draw in the headline figures; results.json always "
                         "includes every run found")
    args = ap.parse_args(argv)

    logs = Path("logs")
    plots = Path("plots")
    plots.mkdir(exist_ok=True)

    metas = sorted(logs.glob("*_meta.json"))
    if not metas:
        print("no runs found in logs/ - run scripts/run_experiments.sh first", file=sys.stderr)
        return 1

    runs: list[RunPlotData] = []
    results: dict[str, dict] = {}

    for meta_path in metas:
        meta = json.loads(meta_path.read_text())
        name = meta["run"]
        ulog = meta.get("ulog")
        if not ulog or not Path(ulog).exists():
            print(f"skipping {name}: ulog missing ({ulog})", file=sys.stderr)
            continue
        try:
            series = load_error_series(ulog)
        except (ValueError, FileNotFoundError) as exc:
            print(f"skipping {name}: {exc}", file=sys.stderr)
            continue

        t_den = _denial_time_in_log(series, meta, ulog_path=ulog)
        runs.append(RunPlotData(label=name, series=series, denial_t_s=t_den,
                                color=COLORS.get(name, "#444444")))

        after = t_den or 0.0
        entry = {
            "denial_mode": meta.get("denial_mode"),
            "fallback_enabled": meta.get("fallback_enabled"),
            "flow_injected": meta.get("flow_injected"),
            "denial_t_s_in_log": None if t_den is None else round(t_den, 2),
            "while_denied": series.summary(after_s=after),
            "whole_flight": series.summary(),
            "time_to_exceed_s": {
                f"{thr:g}m": series.time_to_exceed(thr, after_s=after) for thr in THRESHOLDS_M
            },
        }
        results[name] = entry

    if not runs:
        print("no usable runs", file=sys.stderr)
        return 1

    # results.json carries every run; the headline figures stay to the two-way
    # comparison so a secondary experiment does not blur the main message.
    plotted = [r for r in runs if r.label in args.plot_runs] or runs
    runs = plotted
    runs.sort(key=lambda r: r.label != "baseline")  # baseline first
    p1 = plot_error_comparison(runs, plots / "error_vs_time.png")
    p2 = plot_ground_tracks(runs, plots / "ground_tracks.png")
    (plots / "results.json").write_text(json.dumps(results, indent=2))

    print(f"\nwrote {p1}\nwrote {p2}\nwrote {plots/'results.json'}\n")
    hdr = f"{'run':16s} {'denied@':>8s} {'mean':>8s} {'p95':>8s} {'max':>8s} {'final':>8s}"
    print(hdr); print("-" * len(hdr))
    for name, e in results.items():
        w = e["while_denied"]
        if not w.get("samples"):
            continue
        print(f"{name:16s} {str(e['denial_t_s_in_log']):>8s} "
              f"{w['horiz_mean_m']:8.2f} {w['horiz_p95_m']:8.2f} "
              f"{w['horiz_max_m']:8.2f} {w['horiz_final_m']:8.2f}")
    print("\n(horizontal estimation error in metres, while GNSS denied)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Position error extracted from a PX4 .ulg, measured against simulator ground truth.

The two series come from the flight log itself rather than from anything this
project computed in flight:

  vehicle_local_position               EKF2's estimate
  vehicle_local_position_groundtruth   SIH's analytic true state (20 Hz in SITL,
                                       logged_topics.cpp:249)

Truth is interpolated onto the estimate's timestamps, so the error series is
sampled wherever EKF2 actually produced an estimate.

Two different errors matter and they are not the same thing:

  estimation error  |estimate - truth|   how wrong the filter is
  navigation error  |truth - commanded|  where the aircraft actually ended up

A filter can be confidently wrong, which keeps estimation error visible while
navigation error is what hurts operationally.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from pyulog import ULog

ESTIMATE_TOPIC = "vehicle_local_position"
TRUTH_TOPIC = "vehicle_local_position_groundtruth"


@dataclass(frozen=True)
class ErrorSeries:
    """Time-aligned estimate, truth and error, all in metres and seconds."""

    t_s: np.ndarray
    est_n: np.ndarray
    est_e: np.ndarray
    est_d: np.ndarray
    truth_n: np.ndarray
    truth_e: np.ndarray
    truth_d: np.ndarray

    @property
    def horiz_error_m(self) -> np.ndarray:
        return np.hypot(self.est_n - self.truth_n, self.est_e - self.truth_e)

    @property
    def vert_error_m(self) -> np.ndarray:
        return np.abs(self.est_d - self.truth_d)

    def time_to_exceed(self, threshold_m: float, after_s: float = 0.0) -> float | None:
        """First time after `after_s` at which horizontal error exceeds a threshold."""
        mask = self.t_s >= after_s
        err = self.horiz_error_m[mask]
        ts = self.t_s[mask]
        hit = np.nonzero(err > threshold_m)[0]
        return None if hit.size == 0 else float(ts[hit[0]])

    def summary(self, after_s: float = 0.0) -> dict:
        mask = self.t_s >= after_s
        h = self.horiz_error_m[mask]
        v = self.vert_error_m[mask]
        if h.size == 0:
            return {"samples": 0}
        return {
            "samples": int(h.size),
            "horiz_mean_m": float(np.mean(h)),
            "horiz_p95_m": float(np.percentile(h, 95)),
            "horiz_max_m": float(np.max(h)),
            "horiz_final_m": float(h[-1]),
            "vert_mean_m": float(np.mean(v)),
            "vert_max_m": float(np.max(v)),
        }


def _dataset(ulog: ULog, name: str):
    for d in ulog.data_list:
        if d.name == name:
            return d
    raise ValueError(
        f"topic {name!r} not present in log. Available: "
        f"{sorted({d.name for d in ulog.data_list})[:12]}..."
    )


def load_error_series(ulog_path: str | Path) -> ErrorSeries:
    """Load estimate and truth from a .ulg and align them on a common time base."""
    ulog_path = Path(ulog_path)
    if not ulog_path.exists():
        raise FileNotFoundError(f"ulog not found: {ulog_path}")

    ulog = ULog(str(ulog_path))
    est = _dataset(ulog, ESTIMATE_TOPIC)
    truth = _dataset(ulog, TRUTH_TOPIC)

    t_est = np.asarray(est.data["timestamp"], dtype=np.float64)
    t_truth = np.asarray(truth.data["timestamp"], dtype=np.float64)
    if t_est.size == 0 or t_truth.size == 0:
        raise ValueError(f"{ulog_path}: estimate or truth series is empty")

    # Work on the overlap only; extrapolating past either end would invent data.
    lo = max(t_est[0], t_truth[0])
    hi = min(t_est[-1], t_truth[-1])
    keep = (t_est >= lo) & (t_est <= hi)
    if not np.any(keep):
        raise ValueError(f"{ulog_path}: estimate and truth do not overlap in time")

    t = t_est[keep]
    t0 = t[0]

    def interp(field: str) -> np.ndarray:
        return np.interp(t, t_truth, np.asarray(truth.data[field], dtype=np.float64))

    return ErrorSeries(
        t_s=(t - t0) / 1e6,
        est_n=np.asarray(est.data["x"], dtype=np.float64)[keep],
        est_e=np.asarray(est.data["y"], dtype=np.float64)[keep],
        est_d=np.asarray(est.data["z"], dtype=np.float64)[keep],
        truth_n=interp("x"),
        truth_e=interp("y"),
        truth_d=interp("z"),
    )

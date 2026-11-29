"""Synthetic visual odometry, deliberately imperfect.

This is the honest core of the demo. A real VIO does not know ground truth: its
error grows with distance travelled because scale and heading errors integrate.
Feeding PX4 unmodified simulator truth would produce a meaningless result -
perfect position from nowhere - so every sample is corrupted by VioErrorModel
before it is sent.

What the demo therefore claims: this fallback architecture and EKF2
configuration bound position error GIVEN a VIO of the stated quality. It does
not claim a novel computer-vision algorithm. Replacing this module with a real
VIO feed is a drop-in change at the same MAVLink boundary.

PX4 contract (verified against v1.18.0 mavlink_receiver.cpp):
  VISION_POSITION_ESTIMATE -> vehicle_odometry, pose_frame = POSE_FRAME_NED
  position[0..2] = x, y, z in metres NED
  covariance[0], [6], [11] -> position variance for X, Y, Z
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..config import VioErrorModel
from ..link import Link
from ..truth import TruthSample


@dataclass
class SyntheticVio:
    """Stateful corrupted-odometry generator and VISION_POSITION_ESTIMATE sender."""

    link: Link
    model: VioErrorModel
    seed: int = 0

    _rng: np.random.Generator = field(init=False)
    _bias: np.ndarray = field(init=False)           # slow random-walk bias, NED metres
    _drift_dir: np.ndarray = field(init=False)      # fixed unit direction for scale/heading drift
    _path_len_m: float = field(default=0.0, init=False)
    _last_t: float | None = field(default=None, init=False)
    _last_report: np.ndarray | None = field(default=None, init=False)

    def __post_init__(self) -> None:
        # Seeded so a run is reproducible: the same seed gives the same error realisation.
        self._rng = np.random.default_rng(self.seed)
        self._bias = np.zeros(3)
        d = self._rng.normal(size=3)
        d[2] *= 0.2                                  # vertical drift is smaller in practice
        self._drift_dir = d / np.linalg.norm(d)

    @property
    def path_length_m(self) -> float:
        return self._path_len_m

    @property
    def last_report_ned(self) -> np.ndarray | None:
        return None if self._last_report is None else self._last_report.copy()

    def _advance(self, truth: TruthSample, now_s: float) -> float:
        dt = 0.0 if self._last_t is None else max(0.0, now_s - self._last_t)
        self._last_t = now_s
        self._path_len_m += truth.speed_mps * dt
        if dt > 0:
            # Random walk scales with sqrt(dt) so the bias statistics do not depend
            # on the loop rate.
            self._bias += self._rng.normal(scale=self.model.random_walk_sigma * math.sqrt(dt), size=3)
        return dt

    def corrupted_ned(self, truth: TruthSample, now_s: float) -> np.ndarray:
        """Return the VIO's believed NED position: truth plus the full error model."""
        self._advance(truth, now_s)

        truth_ned = np.array([truth.north_m, truth.east_m, truth.down_m])

        # Scale factor error on the integrated displacement.
        scaled = truth_ned * (1.0 + self.model.scale_error)

        # Constant heading misalignment rotates the whole track.
        psi = math.radians(self.model.yaw_error_deg)
        c, s = math.cos(psi), math.sin(psi)
        rotated = np.array([
            c * scaled[0] - s * scaled[1],
            s * scaled[0] + c * scaled[1],
            scaled[2],
        ])

        # Drift proportional to path length: the dominant VIO error term.
        drift = self._drift_dir * (self.model.drift_per_metre * self._path_len_m)

        noise = self._rng.normal(scale=self.model.white_noise_sigma, size=3)

        self._last_report = rotated + drift + self._bias + noise
        return self._last_report.copy()

    def expected_sigma_m(self) -> float:
        """Uncertainty we advertise to EKF2, consistent with the error actually injected.

        Reporting honest growing uncertainty matters: it lets EKF2 weight the source
        correctly instead of over-trusting it.
        """
        drift = self.model.drift_per_metre * self._path_len_m
        return math.sqrt(self.model.white_noise_sigma**2 + drift**2) + 0.05

    def send(self, truth: TruthSample, now_s: float) -> np.ndarray:
        """Generate one corrupted sample and push it to PX4."""
        pos = self.corrupted_ned(truth, now_s)
        sigma = self.expected_sigma_m()
        var = sigma * sigma

        # Upper-right triangle of the 6x6 pose covariance, row-major.
        # PX4 reads [0] -> X, [6] -> Y, [11] -> Z variance.
        cov = [float("nan")] * 21
        cov[0] = var
        cov[6] = var
        cov[11] = var * 1.5          # vertical a little looser
        cov[15] = 0.05               # roll
        cov[18] = 0.05               # pitch
        cov[20] = 0.10               # yaw

        self.link.conn.mav.vision_position_estimate_send(
            self.link.now_us(),
            float(pos[0]), float(pos[1]), float(pos[2]),
            0.0, 0.0, float(truth.yaw_rad + math.radians(self.model.yaw_error_deg)),
            cov,
            0,                       # reset_counter
        )
        return pos

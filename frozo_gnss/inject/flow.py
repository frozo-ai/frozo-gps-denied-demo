"""Synthetic downward optical flow and range, as a second fallback aiding source.

The sign convention here is DERIVED from PX4 v1.18.0 source, not guessed, because
getting it wrong makes the vehicle fly away rather than hold position:

  EKF2.cpp:2561                 flow_rate = -pixel_flow / dt      (note the negation)
  optical_flow_control.cpp:125  flow_vel_body(0) = -flow_compensated(1) * range
  optical_flow_control.cpp:126  flow_vel_body(1) =  flow_compensated(0) * range

Sending zero integrated gyro means flow_compensated == flow_rate, which models a
flow sensor that already de-rotates its own output (PMW3901-class modules with an
onboard gyro do exactly this). Solving the chain backwards:

  integrated_x = -(v_body_y / range) * dt
  integrated_y =  (v_body_x / range) * dt

Substituting forward through PX4 recovers flow_vel_body == (v_body_x, v_body_y).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..config import VioErrorModel
from ..link import Link
from ..truth import TruthSample

MIN_RANGE_M = 0.5
MAX_RANGE_M = 40.0


@dataclass
class SyntheticOpticalFlow:
    """Generates OPTICAL_FLOW_RAD (with range) from ground-truth body velocity."""

    link: Link
    model: VioErrorModel
    seed: int = 1
    _rng: np.random.Generator = field(init=False)
    _last_t: float | None = field(default=None, init=False)

    def __post_init__(self) -> None:
        self._rng = np.random.default_rng(self.seed)

    @staticmethod
    def body_velocity(truth: TruthSample) -> tuple[float, float]:
        """NED velocity rotated into body frame (level-flight approximation)."""
        c, s = math.cos(truth.yaw_rad), math.sin(truth.yaw_rad)
        vx = truth.vn_mps * c + truth.ve_mps * s
        vy = -truth.vn_mps * s + truth.ve_mps * c
        return vx, vy

    def send(self, truth: TruthSample, now_s: float) -> tuple[float, float, float] | None:
        """Send one flow sample. Returns (integrated_x, integrated_y, range) or None.

        Returns None when the vehicle is outside the sensor's usable height band,
        which is what a real flow sensor does rather than reporting nonsense.
        """
        dt = 0.0 if self._last_t is None else now_s - self._last_t
        self._last_t = now_s
        if dt <= 0.0 or dt > 0.5:
            return None

        height_agl = -truth.down_m
        if not (MIN_RANGE_M <= height_agl <= MAX_RANGE_M):
            return None

        vx, vy = self.body_velocity(truth)
        # Same error sources as the VIO: scale error plus white noise on the rate.
        vx *= 1.0 + self.model.scale_error
        vy *= 1.0 + self.model.scale_error

        rng_noise = self._rng.normal(scale=0.02)
        measured_range = max(MIN_RANGE_M, height_agl + rng_noise)

        flow_sigma = self.model.white_noise_sigma / max(measured_range, MIN_RANGE_M)
        integrated_x = -(vy / measured_range) * dt + self._rng.normal(scale=flow_sigma * dt)
        integrated_y = (vx / measured_range) * dt + self._rng.normal(scale=flow_sigma * dt)

        self.link.conn.mav.optical_flow_rad_send(
            self.link.now_us(),
            0,                              # sensor_id
            int(dt * 1e6),                  # integration_time_us
            float(integrated_x),
            float(integrated_y),
            0.0, 0.0, 0.0,                  # integrated gyro: pre-compensated sensor
            20,                             # temperature, centi-degC
            int(self.model.quality),
            int(dt * 1e6),                  # time_delta_distance_us
            float(measured_range),
        )
        return integrated_x, integrated_y, measured_range

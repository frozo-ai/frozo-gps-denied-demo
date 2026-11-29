"""Ground truth from the SIH simulator, in local NED.

SIH publishes HIL_STATE_QUATERNION at 25 Hz on UDP 19410 (PX4 v1.18.0,
ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink). That message carries the
simulator's analytic true state: geodetic position, NED velocity and attitude.

This is the only ground-truth source used at run time. It is deliberately a
different socket from the command link so that no EKF2 output can leak into the
synthetic VIO.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from pymavlink import mavutil

EARTH_RADIUS_M = 6371000.0  # matches PX4 CONSTANTS_RADIUS_OF_EARTH


@dataclass(frozen=True)
class TruthSample:
    """One ground-truth sample, already converted to local NED metres."""

    t_us: int
    north_m: float
    east_m: float
    down_m: float
    vn_mps: float
    ve_mps: float
    vd_mps: float
    yaw_rad: float

    @property
    def speed_mps(self) -> float:
        return math.sqrt(self.vn_mps**2 + self.ve_mps**2 + self.vd_mps**2)


class TruthSource:
    """Receives HIL_STATE_QUATERNION and converts it to NED relative to the first sample.

    The first sample defines the local origin, which is the vehicle sitting at home
    before takeoff, so this frame matches EKF2's local NED frame closely enough for
    external-vision fusion.
    """

    def __init__(self, endpoint: str):
        self._conn = mavutil.mavlink_connection(endpoint)
        self._lat0: Optional[float] = None
        self._lon0: Optional[float] = None
        self._alt0: Optional[float] = None
        self._latest: Optional[TruthSample] = None

    @property
    def latest(self) -> Optional[TruthSample]:
        return self._latest

    @property
    def has_origin(self) -> bool:
        return self._lat0 is not None

    def wait_for_first(self, timeout_s: float = 20.0) -> TruthSample:
        """Block until ground truth arrives, establishing the local origin."""
        import time as _time

        deadline = _time.time() + timeout_s
        while _time.time() < deadline:
            if self.drain() and self._latest is not None:
                return self._latest
            _time.sleep(0.01)
        raise RuntimeError(
            f"no HIL_STATE_QUATERNION on {self._conn.address if hasattr(self._conn,'address') else 'truth link'} "
            f"within {timeout_s}s - is PX4 running with PX4_SIMULATOR=sihsim?"
        )

    def drain(self) -> bool:
        """Consume all pending truth messages, keeping the newest. Returns True if updated."""
        updated = False
        while True:
            msg = self._conn.recv_match(type="HIL_STATE_QUATERNION", blocking=False)
            if msg is None:
                break
            self._latest = self._convert(msg)
            updated = True
        return updated

    def _convert(self, msg) -> TruthSample:
        lat = msg.lat / 1e7
        lon = msg.lon / 1e7
        alt = msg.alt / 1000.0

        if self._lat0 is None:
            self._lat0, self._lon0, self._alt0 = lat, lon, alt

        # Equirectangular projection. Over the tens of metres this demo flies, the
        # error against a full geodetic solution is well under a centimetre.
        north = math.radians(lat - self._lat0) * EARTH_RADIUS_M
        east = math.radians(lon - self._lon0) * EARTH_RADIUS_M * math.cos(math.radians(self._lat0))
        down = -(alt - self._alt0)

        q = msg.attitude_quaternion  # (w, x, y, z)
        yaw = math.atan2(
            2.0 * (q[0] * q[3] + q[1] * q[2]),
            1.0 - 2.0 * (q[2] ** 2 + q[3] ** 2),
        )

        return TruthSample(
            t_us=int(msg.time_usec),
            north_m=north,
            east_m=east,
            down_m=down,
            vn_mps=msg.vx / 100.0,   # HIL_STATE_QUATERNION velocities are cm/s
            ve_mps=msg.vy / 100.0,
            vd_mps=msg.vz / 100.0,
            yaw_rad=yaw,
        )

    def close(self) -> None:
        try:
            self._conn.close()
        except Exception:
            pass

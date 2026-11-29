"""Taking GNSS away mid-flight, three ways.

All three are real failure modes, not approximations:

  sensor_off  The sensor_gps_sim module is STOPPED outright, so the simulated
              receiver goes silent. This is jamming or total loss of fix, and PX4
              sees the GPS disappear exactly as it would in the field.

              Note: setting SENS_EN_GPSSIM=0 over MAVLink does NOT work. The write
              is accepted and reads back as 0, but the module only consults that
              parameter at start-up and keeps publishing regardless. Verified by
              inspecting a flight log: vehicle_gps_position and
              estimator_aid_src_gnss_pos continued for the full 70s of a run in
              which GNSS was supposedly denied at 19s. Stopping the module is the
              lever that actually takes effect at run time.

  estimator_off  EKF2_GPS_CTRL 0. GNSS fusion is switched off inside EKF2 while
              the receiver keeps reporting. Denial at the estimator rather than at
              the antenna; useful for isolating filter behaviour from PX4 failsafes.

  no_sats     SIM_GPS_USED 0. The receiver still reports, with zero satellites.
              A degraded fix, which is harder on naive filters than a clean loss.

  spoof       The simulated receiver is switched off and replaced by injected
              HIL_GPS messages carrying a confident but progressively wrong fix
              (fix_type 3, small eph/epv). PX4's handler writes HIL_GPS straight
              into sensor_gps and hardcodes spoofing_state = 0, so the flight
              stack has no way to know it is being lied to. That is the point.
"""
from __future__ import annotations

import math
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from ..link import Link
from ..truth import TruthSample, EARTH_RADIUS_M

SPOOF_RATE_HZ = 5.0


@dataclass
class GnssDenial:
    """Applies and holds a GNSS denial condition. Call tick() from the control loop."""

    link: Link
    mode: str
    spoof_drift_mps: float = 2.0
    px4_dir: Path = Path.home() / "PX4-Autopilot"
    _active: bool = field(default=False, init=False)
    _t_activated: float = field(default=0.0, init=False)
    _last_spoof_send: float = field(default=0.0, init=False)
    _spoof_bearing_rad: float = field(default=0.0, init=False)
    _origin: tuple[float, float, float] | None = field(default=None, init=False)

    @property
    def active(self) -> bool:
        return self._active

    def activate(self, now_s: float, origin_latlonalt: tuple[float, float, float]) -> str:
        """Begin denial. Returns a human-readable description of what was done."""
        if self._active:
            return "already active"
        self._origin = origin_latlonalt
        self._t_activated = now_s
        # A fixed random-ish bearing keeps the spoofed track from being axis-aligned,
        # which would flatter the estimator.
        self._spoof_bearing_rad = math.radians(37.0)

        if self.mode == "sensor_off":
            self._gps_module("stop")
            detail = "sensor_gps_sim stopped (receiver silent)"
        elif self.mode == "estimator_off":
            self.link.set_param("EKF2_GPS_CTRL", 0)
            detail = "EKF2_GPS_CTRL=0 (GNSS fusion disabled in EKF2)"
        elif self.mode == "no_sats":
            self.link.set_param("SIM_GPS_USED", 0)
            detail = "SIM_GPS_USED=0 (fix reports zero satellites)"
        elif self.mode == "spoof":
            self._gps_module("stop")
            detail = f"sensor_gps_sim stopped + HIL_GPS spoof drifting {self.spoof_drift_mps} m/s"
        else:
            raise ValueError(f"unknown denial mode {self.mode!r}")

        self._active = True
        return detail

    def restore(self) -> None:
        """Put GNSS back the way it was, so a run can be repeated without a restart."""
        if self.mode in ("sensor_off", "spoof"):
            self._gps_module("start")
        if self.mode == "estimator_off":
            self.link.set_param("EKF2_GPS_CTRL", 7)
        if self.mode == "no_sats":
            self.link.set_param("SIM_GPS_USED", 10)
        self._active = False

    def _gps_module(self, action: str) -> None:
        """Start or stop the simulated GPS receiver through PX4's own client binary.

        Raises on failure: a denial that silently did not happen would produce a
        run that looks fine and means nothing.
        """
        root = self.px4_dir / "build/px4_sitl_default"
        binary = root / "bin/px4-sensor_gps_sim"
        if not binary.exists():
            raise RuntimeError(f"missing {binary} - PX4 SITL not built?")
        result = subprocess.run(
            [str(binary), action],
            cwd=str(root / "rootfs"),
            capture_output=True, text=True, timeout=10,
        )
        combined = (result.stdout + result.stderr).strip()
        benign = ("already running" in combined.lower()) or ("not running" in combined.lower())
        if result.returncode != 0 and not benign:
            raise RuntimeError(f"sensor_gps_sim {action} failed (rc={result.returncode}): {combined}")

    def tick(self, now_s: float, truth: TruthSample) -> None:
        """Keep the spoof running. No-op for the passive modes."""
        if not self._active or self.mode != "spoof" or self._origin is None:
            return
        if now_s - self._last_spoof_send < 1.0 / SPOOF_RATE_HZ:
            return
        self._last_spoof_send = now_s

        # Offset grows linearly from the moment of activation: a slow walk-off that
        # looks plausible to the filter rather than an obvious jump.
        elapsed = now_s - self._t_activated
        offset_m = self.spoof_drift_mps * elapsed
        d_north = truth.north_m + offset_m * math.cos(self._spoof_bearing_rad)
        d_east = truth.east_m + offset_m * math.sin(self._spoof_bearing_rad)

        lat0, lon0, alt0 = self._origin
        lat = lat0 + math.degrees(d_north / EARTH_RADIUS_M)
        lon = lon0 + math.degrees(d_east / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
        alt = alt0 - truth.down_m

        self.link.conn.mav.hil_gps_send(
            self.link.now_us(),
            3,                          # fix_type: 3D fix, i.e. "trust me"
            int(lat * 1e7),
            int(lon * 1e7),
            int(alt * 1e3),
            30,                         # eph, cm - deliberately confident
            30,                         # epv, cm
            int(truth.speed_mps * 100),
            int(truth.vn_mps * 100),
            int(truth.ve_mps * 100),
            int(truth.vd_mps * 100),
            65535,                      # cog unknown
            14,                         # satellites_visible - a healthy-looking count
        )

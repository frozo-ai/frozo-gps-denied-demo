"""Immutable run configuration, loaded from YAML.

Every dataclass here is frozen: helpers return new instances instead of mutating.
Values are validated at construction so a bad config fails before PX4 is launched.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping

import yaml

# MAVLink endpoints for PX4 SITL instance 0.
# Verified against PX4 v1.18.0 ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink:
#   offboard link: PX4 binds 14580, sends to 14540  -> we bind 14540
#   SIH link:      PX4 binds 19450, sends to 19410  -> we bind 19410 (HIL_STATE_QUATERNION @25Hz)
OFFBOARD_BIND = "udpin:127.0.0.1:14540"
TRUTH_BIND = "udpin:127.0.0.1:19410"


@dataclass(frozen=True)
class VioErrorModel:
    """Error model for the synthetic visual-odometry / optical-flow source.

    A real downward-looking VIO does not know truth. Its error grows with distance
    travelled (scale and heading error) plus a slow random walk and white noise.
    Injecting ground truth unmodified would make the demo meaningless, so every
    synthetic measurement is corrupted by this model before it reaches PX4.
    """

    drift_per_metre: float = 0.01      # 1% of path length, typical for optical-flow VIO
    random_walk_sigma: float = 0.02    # m per sqrt(s), slow bias wander
    white_noise_sigma: float = 0.03    # m, per-sample measurement noise
    scale_error: float = 0.01          # 1% velocity scale factor error
    yaw_error_deg: float = 0.5         # constant heading misalignment
    quality: int = 180                 # OPTICAL_FLOW_RAD quality byte, 0-255

    def __post_init__(self) -> None:
        if not 0 <= self.quality <= 255:
            raise ValueError(f"quality must be 0-255, got {self.quality}")
        for name in ("drift_per_metre", "random_walk_sigma", "white_noise_sigma"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0")


@dataclass(frozen=True)
class MissionSpec:
    """Waypoint mission flown identically in both runs."""

    takeoff_altitude_m: float = 15.0
    waypoints_ned: tuple[tuple[float, float, float], ...] = (
        (0.0, 0.0, -15.0),
        (40.0, 0.0, -15.0),
        (40.0, 40.0, -15.0),
        (0.0, 40.0, -15.0),
        (0.0, 0.0, -15.0),
    )
    waypoint_radius_m: float = 3.0
    setpoint_rate_hz: float = 20.0

    def __post_init__(self) -> None:
        if self.takeoff_altitude_m <= 0:
            raise ValueError("takeoff_altitude_m must be positive")
        if not self.waypoints_ned:
            raise ValueError("mission needs at least one waypoint")


@dataclass(frozen=True)
class DenialSpec:
    """When and how GNSS is taken away.

    mode:
      "sensor_off"  -> SENS_EN_GPSSIM 0 : simulated receiver stops publishing (jamming / loss of fix)
      "no_sats"     -> SIM_GPS_USED 0   : receiver reports zero satellites (degraded fix)
      "spoof"       -> inject a slowly walking position offset into the GPS solution
    """

    mode: str = "sensor_off"
    trigger_after_s: float = 25.0
    duration_s: float = 60.0
    spoof_drift_mps: float = 2.0

    VALID_MODES = ("sensor_off", "estimator_off", "no_sats", "spoof")

    def __post_init__(self) -> None:
        if self.mode not in self.VALID_MODES:
            raise ValueError(f"denial mode must be one of {self.VALID_MODES}, got {self.mode!r}")
        if self.trigger_after_s < 0 or self.duration_s <= 0:
            raise ValueError("trigger_after_s must be >=0 and duration_s > 0")


@dataclass(frozen=True)
class RunConfig:
    """One complete run: mission, denial event, fallback on/off, PX4 param overrides."""

    name: str
    fallback_enabled: bool
    mission: MissionSpec
    denial: DenialSpec
    vio: VioErrorModel
    px4_params: Mapping[str, float]

    def with_name(self, name: str) -> "RunConfig":
        return replace(self, name=name)


def _section(raw: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    value = raw.get(key) or {}
    if not isinstance(value, Mapping):
        raise ValueError(f"config section {key!r} must be a mapping, got {type(value).__name__}")
    return value


def load_run_config(path: str | Path) -> RunConfig:
    """Load and validate a run config. Raises ValueError with the file path on any problem."""
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text()) or {}
    except FileNotFoundError as exc:
        raise ValueError(f"config file not found: {path}") from exc
    except yaml.YAMLError as exc:
        raise ValueError(f"invalid YAML in {path}: {exc}") from exc

    if not isinstance(raw, Mapping):
        raise ValueError(f"{path}: top level must be a mapping")

    params = _section(raw, "px4_params")
    bad = {k: v for k, v in params.items() if not isinstance(v, (int, float))}
    if bad:
        raise ValueError(f"{path}: px4_params values must be numeric, offenders: {bad}")

    try:
        return RunConfig(
            name=str(raw.get("name") or path.stem),
            fallback_enabled=bool(raw.get("fallback_enabled", False)),
            mission=MissionSpec(**_section(raw, "mission")),
            denial=DenialSpec(**_section(raw, "denial")),
            vio=VioErrorModel(**_section(raw, "vio")),
            px4_params={str(k): float(v) for k, v in params.items()},
        )
    except TypeError as exc:
        raise ValueError(f"{path}: unknown or missing config key: {exc}") from exc

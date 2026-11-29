"""Offboard waypoint flight: arm, climb, fly a square, then return or land.

Offboard mode is used rather than an uploaded AUTO mission for a reason specific
to this experiment: offboard position control consumes EKF2's local position
estimate directly. When that estimate degrades under GNSS denial the control
response degrades with it, which is precisely the operational consequence the
demo is meant to expose. An AUTO mission would hide some of it behind PX4's own
failsafe sequencing.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum

from pymavlink import mavutil

from .config import MissionSpec
from .link import Link

PX4_MAIN_MODE_AUTO = 4
PX4_MAIN_MODE_OFFBOARD = 6
PX4_SUB_MODE_AUTO_RTL = 5
PX4_SUB_MODE_AUTO_LAND = 6

# PX4 requires a setpoint stream established before OFFBOARD will engage.
OFFBOARD_PRIMING_SETPOINTS = 20

TYPE_MASK_POSITION_ONLY = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class Phase(Enum):
    PRIMING = "priming"
    ARMING = "arming"
    CLIMB = "climb"
    WAYPOINTS = "waypoints"
    RETURNING = "returning"
    DONE = "done"


@dataclass
class MissionRunner:
    """Drives the flight. tick() is called from the main control loop."""

    link: Link
    spec: MissionSpec
    phase: Phase = Phase.PRIMING
    waypoint_index: int = 0
    _priming_sent: int = field(default=0, init=False)
    _armed: bool = field(default=False, init=False)
    _phase_started: float = field(default=0.0, init=False)
    _events: list[tuple[float, str]] = field(default_factory=list, init=False)

    @property
    def events(self) -> list[tuple[float, str]]:
        return list(self._events)

    def _event(self, now_s: float, text: str) -> None:
        self._events.append((now_s, text))

    # -- low level ---------------------------------------------------------------
    def send_setpoint(self, north: float, east: float, down: float, yaw: float = 0.0) -> None:
        self.link.conn.mav.set_position_target_local_ned_send(
            0,
            self.link.target_system,
            self.link.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POSITION_ONLY,
            north, east, down,
            0, 0, 0,
            0, 0, 0,
            yaw, 0,
        )

    def _set_mode(self, main_mode: int, sub_mode: int = 0) -> None:
        self.link.conn.mav.command_long_send(
            self.link.target_system,
            self.link.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            float(main_mode),
            float(sub_mode),
            0, 0, 0, 0,
        )

    def _arm(self) -> None:
        self.link.conn.mav.command_long_send(
            self.link.target_system,
            self.link.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )

    def request_rtl(self, now_s: float) -> None:
        self._set_mode(PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_RTL)
        self._event(now_s, "commanded AUTO.RTL")
        self.phase = Phase.RETURNING
        self._phase_started = now_s

    @property
    def target(self) -> tuple[float, float, float]:
        """Current commanded NED setpoint."""
        alt = -abs(self.spec.takeoff_altitude_m)
        if self.phase in (Phase.PRIMING, Phase.ARMING):
            return (0.0, 0.0, 0.0)
        if self.phase == Phase.CLIMB:
            return (0.0, 0.0, alt)
        if self.phase == Phase.WAYPOINTS:
            idx = min(self.waypoint_index, len(self.spec.waypoints_ned) - 1)
            return self.spec.waypoints_ned[idx]
        return (0.0, 0.0, alt)

    # -- main tick ---------------------------------------------------------------
    def tick(self, now_s: float, est_ned: tuple[float, float, float] | None) -> None:
        """Advance the mission state machine and emit one setpoint."""
        if self._phase_started == 0.0:
            self._phase_started = now_s

        north, east, down = self.target
        self.send_setpoint(north, east, down)

        if self.phase == Phase.PRIMING:
            self._priming_sent += 1
            if self._priming_sent >= OFFBOARD_PRIMING_SETPOINTS:
                self._set_mode(PX4_MAIN_MODE_OFFBOARD)
                self._event(now_s, "offboard mode requested")
                self.phase = Phase.ARMING
                self._phase_started = now_s
            return

        if self.phase == Phase.ARMING:
            if not self._armed:
                self._arm()
                self._event(now_s, "arm requested")
                self._armed = True
            if now_s - self._phase_started > 2.0:
                self.phase = Phase.CLIMB
                self._phase_started = now_s
                self._event(now_s, f"climbing to {self.spec.takeoff_altitude_m:.0f} m")
            return

        if est_ned is None:
            return

        if self.phase == Phase.CLIMB:
            # Climb completes on altitude, with a timeout so a stuck climb cannot
            # wedge the run.
            if abs(est_ned[2] - down) < 1.5 or now_s - self._phase_started > 30.0:
                self.phase = Phase.WAYPOINTS
                self.waypoint_index = 0
                self._phase_started = now_s
                self._event(now_s, "starting waypoint leg 0")
            return

        if self.phase == Phase.WAYPOINTS:
            dist = math.sqrt(
                (est_ned[0] - north) ** 2 + (est_ned[1] - east) ** 2 + (est_ned[2] - down) ** 2
            )
            leg_timeout = 45.0
            if dist < self.spec.waypoint_radius_m or now_s - self._phase_started > leg_timeout:
                reason = "reached" if dist < self.spec.waypoint_radius_m else "timed out on"
                self._event(now_s, f"{reason} waypoint {self.waypoint_index}")
                self.waypoint_index += 1
                self._phase_started = now_s
                if self.waypoint_index >= len(self.spec.waypoints_ned):
                    self.phase = Phase.DONE
                    self._event(now_s, "mission complete")

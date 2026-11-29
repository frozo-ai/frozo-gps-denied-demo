"""MAVLink links to PX4 SITL, and parameter writes that are read back and verified.

Two separate UDP endpoints are used, and keeping them separate matters:

  offboard (14540) - commands, telemetry, and the channel we inject sensors on.
  truth    (19410) - SIH's HIL_STATE_QUATERNION ground truth.

Ground truth NEVER comes from the offboard link, because everything there is
EKF2 output. Deriving the synthetic VIO from the estimate would close a feedback
loop and make the whole experiment meaningless.
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Optional

from pymavlink import mavutil

PARAM_SET_TIMEOUT_S = 3.0
PARAM_SET_RETRIES = 4


class LinkError(RuntimeError):
    """Raised when PX4 cannot be reached or a parameter write cannot be confirmed."""


@dataclass
class Link:
    """The offboard/command link, plus a running view of PX4's own clock."""

    conn: mavutil.mavfile
    target_system: int
    target_component: int
    px4_time_us: int = 0

    @classmethod
    def connect(cls, endpoint: str, timeout_s: float = 20.0) -> "Link":
        conn = mavutil.mavlink_connection(endpoint)
        hb = conn.wait_heartbeat(timeout=timeout_s)
        if hb is None:
            raise LinkError(
                f"no MAVLink heartbeat on {endpoint} within {timeout_s}s - is PX4 SITL running? "
                "start it with scripts/px4_sitl.sh"
            )
        # PX4 SITL reports component 0 on the onboard link; address component 1 (autopilot).
        comp = conn.target_component or 1
        return cls(conn=conn, target_system=conn.target_system, target_component=comp)

    # -- clock ------------------------------------------------------------------
    def note_time(self, msg) -> None:
        """Track PX4's high-resolution timer so injected sensors carry PX4-clock stamps.

        PX4 runs every inbound sensor timestamp through its timesync filter. Stamping
        with wall-clock epoch microseconds yields a timestamp far in PX4's future and
        the measurement gets rejected. HIGHRES_IMU.time_usec is PX4's own hrt, so
        echoing it keeps injections in the right time base with no timesync handshake.
        """
        t = getattr(msg, "time_usec", None)
        if t:
            self.px4_time_us = int(t)

    def now_us(self) -> int:
        return self.px4_time_us or int(time.monotonic() * 1e6)

    # -- parameters -------------------------------------------------------------
    #
    # PX4 encodes non-float parameters BYTEWISE over MAVLink: an INT32 parameter
    # travels with its raw bit pattern sitting in PARAM_VALUE.param_value, which is
    # declared float. Reading EKF2_HGT_REF=1 naively yields 1.4e-45, the float32
    # interpretation of 0x00000001, and writing 3.0 as REAL32 into an INT32
    # parameter silently does nothing. Several of the parameters this demo depends
    # on (EKF2_HGT_REF, EKF2_EV_CTRL, EKF2_GPS_CTRL, SENS_EN_GPSSIM) are INT32, so
    # both directions must respect the declared type.

    _INT_TYPES = (
        mavutil.mavlink.MAV_PARAM_TYPE_UINT8,
        mavutil.mavlink.MAV_PARAM_TYPE_INT8,
        mavutil.mavlink.MAV_PARAM_TYPE_UINT16,
        mavutil.mavlink.MAV_PARAM_TYPE_INT16,
        mavutil.mavlink.MAV_PARAM_TYPE_UINT32,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32,
    )

    @classmethod
    def _decode(cls, raw: float, param_type: int) -> float:
        """PARAM_VALUE.param_value -> real value, honouring PX4's bytewise encoding."""
        if param_type in cls._INT_TYPES:
            return float(struct.unpack("<i", struct.pack("<f", raw))[0])
        return float(raw)

    @classmethod
    def _encode(cls, value: float, param_type: int) -> float:
        """Real value -> the float32 field PX4 expects for this parameter type."""
        if param_type in cls._INT_TYPES:
            return struct.unpack("<f", struct.pack("<i", int(round(value))))[0]
        return float(value)

    def _fetch(self, name: str, timeout_s: float) -> Optional[tuple[float, int]]:
        """Request one parameter, returning (decoded_value, param_type)."""
        self.conn.mav.param_request_read_send(
            self.target_system, self.target_component, name.encode("ascii"), -1
        )
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            msg = self.conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
            if msg is None:
                continue
            if msg.param_id.strip("\x00") == name:
                return self._decode(msg.param_value, msg.param_type), int(msg.param_type)
        return None

    def get_param(self, name: str, timeout_s: float = PARAM_SET_TIMEOUT_S) -> float:
        got = self._fetch(name, timeout_s)
        if got is None:
            raise LinkError(f"parameter {name} not returned within {timeout_s}s")
        return got[0]

    def param_type(self, name: str, timeout_s: float = PARAM_SET_TIMEOUT_S) -> int:
        got = self._fetch(name, timeout_s)
        if got is None:
            raise LinkError(f"parameter {name} not returned within {timeout_s}s")
        return got[1]

    def set_param(self, name: str, value: float, *, tolerance: float = 1e-4) -> float:
        """Set a PX4 parameter and confirm by reading it back.

        The declared type is looked up first so integer parameters are encoded the
        way PX4 expects. A silently dropped write would invalidate a whole run, so
        this retries and raises rather than assuming success.
        """
        current = self._fetch(name, PARAM_SET_TIMEOUT_S)
        if current is None:
            raise LinkError(f"parameter {name} does not exist on this PX4 build")
        ptype = current[1]
        if ptype in self._INT_TYPES:
            tolerance = 0.5  # integers compare exactly; allow for rounding only

        encoded = self._encode(value, ptype)
        readback: Optional[float] = current[0]
        for _ in range(PARAM_SET_RETRIES):
            self.conn.mav.param_set_send(
                self.target_system,
                self.target_component,
                name.encode("ascii"),
                encoded,
                ptype,
            )
            got = self._fetch(name, PARAM_SET_TIMEOUT_S)
            readback = None if got is None else got[0]
            if readback is not None and abs(readback - float(value)) <= tolerance:
                return readback
        raise LinkError(
            f"could not confirm {name}={value} after {PARAM_SET_RETRIES} attempts "
            f"(type={ptype}, last read back: {readback!r})"
        )

    def apply_params(self, params: dict) -> dict:
        """Apply a parameter set, returning what PX4 confirmed. Order is stable."""
        return {name: self.set_param(name, value) for name, value in sorted(params.items())}

    def close(self) -> None:
        try:
            self.conn.close()
        except Exception:
            pass

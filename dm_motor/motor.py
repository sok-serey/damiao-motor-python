"""
DaMiao (DM) Motor Data Model & Feedback Decoder
"""

import time
import math
import can
from .constants import (
    P_MAX, V_MAX, T_MAX, BROADCAST_ID, format_status
)

def limit_val(x: float, min_val: float, max_val: float) -> float:
    return max(min_val, min(x, max_val))

def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    x = limit_val(x, x_min, x_max)
    span = x_max - x_min
    return int((x - x_min) / span * ((1 << bits) - 1))

def uint_to_float(x: int, min_val: float, max_val: float, bits: int) -> float:
    span = max_val - min_val
    return float(x) * span / float((1 << bits) - 1) + min_val


class DamiaoMotor:
    """Represents a single DaMiao brushless actuator."""

    def __init__(self, can_id=0x08, master_id=0x18, p_max=P_MAX, v_max=V_MAX, t_max=T_MAX):
        self.can_id = can_id
        self.master_id = master_id
        self.p_max = p_max
        self.v_max = v_max
        self.t_max = t_max

        # Telemetry
        self.pos = 0.0          # rad
        self.vel = 0.0          # rad/s
        self.tau = 0.0          # Nm
        self.t_mos = 0          # °C
        self.t_rotor = 0        # °C
        self.error_code = 0
        self.last_update = 0.0

    @property
    def pos_deg(self) -> float:
        """Current position in degrees."""
        return math.degrees(self.pos)

    @property
    def vel_rpm(self) -> float:
        """Current velocity in RPM."""
        return self.vel * 60.0 / (2.0 * math.pi)

    @property
    def status_str(self) -> str:
        """Human-readable status label."""
        return format_status(self.error_code)

    def parse_feedback(self, msg: can.Message) -> bool:
        """Parses motor feedback frame, filtering out any loopback or foreign frames."""
        tx_ids = (BROADCAST_ID, self.can_id, 0x100 + self.can_id, 0x200 + self.can_id, 0x300 + self.can_id)
        if msg.arbitration_id in tx_ids or len(msg.data) < 8:
            return False

        resp_id = msg.data[0] & 0x0F
        if self.can_id != 0 and resp_id != self.can_id:
            return False

        self.error_code = msg.data[0] >> 4
        self.master_id = msg.arbitration_id

        q_raw = (msg.data[1] << 8) | msg.data[2]
        dq_raw = (msg.data[3] << 4) | (msg.data[4] >> 4)
        tau_raw = ((msg.data[4] & 0x0F) << 8) | msg.data[5]

        self.pos = uint_to_float(q_raw, -self.p_max, self.p_max, 16)
        self.vel = uint_to_float(dq_raw, -self.v_max, self.v_max, 12)
        self.tau = uint_to_float(tau_raw, -self.t_max, self.t_max, 12)
        self.t_mos = msg.data[6]
        self.t_rotor = msg.data[7]
        self.last_update = time.time()
        return True

    def __repr__(self) -> str:
        return (
            f"<DamiaoMotor ID=0x{self.can_id:02X} Master=0x{self.master_id:03X} "
            f"Pos={self.pos_deg:+.1f}° Vel={self.vel_rpm:+.1f}rpm Status={self.status_str}>"
        )

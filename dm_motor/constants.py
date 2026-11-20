"""
DaMiao (DM) Motor Constants and Protocol Definitions
"""

import math
from enum import IntEnum

# Default Bitrate for candleLight USB-to-CAN
DEFAULT_BITRATE = 1000000  # 1 Mbps

# Motor Limits (DM4310 / DM4310-48V Default)
P_MAX = 12.5       # rad (approx ±716 deg)
V_MAX = 30.0       # rad/s (50.0 for 48V rated)
T_MAX = 10.0       # Nm

# CAN ID Offsets for different Control Modes
class ModeOffset(IntEnum):
    MIT = 0x000
    POS_VEL = 0x100
    VEL = 0x200
    POS_FORCE = 0x300

# Control Mode Codes (Written to Register RID = 10)
class ControlModeCode(IntEnum):
    MIT = 1
    POS_VEL = 2
    VEL = 3
    POS_FORCE = 4

# Special Control Command Bytes
CMD_ENABLE = 0xFC
CMD_DISABLE = 0xFD
CMD_SET_ZERO = 0xFE
CMD_CLEAR_ERR = 0xFB
CMD_QUERY_STATUS = 0xCC

# Broadcast arbitration ID for parameter read/write and queries
BROADCAST_ID = 0x7FF

# Motor Status / Fault Codes (data[0] >> 4)
STATUS_NAMES = {
    0x0: "DISABLED",
    0x1: "ENABLED",
    0x8: "OVERVOLT",
    0x9: "UNDERVOLT",
    0xA: "OVERCURRENT",
    0xB: "MOS_OVERTEMP",
    0xC: "COIL_OVERTEMP",
    0xD: "COMM_TIMEOUT",
    0xE: "OVERLOAD",
}

def format_status(code: int) -> str:
    """Returns human-readable string for motor status/fault code."""
    return STATUS_NAMES.get(code, f"CODE:0x{code:X}")

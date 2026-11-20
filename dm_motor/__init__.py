"""
DaMiao (DM) Motor Control Library for Python
"""

from .constants import (
    P_MAX, V_MAX, T_MAX, DEFAULT_BITRATE,
    ModeOffset, ControlModeCode, format_status, STATUS_NAMES
)
from .motor import DamiaoMotor, float_to_uint, uint_to_float, limit_val
from .controller import DamiaoController

__all__ = [
    "DamiaoController",
    "DamiaoMotor",
    "P_MAX",
    "V_MAX",
    "T_MAX",
    "DEFAULT_BITRATE",
    "ModeOffset",
    "ControlModeCode",
    "format_status",
    "STATUS_NAMES",
    "float_to_uint",
    "uint_to_float",
    "limit_val",
]

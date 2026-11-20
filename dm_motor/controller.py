"""
DaMiao (DM) CAN Controller via candleLight USB-to-CAN
"""

import os
import sys
import time
import math
import struct
import can

from .constants import (
    DEFAULT_BITRATE, BROADCAST_ID, CMD_ENABLE, CMD_DISABLE, CMD_SET_ZERO,
    CMD_CLEAR_ERR, CMD_QUERY_STATUS, ModeOffset, ControlModeCode
)
from .motor import DamiaoMotor, float_to_uint, limit_val

def _ensure_windows_libusb():
    """Auto-discovers or restores libusb-1.0.dll on Windows to prevent NoBackendError."""
    if sys.platform != "win32":
        return

    # Check root dir and package dirs
    candidates = [
        os.path.abspath(os.path.join(os.path.dirname(__file__), "..")),
        os.path.dirname(__file__),
    ]

    # Auto-extract from libusb package if not found in root
    root_dll = os.path.join(candidates[0], "libusb-1.0.dll")
    if not os.path.isfile(root_dll):
        try:
            import shutil
            import libusb
            pkg_dll = os.path.join(os.path.dirname(libusb.__file__), "_platform", "windows", "x86_64", "libusb-1.0.dll")
            if os.path.isfile(pkg_dll):
                shutil.copy2(pkg_dll, root_dll)
        except Exception:
            pass

    for p in candidates:
        if os.path.isdir(p) and p not in os.environ.get("PATH", ""):
            os.environ["PATH"] = p + os.pathsep + os.environ.get("PATH", "")
        if hasattr(os, "add_dll_directory") and os.path.isdir(p):
            try:
                os.add_dll_directory(p)
            except OSError:
                pass


class DamiaoController:
    """Manages CAN communication with one or more DaMiao actuators over candleLight."""

    def __init__(self, channel=0, bitrate=DEFAULT_BITRATE, interface="gs_usb"):
        _ensure_windows_libusb()
        self.interface = interface
        self.channel = channel
        self.bitrate = bitrate

        try:
            self.bus = can.Bus(interface=self.interface, channel=self.channel, bitrate=self.bitrate)
            print(f"[OK] Connected to candleLight USB-to-CAN adapter (bitrate: {self.bitrate:,} bps)")
        except Exception as e:
            print(f"[Error] Failed to connect to candleLight adapter: {e}")
            raise

    def close(self):
        """Shuts down CAN bus interface."""
        try:
            self.bus.shutdown()
        except Exception:
            pass

    def flush_rx(self):
        """Discards all pending received frames in the buffer."""
        while self.bus.recv(timeout=0.005) is not None:
            pass

    def send_cmd(self, can_id: int, data: list):
        """Transmits standard 8-byte CAN frame."""
        msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=False)
        self.bus.send(msg)

    def switch_control_mode(self, motor: DamiaoMotor, mode_code: int):
        """
        Switches motor control mode register (RID = 10).
        1: MIT, 2: POS_VEL, 3: VEL, 4: POS_FORCE
        """
        data = [motor.can_id & 0xFF, (motor.can_id >> 8) & 0xFF, 0x55, 10, mode_code, 0, 0, 0]
        self.send_cmd(BROADCAST_ID, data)
        time.sleep(0.02)
        self.read_feedback(motor, timeout=0.05)

    def enable(self, motor: DamiaoMotor, mode_offset: int = 0x000):
        """Enables the motor (0xFC) on the mode-specific CAN ID."""
        data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, CMD_ENABLE]
        self.send_cmd(motor.can_id + mode_offset, data)
        time.sleep(0.05)
        self.read_feedback(motor, timeout=0.1)

    def disable(self, motor: DamiaoMotor, mode_offset: int = 0x000):
        """Disables the motor (0xFD) on the mode-specific CAN ID."""
        data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, CMD_DISABLE]
        self.send_cmd(motor.can_id + mode_offset, data)
        time.sleep(0.05)
        self.read_feedback(motor, timeout=0.1)

    def disable_all_modes(self, motor: DamiaoMotor):
        """Broadcasts disable commands across all four mode offsets (0x000, 0x100, 0x200, 0x300)."""
        data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, CMD_DISABLE]
        for offset in (ModeOffset.MIT, ModeOffset.POS_VEL, ModeOffset.VEL, ModeOffset.POS_FORCE):
            try:
                self.send_cmd(motor.can_id + offset, data)
                time.sleep(0.005)
            except Exception:
                pass

    def set_zero(self, motor: DamiaoMotor):
        """Calibrates current mechanical position as zero (0xFE)."""
        data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, CMD_SET_ZERO]
        self.send_cmd(motor.can_id, data)
        time.sleep(0.1)
        self.read_feedback(motor, timeout=0.1)

    def clear_error(self, motor: DamiaoMotor):
        """Clears motor error latch (0xFB)."""
        data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, CMD_CLEAR_ERR]
        self.send_cmd(motor.can_id, data)
        time.sleep(0.05)

    def query_status(self, motor: DamiaoMotor) -> bool:
        """Pings the motor for immediate status feedback (0xCC)."""
        data = [motor.can_id & 0xFF, (motor.can_id >> 8) & 0xFF, CMD_QUERY_STATUS, 0, 0, 0, 0, 0]
        self.send_cmd(BROADCAST_ID, data)
        return self.read_feedback(motor, timeout=0.05)

    def read_feedback(self, motor: DamiaoMotor, timeout=0.05) -> bool:
        """Waits for and parses incoming feedback frames matching the motor."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.bus.recv(timeout=0.01)
            if msg:
                if motor.parse_feedback(msg):
                    return True
        return False

    def control_mit(self, motor: DamiaoMotor, kp: float, kd: float, q: float, dq: float, tau: float):
        """Sends MIT impedance control frame."""
        kp_u = float_to_uint(kp, 0.0, 500.0, 12)
        kd_u = float_to_uint(kd, 0.0, 5.0, 12)
        q_u = float_to_uint(q, -motor.p_max, motor.p_max, 16)
        dq_u = float_to_uint(dq, -motor.v_max, motor.v_max, 12)
        tau_u = float_to_uint(tau, -motor.t_max, motor.t_max, 12)

        data = [0] * 8
        data[0] = (q_u >> 8) & 0xFF
        data[1] = q_u & 0xFF
        data[2] = (dq_u >> 4) & 0xFF
        data[3] = ((dq_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F)
        data[4] = kp_u & 0xFF
        data[5] = (kd_u >> 4) & 0xFF
        data[6] = ((kd_u & 0x0F) << 4) | ((tau_u >> 8) & 0x0F)
        data[7] = tau_u & 0xFF

        self.send_cmd(motor.can_id + ModeOffset.MIT, data)
        self.read_feedback(motor, timeout=0.005)

    def control_vel(self, motor: DamiaoMotor, vel_rad_s: float):
        """Velocity Mode command (CAN ID: 0x200 + ID)."""
        data = list(struct.pack('<f', float(vel_rad_s))) + [0, 0, 0, 0]
        self.send_cmd(motor.can_id + ModeOffset.VEL, data)
        self.read_feedback(motor, timeout=0.005)

    def control_pos_vel(self, motor: DamiaoMotor, pos_rad: float, vel_rad_s: float):
        """Position-Velocity Mode command (CAN ID: 0x100 + ID)."""
        data = list(struct.pack('<ff', float(pos_rad), float(vel_rad_s)))
        self.send_cmd(motor.can_id + ModeOffset.POS_VEL, data)
        self.read_feedback(motor, timeout=0.005)

    def control_pos_force(self, motor: DamiaoMotor, pos_rad: float, vel_rad_s: float, tau_nm: float):
        """Position-Force Mode command (CAN ID: 0x300 + ID)."""
        vel_u16 = int(limit_val(vel_rad_s / motor.v_max, 0.0, 1.0) * 65535)
        tau_u16 = int(limit_val(tau_nm / motor.t_max, 0.0, 1.0) * 65535)
        data = list(struct.pack('<fHH', float(pos_rad), vel_u16, tau_u16))
        self.send_cmd(motor.can_id + ModeOffset.POS_FORCE, data)
        self.read_feedback(motor, timeout=0.005)

    def scan_bus(self, max_id=16) -> list:
        """Scans CAN IDs 1 through max_id and returns list of discovered DamiaoMotor objects."""
        found = []
        for cid in range(1, max_id + 1):
            self.flush_rx()
            data = [cid, 0, CMD_QUERY_STATUS, 0, 0, 0, 0, 0]
            self.send_cmd(BROADCAST_ID, data)
            time.sleep(0.01)
            resp = self.bus.recv(timeout=0.03)
            while resp and resp.arbitration_id == BROADCAST_ID:
                resp = self.bus.recv(timeout=0.03)
            if resp:
                m = DamiaoMotor(can_id=cid)
                m.parse_feedback(resp)
                found.append(m)
        return found

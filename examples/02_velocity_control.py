"""
Example 02: Velocity Control
Rotates the motor at a desired speed for 3 seconds, then smoothly stops and disables.
"""

import time
import math
import sys
import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from dm_motor import DamiaoController, DamiaoMotor, ModeOffset, ControlModeCode

def main():
    motor_id = 0x08
    target_vel_rad_s = 2.0  # ~114 deg/s (or ~19 RPM)
    duration_sec = 3.0

    controller = DamiaoController(bitrate=1000000)
    motor = DamiaoMotor(can_id=motor_id)

    print(f"Target: {target_vel_rad_s:+.2f} rad/s ({math.degrees(target_vel_rad_s):+.1f} °/s) for {duration_sec}s")
    input("Press Enter to start (keep motor shaft clear)... ")

    try:
        # Switch to VEL mode (RID 10 = 3) and enable on 0x200 + ID
        controller.switch_control_mode(motor, mode_code=ControlModeCode.VEL)
        time.sleep(0.05)
        controller.enable(motor, mode_offset=ModeOffset.VEL)
        time.sleep(0.1)

        t_start = time.time()
        while time.time() - t_start < duration_sec:
            controller.control_vel(motor, target_vel_rad_s)
            print(
                f"\r[Spinning] Speed: {motor.vel:+5.2f} rad/s | Pos: {motor.pos_deg:+6.1f}° | Tau: {motor.tau:+4.2f} Nm",
                end="",
                flush=True
            )
            time.sleep(0.02)

        print("\nStopping...")
        controller.control_vel(motor, 0.0)
        time.sleep(0.3)

    finally:
        controller.disable(motor, mode_offset=ModeOffset.VEL)
        controller.close()
        print("[Done] Motor safely disabled.")

if __name__ == "__main__":
    main()

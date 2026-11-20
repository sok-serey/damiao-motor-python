"""
Example 03: Smooth MIT Position Control
Uses smooth trajectory interpolation with active spring-damper holding (MoveIt style).
"""

import time
import math
import sys
import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from test_dm_motor import DamiaoController, DamiaoMotor

def main():
    motor_id = 0x08
    delta_angle_deg = 90.0  # Rotate +90 degrees relative
    max_vel = 2.0           # rad/s

    controller = DamiaoController(bitrate=1000000)
    motor = DamiaoMotor(can_id=motor_id)

    controller.query_status(motor)
    start_pos = motor.pos
    target_pos = start_pos + math.radians(delta_angle_deg)
    delta_rad = target_pos - start_pos

    print(f"Current Angle: {math.degrees(start_pos):+.1f}°")
    print(f"Target Angle:  {math.degrees(target_pos):+.1f}° (Delta: {delta_angle_deg:+.1f}°)")
    input("Press Enter to start move... ")

    try:
        # MIT Mode (RID 10 = 1), enable on 0x000 + ID
        controller.switch_control_mode(motor, mode_code=1)
        time.sleep(0.05)
        controller.enable(motor, mode_offset=0x000)
        time.sleep(0.1)

        # Smooth cubic S-curve trajectory
        duration = max(1.0, abs(delta_rad) / max_vel * 1.5)
        kp = 25.0  # Stiffness (Nm/rad)
        kd = 1.2   # Damping (Nm/(rad/s))
        t_start = time.time()

        while True:
            elapsed = time.time() - t_start
            if elapsed >= duration:
                break

            s = elapsed / duration
            poly = 3.0 * (s ** 2) - 2.0 * (s ** 3)
            d_poly = 6.0 * s * (1.0 - s) / duration

            q_cmd = start_pos + delta_rad * poly
            dq_cmd = delta_rad * d_poly

            controller.control_mit(motor, kp=kp, kd=kd, q=q_cmd, dq=dq_cmd, tau=0.0)

            cur_deg = math.degrees(motor.pos)
            print(f"\r[Tracking] Angle: {cur_deg:+6.1f}° | Target: {math.degrees(target_pos):+6.1f}° | Tau: {motor.tau:+4.2f} Nm", end="", flush=True)
            time.sleep(0.01)

        print(f"\n[OK] Reached target: {math.degrees(motor.pos):+.1f}°")
        print("Actively holding position for 2 seconds...")
        t_hold = time.time()
        while time.time() - t_hold < 2.0:
            controller.control_mit(motor, kp=kp, kd=kd, q=target_pos, dq=0.0, tau=0.0)
            time.sleep(0.02)

    finally:
        controller.disable(motor, mode_offset=0x000)
        controller.close()
        print("[Done] Motor safely disabled.")

if __name__ == "__main__":
    main()

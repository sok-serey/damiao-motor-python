"""
Example 01: Monitor DaMiao Motor Telemetry
Safely reads position, velocity, torque, temperature, and status without moving the motor.
"""

import time
import sys
import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from dm_motor import DamiaoController, DamiaoMotor

def main():
    motor_id = 0x08
    controller = DamiaoController(bitrate=1000000)
    motor = DamiaoMotor(can_id=motor_id)

    print(f"Monitoring Motor 0x{motor_id:02X}. Rotate shaft by hand. Press Ctrl+C to stop.\n")
    try:
        while True:
            if controller.query_status(motor):
                print(
                    f"\rAngle: {motor.pos_deg:+7.1f}° ({motor.pos:+6.3f} rad) | "
                    f"Speed: {motor.vel:+5.2f} rad/s ({motor.vel_rpm:+6.1f} rpm) | "
                    f"Torque: {motor.tau:+5.2f} Nm | "
                    f"MOS: {motor.t_mos}°C | Rotor: {motor.t_rotor}°C | [{motor.status_str}]",
                    end="",
                    flush=True
                )
            time.sleep(0.04)
    except KeyboardInterrupt:
        print("\nMonitoring stopped.")
    finally:
        controller.close()

if __name__ == "__main__":
    main()

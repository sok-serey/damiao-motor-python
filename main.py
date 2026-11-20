"""
DaMiao (DM) Motor Interactive Control CLI Tool
"""

import sys
import time
import math
import signal
import threading

from dm_motor import (
    DamiaoController, DamiaoMotor, format_status, limit_val,
    ModeOffset, ControlModeCode
)


def parse_velocity_input(user_str: str, default: float = 1.5) -> float:
    s = user_str.strip().lower()
    if not s:
        return default
    try:
        if s.endswith("rpm"):
            val = float(s[:-3].strip())
            return val * 2.0 * math.pi / 60.0
        elif s.endswith("deg/s") or s.endswith("deg") or s.endswith("d/s"):
            val_str = s.replace("deg/s", "").replace("deg", "").replace("d/s", "").strip()
            return math.radians(float(val_str))
        elif s.endswith("rad/s") or s.endswith("rad"):
            val_str = s.replace("rad/s", "").replace("rad", "").strip()
            return float(val_str)
        else:
            return float(s)
    except ValueError:
        print(f"[Warning] Invalid velocity '{user_str}', using default {default} rad/s")
        return default


def parse_angle_input(user_str: str, default: float = 90.0) -> float:
    s = user_str.strip().lower()
    if not s:
        return math.radians(default)
    try:
        if "rad" in s:
            val_str = s.replace("rad", "").strip()
            return float(val_str)
        else:
            val_str = s.replace("deg", "").replace("°", "").replace("d", "").strip()
            return math.radians(float(val_str))
    except ValueError:
        print(f"[Warning] Invalid angle '{user_str}', using default {default}°")
        return math.radians(default)


def live_monitor(controller: DamiaoController, motor: DamiaoMotor):
    print(f"\n--- Live Telemetry for Motor 0x{motor.can_id:02X} (Press Ctrl+C to Stop) ---")
    print("Rotate the motor shaft by hand to watch telemetry:\n")
    try:
        while True:
            controller.query_status(motor)
            deg = math.degrees(motor.pos)
            status_label = format_status(motor.error_code)
            print(
                f"\rPos: {motor.pos:+7.3f} rad ({deg:+7.1f}°) | "
                f"Vel: {motor.vel:+6.2f} rad/s ({motor.vel*60/(2*math.pi):+6.1f} rpm) | "
                f"Tau: {motor.tau:+6.2f} Nm | "
                f"MOS: {motor.t_mos:2d}°C | Rotor: {motor.t_rotor:2d}°C | [{status_label}]",
                end="",
                flush=True
            )
            time.sleep(0.04)
    except KeyboardInterrupt:
        print("\n[Stopped monitoring]")


def input_velocity_mode(controller: DamiaoController, motor: DamiaoMotor):
    print(f"\n=== Custom Velocity Control (Motor 0x{motor.can_id:02X}) ===")
    print("Examples: '1.5' (rad/s), '-2.0 rad/s', '10 rpm', '90 deg/s'")
    val_str = input("Enter desired velocity [default: 1.5 rad/s]: ").strip()
    target_vel = parse_velocity_input(val_str, default=1.5)

    dur_str = input("Enter duration in seconds (0 = continuous until Enter/Ctrl+C) [default: 3.0]: ").strip()
    try:
        duration = float(dur_str) if dur_str else 3.0
    except ValueError:
        duration = 3.0

    target_rpm = target_vel * 60.0 / (2.0 * math.pi)
    target_deg = math.degrees(target_vel)
    print(f"\nTarget: {target_vel:+.3f} rad/s ({target_deg:+.1f} °/s, {target_rpm:+.1f} RPM)")
    if duration > 0:
        print(f"Duration: {duration:.1f} seconds")
    else:
        print("Duration: Continuous (Press Enter to stop)")

    input("Press Enter to START... (keep hands clear of motor shaft)")

    stop_requested = threading.Event()

    def wait_for_enter():
        try:
            input()
            stop_requested.set()
        except Exception:
            pass

    if duration == 0:
        threading.Thread(target=wait_for_enter, daemon=True).start()

    try:
        print("Switching motor to VEL mode (0x200)...")
        controller.switch_control_mode(motor, mode_code=ControlModeCode.VEL)
        time.sleep(0.05)
        print("Enabling motor...")
        controller.enable(motor, mode_offset=ModeOffset.VEL)
        time.sleep(0.15)

        t_start = time.time()
        while not stop_requested.is_set():
            now = time.time()
            elapsed = now - t_start

            if duration > 0 and elapsed >= duration:
                break

            controller.control_vel(motor, target_vel)

            deg = math.degrees(motor.pos)
            rem_str = f"Remaining: {max(0.0, duration - elapsed):.1f}s" if duration > 0 else "Press Enter to STOP"
            print(
                f"\r[Spinning] Vel: {motor.vel:+6.2f} rad/s ({motor.vel*60/(2*math.pi):+5.1f} rpm) | "
                f"Pos: {motor.pos:+6.2f} rad ({deg:+6.1f}°) | Tau: {motor.tau:+5.2f} Nm | {rem_str}  ",
                end="",
                flush=True
            )
            time.sleep(0.02)

        print("\nStopping motor smoothly...")
        controller.control_vel(motor, 0.0)
        time.sleep(0.3)

    except KeyboardInterrupt:
        print("\n[Interrupted]")
    finally:
        print("Disabling motor...")
        controller.disable(motor, mode_offset=ModeOffset.VEL)
        print("[Done] Motor disabled safely.")


def input_position_mode(controller: DamiaoController, motor: DamiaoMotor):
    print(f"\n=== Custom Position Control (Motor 0x{motor.can_id:02X}) ===")
    controller.query_status(motor)
    start_pos_rad = motor.pos
    start_pos_deg = math.degrees(start_pos_rad)
    print(f"Current Motor Position: {start_pos_rad:+.3f} rad ({start_pos_deg:+.1f}°)")

    print("\nMove Type:")
    print("  [1] Relative move (e.g. +90°, -180°, +1.5 rad from current position)")
    print("  [2] Absolute move (e.g. 0°, 90°, -45°, 3.14 rad)")
    mode_choice = input("Select [1/2, default 1]: ").strip()
    is_relative = mode_choice != "2"

    example_prompt = "+90 deg or +1.5 rad" if is_relative else "0 deg or 90 deg"
    angle_str = input(f"Enter target angle ({example_prompt}) [default: 90 deg]: ").strip()
    target_angle_rad = parse_angle_input(angle_str, default=90.0)

    if is_relative:
        final_target_rad = start_pos_rad + target_angle_rad
    else:
        final_target_rad = target_angle_rad

    vel_str = input("Enter max velocity in rad/s [default: 2.0 rad/s]: ").strip()
    max_vel = parse_velocity_input(vel_str, default=2.0)

    delta_deg = math.degrees(final_target_rad - start_pos_rad)
    target_deg = math.degrees(final_target_rad)

    if abs(final_target_rad) > motor.p_max:
        print(f"\n[Warning] Target ({final_target_rad:+.2f} rad) exceeds motor encoder range (±{motor.p_max:.1f} rad / ±{math.degrees(motor.p_max):.0f}°).")
        print("Tip: Use Option [6] to Set ZERO to reset reference angle before large moves.")

    print("\nControl Method:")
    print("  [1] Smooth MIT Mode (Recommended: S-curve trajectory + active holding, MoveIt style)")
    print("  [2] Onboard POS_VEL Mode (Motor internal trajectory, CAN ID 0x108)")
    print("  [3] Onboard POS_FORCE Mode (Motor force-pos, CAN ID 0x308)")
    method_choice = input("Select Method [1/2/3, default 1]: ").strip()

    print("\n" + "-" * 55)
    print(f"Start Position:  {start_pos_rad:+.3f} rad ({start_pos_deg:+.1f}°)")
    print(f"Target Position: {final_target_rad:+.3f} rad ({target_deg:+.1f}°)")
    print(f"Travel Delta:    {final_target_rad - start_pos_rad:+.3f} rad ({delta_deg:+.1f}°)")
    print(f"Max Velocity:    {max_vel:.2f} rad/s ({math.degrees(max_vel):.1f} °/s)")
    print("-" * 55)

    input("Press Enter to START move... ")

    if method_choice == "2":
        try:
            print("Configuring POS_VEL mode (RID 10 = 2)...")
            controller.switch_control_mode(motor, mode_code=ControlModeCode.POS_VEL)
            time.sleep(0.05)
            print("Enabling on CAN ID 0x108...")
            controller.enable(motor, mode_offset=ModeOffset.POS_VEL)
            time.sleep(0.15)

            print("Sending target position...")
            t_start = time.time()
            timeout = max(5.0, abs(final_target_rad - start_pos_rad) / max_vel * 3.0 + 2.0)

            while time.time() - t_start < timeout:
                controller.control_pos_vel(motor, final_target_rad, max_vel)
                err_deg = math.degrees(final_target_rad - motor.pos)
                cur_deg = math.degrees(motor.pos)
                print(
                    f"\r[POS_VEL] Current: {cur_deg:+6.1f}° | Target: {target_deg:+6.1f}° | Err: {err_deg:+5.1f}° | Vel: {motor.vel:+5.2f} rad/s  ",
                    end="",
                    flush=True
                )
                if abs(final_target_rad - motor.pos) < 0.04 and abs(motor.vel) < 0.2:
                    print(f"\n[OK] Target reached! Final Error: {err_deg:+.2f}°")
                    break
                time.sleep(0.02)

            input("\nPress Enter to release and disable motor...")
        finally:
            controller.disable(motor, mode_offset=ModeOffset.POS_VEL)
            print("[Done] Motor disabled safely.")

    elif method_choice == "3":
        try:
            print("Configuring POS_FORCE mode (RID 10 = 4)...")
            controller.switch_control_mode(motor, mode_code=ControlModeCode.POS_FORCE)
            time.sleep(0.05)
            print("Enabling on CAN ID 0x308...")
            controller.enable(motor, mode_offset=ModeOffset.POS_FORCE)
            time.sleep(0.15)

            t_start = time.time()
            timeout = max(5.0, abs(final_target_rad - start_pos_rad) / max_vel * 3.0 + 2.0)
            while time.time() - t_start < timeout:
                controller.control_pos_force(motor, final_target_rad, max_vel, 2.0)
                err_deg = math.degrees(final_target_rad - motor.pos)
                cur_deg = math.degrees(motor.pos)
                print(
                    f"\r[POS_FORCE] Current: {cur_deg:+6.1f}° | Target: {target_deg:+6.1f}° | Err: {err_deg:+5.1f}° | Vel: {motor.vel:+5.2f} rad/s  ",
                    end="",
                    flush=True
                )
                if abs(final_target_rad - motor.pos) < 0.04 and abs(motor.vel) < 0.2:
                    print(f"\n[OK] Target reached! Final Error: {err_deg:+.2f}°")
                    break
                time.sleep(0.02)

            input("\nPress Enter to release and disable motor...")
        finally:
            controller.disable(motor, mode_offset=ModeOffset.POS_FORCE)
            print("[Done] Motor disabled safely.")

    else:
        try:
            print("Switching to MIT mode (RID 10 = 1)...")
            controller.switch_control_mode(motor, mode_code=ControlModeCode.MIT)
            time.sleep(0.05)
            print("Enabling motor in MIT mode...")
            controller.enable(motor, mode_offset=ModeOffset.MIT)
            time.sleep(0.15)

            delta = final_target_rad - start_pos_rad
            total_duration = max(1.0, abs(delta) / max_vel * 1.5)
            print(f"Executing smooth trajectory ({total_duration:.2f}s)...")

            kp = 25.0
            kd = 1.2
            t_start = time.time()

            while True:
                elapsed = time.time() - t_start
                if elapsed >= total_duration:
                    break

                s = elapsed / total_duration
                poly = 3.0 * (s ** 2) - 2.0 * (s ** 3)
                d_poly = 6.0 * s * (1.0 - s) / total_duration

                q_cmd = start_pos_rad + delta * poly
                dq_cmd = delta * d_poly

                controller.control_mit(motor, kp=kp, kd=kd, q=q_cmd, dq=dq_cmd, tau=0.0)

                cur_deg = math.degrees(motor.pos)
                cmd_deg = math.degrees(q_cmd)
                err_deg = math.degrees(final_target_rad - motor.pos)
                print(
                    f"\r[MIT Track] Pos: {cur_deg:+6.1f}° | Cmd: {cmd_deg:+6.1f}° | Err: {err_deg:+5.1f}° | Tau: {motor.tau:+5.2f} Nm  ",
                    end="",
                    flush=True
                )
                time.sleep(0.01)

            print(f"\n[OK] Motion complete! Reached {math.degrees(motor.pos):+.1f}° (Target: {target_deg:+.1f}°)")
            print("Holding target position actively. Press Enter to release and disable motor...")

            stop_hold = threading.Event()

            def wait_enter():
                try:
                    input()
                    stop_hold.set()
                except Exception:
                    pass

            threading.Thread(target=wait_enter, daemon=True).start()

            while not stop_hold.is_set():
                controller.control_mit(motor, kp=kp, kd=kd, q=final_target_rad, dq=0.0, tau=0.0)
                time.sleep(0.02)

        except KeyboardInterrupt:
            print("\n[Interrupted]")
        finally:
            print("Disabling motor...")
            controller.disable(motor, mode_offset=ModeOffset.MIT)
            print("[Done] Motor disabled safely.")


def interactive_live_jog(controller: DamiaoController, motor: DamiaoMotor):
    print(f"\n=== Live Interactive Console (Motor 0x{motor.can_id:02X}) ===")
    print("Commands:")
    print("  v <speed>    : Set velocity in rad/s, rpm, or deg/s (e.g. 'v 2.0', 'v -10 rpm', 'v 0')")
    print("  p <angle>    : Move to absolute angle (e.g. 'p 90 deg', 'p 0 deg', 'p 3.14 rad')")
    print("  r <angle>    : Move relative angle (e.g. 'r +45 deg', 'r -90 deg')")
    print("  zero         : Calibrate current position as 0 (0xFE)")
    print("  stop         : Stop motion immediately")
    print("  q            : Quit and disable motor")
    print("-" * 55)

    input("Press Enter to ENABLE motor and start interactive session... ")

    try:
        controller.switch_control_mode(motor, mode_code=ControlModeCode.MIT)
        time.sleep(0.05)
        controller.enable(motor, mode_offset=ModeOffset.MIT)
        time.sleep(0.15)
        print("[OK] Motor ENABLED (MIT Mode). Type commands below:\n")

        target_q = motor.pos
        kp = 25.0
        kd = 1.2

        while True:
            controller.query_status(motor)
            cur_deg = math.degrees(motor.pos)
            cmd_str = input(f"[Pos: {cur_deg:+6.1f}°, Tau: {motor.tau:+4.2f}Nm] >> ").strip()
            if not cmd_str:
                continue

            parts = cmd_str.split(maxsplit=1)
            action = parts[0].lower()
            arg = parts[1] if len(parts) > 1 else ""

            if action in ("q", "quit", "exit"):
                break
            elif action == "stop":
                target_q = motor.pos
                controller.control_mit(motor, kp=kp, kd=kd, q=target_q, dq=0.0, tau=0.0)
                print("Motor holding current position.")
            elif action == "zero":
                controller.set_zero(motor)
                target_q = 0.0
                print("Zero position set.")
            elif action == "v":
                if not arg:
                    print("Usage: v <velocity> (e.g. v 1.5, v -10 rpm, v 0)")
                    continue
                v = parse_velocity_input(arg, default=0.0)
                print(f"Running at {v:+.2f} rad/s ({math.degrees(v):+.1f} °/s) for 2 seconds...")
                t0 = time.time()
                while time.time() - t0 < 2.0:
                    target_q = motor.pos + v * 0.02
                    controller.control_mit(motor, kp=5.0, kd=1.5, q=target_q, dq=v, tau=0.0)
                    time.sleep(0.02)
                target_q = motor.pos
            elif action in ("p", "r"):
                if not arg:
                    print(f"Usage: {action} <angle> (e.g. {action} 90 deg, {action} -45 deg)")
                    continue
                angle_rad = parse_angle_input(arg, default=0.0)
                if action == "r":
                    final_q = motor.pos + angle_rad
                else:
                    final_q = angle_rad

                start_q = motor.pos
                delta = final_q - start_q
                dur = max(0.8, abs(delta) / 2.5 * 1.5)
                print(f"Moving to {math.degrees(final_q):+.1f}°...")

                t0 = time.time()
                while True:
                    el = time.time() - t0
                    if el >= dur:
                        break
                    s = el / dur
                    poly = 3.0 * (s**2) - 2.0 * (s**3)
                    dpoly = 6.0 * s * (1.0 - s) / dur
                    q_now = start_q + delta * poly
                    dq_now = delta * dpoly
                    controller.control_mit(motor, kp=kp, kd=kd, q=q_now, dq=dq_now, tau=0.0)
                    time.sleep(0.01)

                target_q = final_q
                controller.control_mit(motor, kp=kp, kd=kd, q=target_q, dq=0.0, tau=0.0)
                print(f"Arrived at {math.degrees(motor.pos):+.1f}°")
            else:
                print("Unknown command. Valid: v <speed>, p <angle>, r <angle>, stop, zero, q")

    except KeyboardInterrupt:
        print("\n[Interrupted]")
    finally:
        print("Disabling motor...")
        controller.disable_all_modes(motor)
        print("[Done] Motor disabled safely.")


def test_mit_damping(controller: DamiaoController, motor: DamiaoMotor):
    print(f"\n--- MIT Mode Damping Test (Motor 0x{motor.can_id:02X}) ---")
    kd_str = input("Enter virtual damping Kd (0.5 to 3.0) [default: 1.0]: ").strip()
    try:
        kd = float(kd_str) if kd_str else 1.0
    except ValueError:
        kd = 1.0

    print(f"Motor will be enabled with virtual damping (Kp=0, Kd={kd:.2f}).")
    print("Turn the shaft by hand: you will feel smooth viscous fluid-like resistance.")
    input("Press Enter to start (Ctrl+C to stop)... ")

    try:
        controller.switch_control_mode(motor, mode_code=ControlModeCode.MIT)
        time.sleep(0.05)
        controller.enable(motor, mode_offset=ModeOffset.MIT)
        print("Running damping mode. Press Ctrl+C to exit.\n")
        while True:
            controller.control_mit(motor, kp=0.0, kd=kd, q=0.0, dq=0.0, tau=0.0)
            deg = math.degrees(motor.pos)
            print(
                f"\rShaft Angle: {deg:+7.1f}° | Speed: {motor.vel:+6.2f} rad/s | Damping Torque: {motor.tau:+5.2f} Nm  ",
                end="",
                flush=True
            )
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        controller.disable_all_modes(motor)
        print("[Done] Motor disabled safely.")


def main():
    print("=" * 65)
    print("   DaMiao DM-J4310 Motor Control (candleLight USB-to-CAN)")
    print("=" * 65)

    try:
        controller = DamiaoController(bitrate=1000000)
    except Exception:
        print("Ensure candleLight adapter is plugged in and drivers are installed.")
        return

    # Default motor (CAN ID 0x08, Master ID 0x18)
    motor = DamiaoMotor(can_id=0x08, master_id=0x18)

    # Initial ping
    if controller.query_status(motor):
        print(f"[OK] Motor 0x{motor.can_id:02X} detected! Current Angle: {motor.pos_deg:+.1f}°")
    else:
        print(f"[Warning] Motor 0x{motor.can_id:02X} did not respond to initial ping.")

    def cleanup_and_exit(sig=None, frame=None):
        print("\nSafely disabling motor before exit...")
        try:
            controller.disable_all_modes(motor)
            controller.close()
        except Exception:
            pass
        sys.exit(0)

    signal.signal(signal.SIGINT, cleanup_and_exit)

    while True:
        print("\n" + "=" * 45)
        print(f"Target Motor: 0x{motor.can_id:02X} (Master: 0x{motor.master_id:03X})")
        print("=" * 45)
        print("  [1] Live Monitor Telemetry (Safe, view angle/temp)")
        print("  [2] Custom Velocity Control (Enter target speed & duration)")
        print("  [3] Custom Position Control (Move to desired angle/rad)")
        print("  [4] Interactive Live Console (Enter v/p/r commands on the fly)")
        print("  [5] MIT Virtual Damping Mode (Feel resistance by hand)")
        print("  [6] Set Current Position as ZERO (0xFE)")
        print("  [7] Scan CAN Bus for all motors")
        print("  [8] Change Target Motor CAN ID")
        print("  [0] Exit")
        print("=" * 45)

        choice = input("Enter choice [0-8]: ").strip()

        if choice == "1":
            live_monitor(controller, motor)
        elif choice == "2":
            input_velocity_mode(controller, motor)
        elif choice == "3":
            input_position_mode(controller, motor)
        elif choice == "4":
            interactive_live_jog(controller, motor)
        elif choice == "5":
            test_mit_damping(controller, motor)
        elif choice == "6":
            confirm = input(f"Set ZERO on motor 0x{motor.can_id:02X}? [y/N]: ").strip().lower()
            if confirm == 'y':
                controller.set_zero(motor)
                print("[OK] Zero position calibrated.")
        elif choice == "7":
            motors = controller.scan_bus(16)
            print("\n--- Discovered Motors ---")
            for m in motors:
                print(f"  [Found] CAN ID: 0x{m.can_id:02X} | Master: 0x{m.master_id:03X} | Angle: {m.pos_deg:+.1f}°")
            if not motors:
                print("  No motors detected on bus.")
        elif choice == "8":
            new_id_str = input("Enter new CAN ID (e.g. 0x01 or 8): ").strip()
            try:
                new_id = int(new_id_str, 16) if new_id_str.startswith("0x") else int(new_id_str)
                motor.can_id = new_id
                print(f"[OK] Target Motor CAN ID set to 0x{motor.can_id:02X}")
                controller.query_status(motor)
            except ValueError:
                print("[Error] Invalid ID format.")
        elif choice == "0":
            cleanup_and_exit()
        else:
            print("[Invalid] Please choose an option from 0 to 8.")


if __name__ == "__main__":
    main()

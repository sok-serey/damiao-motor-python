# DaMiao (DM) Motor Control via candleLight USB-to-CAN

A clean, modular Python driver and interactive testing tool for **DaMiao (DM4310, DM4340, DM6006, etc.) brushless motors** using open-source **candleLight USB-to-CAN adapters** (`gs_usb` / `python-can`).

Works out-of-the-box on both **Windows** and **Linux**.

---

## 🛠️ Hardware Setup & Wiring

![Hardware Setup](docs/hardware_setup.jpg)

### Required Hardware
1. **DaMiao Motor:** e.g., DM4310-48V, DM4310-24V, DM4340, etc.
2. **DC Power Supply:** Set to the rated voltage (e.g., 24V or 48V, as shown above ~47.0V).
3. **Power Adapter Board:** Distributes DC power (XT30) and CAN communication to the motor.
4. **USB-to-CAN Adapter:** **candleLight USB-to-CAN adapter** (VID: `0x1D50`, PID: `0x606F`).
5. **Cabling:**
   * **Power:** XT30 cable from Power Supply $\rightarrow$ Adapter Board.
   * **Motor Cable:** 4-wire bundle (Power +/- and CAN_H / CAN_L) $\rightarrow$ Motor.
   * **CAN Signal:** 2-pin GH1.25 cable from Adapter Board $\rightarrow$ candleLight adapter.
   * **PC Connection:** USB Type-C cable from candleLight $\rightarrow$ Computer.

---

## 📂 Repository Structure

```text
DM-J4310/
├── dm_motor/                      # Reusable core Python package
│   ├── __init__.py                # Package exports
│   ├── constants.py               # CAN offsets, status codes, limits
│   ├── motor.py                   # DamiaoMotor model & telemetry decoder
│   └── controller.py              # DamiaoController CAN driver (gs_usb)
├── examples/                      # Minimal, clean usage examples
│   ├── 01_monitor_telemetry.py    # Read angle, speed, torque & temp
│   ├── 02_velocity_control.py     # Velocity mode rotation
│   └── 03_position_control.py     # Smooth S-curve position tracking
├── docs/
│   └── hardware_setup.jpg         # Wiring diagram photo
├── main.py                        # Main interactive CLI tool
├── test_dm_motor.py               # Backward-compatible entrypoint
├── requirements.txt               # Dependencies
├── .gitignore                     # Git ignore rules
├── libusb-1.0.dll                 # Windows USB library
└── README.md                      # Documentation
```

---

## ✨ Features

* **Modular Python Package:** Import `DamiaoController` and `DamiaoMotor` directly into your own scripts or ROS 2 nodes:
  ```python
  from dm_motor import DamiaoController, DamiaoMotor
  ```
* **Multi-Mode Support:**
  * **Smooth MIT Mode:** Compliant S-curve trajectory tracking with active spring-damper holding ($K_p, K_d$).
  * **Velocity Mode:** Constant speed rotation with customizable duration or continuous run.
  * **Onboard POS_VEL & POS_FORCE Mode:** Direct commands to the motor's internal trajectory generator.
  * **MIT Virtual Damping:** Pure viscous resistance ($K_d$) for haptic feedback and lead-through teaching.
* **Live Real-time Telemetry:** Reads angle (deg/rad), velocity (rad/s, RPM), torque (Nm), temperatures (MOS & coil), and status codes.
* **Self-Healing Windows Integration:** Automatically discovers or restores `libusb-1.0.dll` to prevent `No backend available` errors on Windows.
* **Interactive CLI Tool & Standalone Examples:** Menu-driven testing tool (`main.py`) plus clean standalone scripts in `examples/`.

---

## 🚀 Quick Start

### 1. Installation

Clone this repository and install the dependencies:

```bash
git clone https://github.com/sokserey215/DM-J4310.git
cd DM-J4310
pip install -r requirements.txt
```

> **Windows Users:** `libusb-1.0.dll` is included in the root directory. If missing, the library automatically restores it from your installed Python packages on startup.

---

### 2. Interactive CLI Tool

Launch the main interactive menu:

```bash
python main.py
```
*(or `python test_dm_motor.py`)*

#### Menu Options
```text
=============================================
Target Motor: 0x08 (Master: 0x018)
=============================================
  [1] Live Monitor Telemetry (Safe, view angle/temp)
  [2] Custom Velocity Control (Enter target speed & duration)
  [3] Custom Position Control (Move to desired angle/rad)
  [4] Interactive Live Console (Enter v/p/r commands on the fly)
  [5] MIT Virtual Damping Mode (Feel resistance by hand)
  [6] Set Current Position as ZERO (0xFE)
  [7] Scan CAN Bus for all motors
  [8] Change Target Motor CAN ID
  [0] Exit
=============================================
```

* **Option `[1]` (Monitor):** Safe read-only mode. Rotate the shaft by hand to watch angles and temperatures in real time.
* **Option `[2]` (Velocity):** Enter speed in `rad/s`, `rpm`, or `deg/s` (e.g. `2.0 rad/s`, `15 rpm`).
* **Option `[3]` (Position):** Enter relative move (`+90 deg`) or absolute target (`0 deg`), choose velocity limit, and watch it smoothly move and hold.
* **Option `[4]` (Live Console):** Type commands on the fly:
  * `v 2.0` — Spin at 2.0 rad/s
  * `p 90 deg` — Go to absolute 90°
  * `r -45 deg` — Step relative -45°
  * `stop` — Stop and hold
  * `zero` — Calibrate current position as 0.0°
  * `q` — Quit and safely disable motor

---

## 📁 Modular Examples

Standalone scripts are located in `examples/`:

### 1. Monitor Telemetry
```bash
python examples/01_monitor_telemetry.py
```

### 2. Velocity Control
```bash
python examples/02_velocity_control.py
```

### 3. Smooth MIT Position Control
```bash
python examples/03_position_control.py
```

---

## 💻 Python Library Usage

```python
from dm_motor import DamiaoController, DamiaoMotor

# Initialize CAN bus via candleLight adapter
controller = DamiaoController(bitrate=1000000)
motor = DamiaoMotor(can_id=0x08)

# Read telemetry
if controller.query_status(motor):
    print(f"Current Angle: {motor.pos_deg:+.1f}°, Status: {motor.status_str}")

# Move motor to target position using MIT impedance control
controller.enable(motor)
controller.control_mit(motor, kp=25.0, kd=1.2, q=1.57, dq=0.0, tau=0.0)

# Always disable when done
controller.disable(motor)
controller.close()
```

---

## 📡 DaMiao CAN Protocol Reference

### CAN ID Offsets
DaMiao motors use specific CAN ID offsets for commands:

| Mode | Register Code (`RID = 10`) | Command & Enable CAN ID | Data Format |
| :--- | :---: | :--- | :--- |
| **MIT Mode** | `1` | `0x000 + CAN_ID` | `[q, dq, kp, kd, tau]` (Packed bitfield) |
| **POS_VEL Mode** | `2` | `0x100 + CAN_ID` | `[float pos, float vel]` |
| **VEL Mode** | `3` | `0x200 + CAN_ID` | `[float vel, 0, 0, 0, 0]` |
| **POS_FORCE Mode** | `4` | `0x300 + CAN_ID` | `[float pos, uint16 vel, uint16 torque]` |

* **Enable Command:** Send `[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]` to `CAN_ID + Offset`.
* **Disable Command:** Send `[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]` to `CAN_ID + Offset`.
* **Zero Position:** Send `[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE]` to `CAN_ID`.

### Status & Fault Code Table (`data[0] >> 4`)
| Code | Label | Meaning |
| :---: | :--- | :--- |
| **`0`** | `DISABLED` | Motor is unpowered / disabled (Red LED) |
| **`1`** | `ENABLED` | **Motor is enabled and operating normally (Green LED)** |
| **`8`** | `OVERVOLT` | Supply voltage exceeds maximum rating |
| **`9`** | `UNDERVOLT` | Supply voltage below minimum operating limit |
| **`A`** | `OVERCURRENT`| Phase current exceeded protection threshold |
| **`B`** | `MOS_OVERTEMP`| Driver board MOSFET temperature too high |
| **`C`** | `COIL_OVERTEMP`| Stator winding temperature too high |
| **`D`** | `COMM_TIMEOUT`| Communication heartbeat lost |
| **`E`** | `OVERLOAD` | Motor stalled or excessive load duration |

---

## ⚠️ Safety Notes

1. **Secure the Motor:** Always mount or firmly secure the motor stator before running velocity or position commands.
2. **Current Limits:** Set current limit on your bench power supply (e.g. 1.0A - 2.0A) when testing for the first time.
3. **MIT Mode Encoder Boundary:** In MIT mode, the multi-turn range is $\pm 12.5\text{ rad}$ ($\approx \pm 716^\circ$). Run **Option `[6] Set Zero`** before executing large moves to prevent reaching the encoder limits.
4. **Emergency Stop:** Press `Ctrl+C` at any time; the driver will immediately broadcast `0xFD` (Disable) frames across all offsets.

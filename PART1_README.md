#  Aerial Cleaning Drone

A quadcopter-mounted robotic cleaning arm system built on the DJI F450 frame, featuring 3-DOF servo-driven arm mechanics, ESP32 microcontroller firmware integration, and a PyQt5 desktop GUI for real-time serial control.

---

## 📋 Table of Contents

- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Hardware](#hardware)
  - [Drone Frame (F450)](#drone-frame-f450)
  - [Robotic Arm](#robotic-arm)
  - [Electronics](#electronics)
- [CAD Design](#cad-design)
  - [Custom Parts](#custom-parts)
  - [Component Models](#component-models)
  - [STL Files (3D Printing)](#stl-files-3d-printing)
- [Software](#software)
  - [GUI Overview](#gui-overview)
  - [Serial Protocol](#serial-protocol)
  - [Operating Modes](#operating-modes)
  - [Class Reference](#class-reference)
- [Installation & Setup](#installation--setup)
- [Usage](#usage)
- [Project Structure](#project-structure)

---

## Overview

This project develops an **aerial cleaning platform** — a drone equipped with a 3-axis robotic arm capable of performing contact-based cleaning operations on surfaces such as solar panels, windows, or building facades.

The system is split into three layers:
1. **Mechanical** — SolidWorks-designed custom arm mounted on a DJI F450 quadcopter frame
2. **Firmware** — ESP32 microcontroller receives serial commands, drives servos via a PCA9685 I²C PWM driver, and controls the DC brush motor
3. **Ground Control** — PyQt5 desktop GUI communicates with the ESP32 over USB serial at 115200 baud

### Gallery

| Final Assembly | Robotic Arm | Open Position | Closed Position |
|:-:|:-:|:-:|:-:|
| ![Final Assembly](Images/Final%20Assembly%201.png) | ![Robotic Arm](Images/Robotic%20Arm.png) | ![Open](Images/Open%20position.png) | ![Closed](Images/Closed%20position.png) |

---

## System Architecture

```
┌─────────────────────────────────────────────┐
│             Ground Control PC               │
│  ┌─────────────────────────────────────┐    │
│  │         gui.py  (PyQt5 GUI)         │    │
│  │  - 3× servo sliders (0–180°)        │    │
│  │  - Motor ON/OFF toggle              │    │
│  │  - REST / READY presets             │    │
│  │  - Live telemetry feedback cards    │    │
│  └──────────────┬──────────────────────┘    │
└─────────────────│───────────────────────────┘
                  │ USB Serial (115200 baud)
                  │ CSV packets @ ~10 Hz
                  ▼
┌─────────────────────────────────────────────┐
│           ESP32 Microcontroller             │
│  - Parses: servo1,servo2,servo3,            │
│            motor_state,mode\n               │
│  - Sends I²C commands to PCA9685           │
│  - Controls DC motor via GPIO               │
│  - Echoes back current state                │
└──────┬──────────────────────┬───────────────┘
       │ I²C                  │ GPIO
       ▼                      ▼
┌─────────────────┐   ┌───────────────────────┐
│  PCA9685        │   │  DC Brush Motor        │
│  16-ch PWM      │   │  (End Effector /       │
│  Servo Driver   │   │   Cleaning Head)       │
└──────┬──────────┘   └───────────────────────┘
       │ PWM (×3)
       ├──────────────────────────────────────┐
       │                                      │
       ▼                                      ▼
┌──────────────────────┐     ┌────────────────────────┐
│  MG996R × 2          │     │  DS3235                │
│  Base + Elbow joints │     │  Shoulder joint        │
│  (High-torque)       │     │  (35kg·cm coreless)    │
└──────────────────────┘     └────────────────────────┘

       Power Path
       ──────────
  2S3P Li-Ion Custom Battery
       │
       ▼
  10A Buck Converter (→ 5V output)
       │
       ├──► ESP32
       ├──► PCA9685
       └──► Servos (MG996R × 2, DS3235)
```

---

## Hardware

### Drone Frame (F450)

The base platform is the **DJI F450** quadcopter frame — a lightweight 450mm wheelbase design with four arms.

| Component | Specification |
|---|---|
| Frame | DJI F450 |
| Wheelbase | 450 mm |
| Propellers | 10×4.5 inch |
| Motors | 4× brushless (A2212 model) |

### Robotic Arm

The cleaning arm attaches beneath the drone frame and consists of custom-designed parts actuated by servo motors controlled via the PCA9685 PWM driver.

| Joint | Servo | Torque | Function |
|---|---|---|---|
| Base | MG996R | 9.4 kg·cm | Rotates the full arm assembly |
| Elbow | MG996R | 9.4 kg·cm | Extends / retracts lower arm link |
| Shoulder | DS3235 | 35 kg·cm | Lifts the arm — highest load joint |
| End Effector | DC Brush Motor | — | Spinning cleaning head (brush) |

**REST position:** S1=90°, S2=0°, S3=90° — arm folded, motor OFF  
**READY position:** S1=90°, S2=45°, S3=0° — arm deployed, motor ON

### Electronics

| Component | Model | Role |
|---|---|---|
| Microcontroller | ESP32 | Main controller; receives serial commands, drives PCA9685 over I²C, controls DC motor via GPIO |
| PWM Servo Driver | PCA9685 | 16-channel I²C PWM driver; generates PWM signals for all 3 servos |
| Servo — Base | MG996R | High-torque metal gear servo; base rotation |
| Servo — Elbow | MG996R | High-torque metal gear servo; elbow extension |
| Servo — Shoulder | DS3235 | 35 kg·cm coreless servo; highest-load shoulder joint |
| End Effector Motor | DC Brush Motor | Spinning cleaning brush at the arm tip |
| Power Supply | 10A Buck Converter | Steps down battery voltage to regulated 5V for ESP32, PCA9685, and servos |
| Battery | 2S3P Li-Ion (custom) | Main power source; 2 cells in series × 3 parallel |
| Serial Bridge | USB-UART | Communication between PC GUI and ESP32 at 115200 baud |

#### Power Budget (estimated)

| Load | Current Draw |
|---|---|
| ESP32 | ~240 mA peak |
| PCA9685 | ~10 mA |
| MG996R × 2 | ~1–2.5 A peak per servo under load |
| DS3235 | ~2 A peak under load |
| DC Brush Motor | TBD |
| **Buck Converter Rating** | **10 A @ 5V** |

---

## CAD Design

All mechanical design files are in **SolidWorks** format (`.SLDPRT` / `.SLDASM`). STL exports are provided for 3D printing.

### Custom Parts

Located in `CAD Files/Part Files/`:

| File | Description |
|---|---|
| `Arm 1.SLDPRT` | Primary arm link — upper segment |
| `Arm 2.SLDPRT` | Secondary arm link — lower segment |
| `Circular Base Below.SLDPRT` | Circular mounting base attached under drone frame |
| `Rotating Waste.SLDPRT` | Rotating cleaning head / waste collection mechanism |

**Assembly:** `CAD Files/Assembly Files/Assembly_arm_base_below.SLDASM`

### Component Models

Located in `CAD Files/Component Files/`:

| File | Description |
|---|---|
| `Servo MG996R.SLDPRT` | High-torque standard servo (arm elevation) |
| `Servo Micro.SLDPRT` | Micro servo (end-effector) |
| `Microservo horn.SLDPRT` | Servo horn accessory |
| `f450/Assembly.SLDASM` | Full F450 frame sub-assembly |
| `f450/arm.SLDPRT` | F450 quadcopter arm |
| `f450/Base Top.SLDPRT` | Top center plate |
| `f450/Base bottom.SLDPRT` | Bottom center plate |
| `f450/MotorUst.SLDPRT` | Brushless motor mount |
| `f450/Propeller 10x45.SLDPRT` | 10-inch propeller |
| `f450/Screw.SLDPRT` | Frame fastener |

### STL Files (3D Printing)

Located in `CAD Files/STL Files/` — ready for slicing and printing:

```
Arm 1.STL
Arm 2.STL
Circular Base Below.STL
Rotating Waste.STL
```

> **Tip:** Print arm parts in PETG or ABS for heat resistance and structural rigidity. Use ≥30% infill for load-bearing segments.

---

## Software

### GUI Overview

`Software/py codes/gui.py` — **ESP32 Serial Communication GUI v3.0**

A fully-featured PyQt5 desktop application for real-time control and monitoring of the robotic arm via USB serial.

**UI Sections:**

| Section | Purpose |
|---|---|
| `// LIVE FEEDBACK` | Three telemetry cards showing current servo angles echoed back from ESP32 |
| `// SERVO CONTROL` | Three sliders (0–180°) for direct manual servo control |
| `// MOTOR & MODE` | Motor ON/OFF toggle; REST and READY preset buttons |
| `// CONNECTION` | COM port selector, Refresh, Connect/Disconnect, Demo mode |
| `// STATUS LOG` | Timestamped scrolling log of all TX/RX events and system messages |

**Theme:** Deep Navy (`#0B0F1A`) + Electric Cyan (`#00D9FF`)

### Serial Protocol

Packets are sent from the GUI to the ESP32 as newline-terminated CSV strings at ~10 Hz. Transmission only occurs when values have changed (duplicate suppression).

**Outgoing (PC → ESP32):**
```
servo1,servo2,servo3,motor_state,mode\n
```

**Field definitions:**

| Field | Type | Range | Description |
|---|---|---|---|
| `servo1` | int | 0–180 | Base joint angle (MG996R) in degrees |
| `servo2` | int | 0–180 | Elbow joint angle (MG996R) in degrees |
| `servo3` | int | 0–180 | Shoulder joint angle (DS3235) in degrees |
| `motor_state` | int | 0 or 1 | 0 = DC brush motor OFF, 1 = ON |
| `mode` | string | `rest` \| `ready` \| `manual` | Current operating mode |

**Examples:**
```
90,0,90,0,rest        ← REST position, motor off
90,45,0,1,ready       ← READY position, motor on
120,60,30,1,manual    ← Manual slider control
```

**Incoming (ESP32 → PC):**
```
servo1,servo2,servo3[,motor,mode]\n
```
Parsed by `ESP32DataParser.parse()` — minimum 3 comma-separated integer values. Updates the live telemetry cards.

### Operating Modes

| Mode | Trigger | Servo State | Motor | Badge Color |
|---|---|---|---|---|
| `rest` | REST button | S1=90, S2=0, S3=90 | OFF | Amber |
| `ready` | READY button | S1=90, S2=45, S3=0 | ON | Green |
| `manual` | Any slider move or motor toggle | User-defined | User-defined | Cyan |

### Class Reference

#### `SerialWorker(QThread)`
Background thread handling non-blocking serial I/O.

```python
SerialWorker(port: str, baud: int = 115200)
```

| Method / Signal | Description |
|---|---|
| `send_command(cmd: str)` | Write a CSV packet to the serial port |
| `stop()` | Signal the thread to terminate |
| `data_received` | Signal — emits decoded line string |
| `error_occurred` | Signal — emits error message string |
| `connection_changed` | Signal — emits `bool` (True = connected) |

#### `ESP32DataParser`
Static parser for echo packets from ESP32.

```python
ESP32DataParser.parse(line: str) -> Optional[Dict]
# Returns: {"servo1": int, "servo2": int, "servo3": int} or None
```

#### `ServoSliderRow(QFrame)`
Themed slider widget with live angle display.

```python
ServoSliderRow(label: str, default: int = 90)
```

| Method / Signal | Description |
|---|---|
| `value() -> int` | Get current slider angle |
| `set_value(val: int)` | Set angle programmatically (blocks signals to avoid mode switch) |
| `value_changed` | Signal — emits `int` on slider move |

#### `ValueCard(QFrame)`
Telemetry display card for live servo feedback.

```python
ValueCard(label: str, unit: str = "°")
card.set_value(val)    # Update displayed value
card.set_inactive()    # Show "---°" placeholder
```

#### `ESP32GUI(QMainWindow)`
Main application window. Manages shared state:

```python
self._angles = [90, 90, 90]   # Current servo angles [S1, S2, S3]
self._motor  = 0               # 0 = OFF, 1 = ON
self._mode   = "rest"          # "rest" | "ready" | "manual"
```

**Send loop:** A `QTimer` fires every 100 ms (`SEND_HZ = 10`). Builds the CSV packet and calls `worker.send_command()` only if the packet differs from `_last_sent`.

**Demo mode:** Starts a second timer that fires every 800 ms and simulates ESP32 feedback by echoing current slider angles with ±2° random noise — useful for UI development without hardware.

---

## Installation & Setup

### Requirements

```
Python >= 3.8
PyQt5
pyserial
```

### Install dependencies

```bash
pip install PyQt5 pyserial
```

### Run the GUI

```bash
cd "Software/py codes"
python gui.py
```

### Connect to hardware

1. Connect the ESP32 to your PC via USB
2. Launch `gui.py`
3. Click **⟳** to refresh available COM ports
4. Select the correct port from the dropdown (e.g., `COM3` on Windows, `/dev/ttyUSB0` on Linux)
5. Click **CONNECT**
6. Use sliders or preset buttons to control the arm
7. Monitor the `// STATUS LOG` for TX/RX activity

### Demo mode (no hardware)

Click **DEMO** to simulate a connected ESP32. The GUI will echo slider values back with small noise, allowing full UI testing without hardware.

---

## Usage

### Preset Workflow

```
Power on drone + ESP32
        │
        ▼
  GUI → CONNECT
        │
        ▼
  Click REST  →  Arm folds to safe position (S1=90, S2=0, S3=90, Motor=OFF)
        │
        ▼
  Position drone over target surface
        │
        ▼
  Click READY →  Arm deploys (S1=90, S2=45, S3=0, Motor=ON)
        │
        ▼
  Fine-tune with sliders (switches to MANUAL mode)
        │
        ▼
  Click REST  →  Arm retracts before landing
```

### Serial packet flow (example)

```
GUI sends:    90,0,90,0,rest        ← REST command
ESP32 echoes: 90,0,90               ← Confirmation
GUI displays: S1=90° S2=0° S3=90°  ← Telemetry cards update

GUI sends:    90,45,0,1,ready       ← READY command
ESP32 echoes: 90,45,0
GUI displays: S1=90° S2=45° S3=0°
```

---

## Project Structure

```
AerialCleaningDrone/
├── README.md
│
├── Images/
│   ├── Final Assembly 1.png        # Full drone + arm render
│   ├── Robotic Arm.png             # Isolated arm render
│   ├── Open position.png           # Arm deployed
│   └── Closed position.png         # Arm retracted (REST)
│
├── CAD Files/
│   ├── Assembly Files/
│   │   └── Assembly_arm_base_below.SLDASM   # Main assembly
│   ├── Component Files/
│   │   ├── Servo MG996R.SLDPRT
│   │   ├── Servo Micro.SLDPRT
│   │   ├── Microservo horn.SLDPRT
│   │   └── f450/                            # F450 frame sub-assembly
│   │       ├── Assembly.SLDASM
│   │       ├── Base Top.SLDPRT
│   │       ├── Base bottom.SLDPRT
│   │       ├── MotorUst.SLDPRT
│   │       ├── Propeller 10x45.SLDPRT
│   │       ├── arm.SLDPRT
│   │       └── Screw.SLDPRT
│   ├── Part Files/
│   │   ├── Arm 1.SLDPRT
│   │   ├── Arm 2.SLDPRT
│   │   ├── Circular Base Below.SLDPRT
│   │   └── Rotating Waste.SLDPRT
│   └── STL Files/
│       ├── Arm 1.STL
│       ├── Arm 2.STL
│       ├── Circular Base Below.STL
│       └── Rotating Waste.STL
│
└── Software/
    └── py codes/
        └── gui.py                  # PyQt5 ESP32 serial control GUI v3.0
```

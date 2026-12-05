# Dual-Mode 6-DOF Agricultural Robotic Arm

Low-cost 6-DOF (5 arm joints + 1 gripper, 6 hobby servos) robotic arm prototype for selective ripe tomato and pepper pick-and-place harvesting. Designed for dual-mode operation: **standalone wireless manual teleoperation** over ESP-NOW and **autonomous laptop control** via ROS 2 Jazzy and MoveIt 2.

---

## Architecture Overview

```text
  [ Unit 1: Handheld Controller ]           [ Shared 2.4 GHz Hotspot ]
  ESP32-C3 Super Mini + 16x4 LCD    <--->   ESP-NOW (Ctrl 50 Hz / Telem 5 Hz)
  2x KY-023 Joysticks + 2 Buttons                   |
                                                    v
  [ Unit 2: Robot Node ]                    [ ROS 2 PC (Ubuntu 24.04) ]
  GOOUUU V1.5 ESP32-S3-CAM + PCA9685 <--->  UDP Port 8888 (Joint Cmds)
  OV3660 / OV2640 Camera HTTP :80     --->  HTTP MJPEG (/stream, /jpg)
  S-20-5 5V 4A PSU + E-Stop Switch          MoveIt 2 / ros2_control (Jazzy)
```

### Operating Modes (`firmware/protocol/protocol.h`)
| Mode | Name | Behavior |
| :--- | :--- | :--- |
| `0x00` | `MODE_JOINT_A` | Handheld joysticks drive Base Yaw (`Ch0`), Shoulder (`Ch1`), Elbow (`Ch2`), Wrist Pitch (`Ch3`) |
| `0x01` | `MODE_JOINT_B` | Handheld joysticks drive Wrist Roll (`Ch4`) and Gripper (`Ch5`) |
| `0x02` | `MODE_ROS` | Accepts UDP joint targets from ROS 2 laptop (`ros2_control` UDP port `8888`), overridden on stick movement |
| `0x03` | `MODE_DRIVE` | Reserved for optional 4-wheel mobile base |
| `0x04` | `MODE_FAULT` | Watchdog timeout (`500 ms`) or hardware/soft E-Stop active |

---

## Repository Structure

| Path | Purpose | Notes |
| :--- | :--- | :--- |
| [`firmware/`](firmware/README.md) | ESP32-C3 & ESP32-S3-CAM firmware + bench sketches | See [`firmware/README.md`](firmware/README.md) |
| [`ros2_ws/`](ros2_ws/README.md) | ROS 2 Jazzy URDF, MoveIt 2 config, and UDP hardware plugin | See [`ros2_ws/README.md`](ros2_ws/README.md) |
| [`hardware/kicad/`](hardware/kicad/) | KiCad netlists, BOMs, schematic descriptions, design review | Target PCB / veroboard design deliverable |
| [`simulation/`](simulation/) | `ngspice` analog circuit checks & Wokwi firmware sim | Run [`simulation/circuits/run_all.sh`](simulation/circuits/run_all.sh) |
| [`docs/`](docs/) | Proposals, algorithm notes, circuit specs, tradeoff analysis | Includes earlier battery/SoftAP design specs |

> **Prototype Note:** The files in [`hardware/kicad/`](hardware/kicad/) and [`docs/`](docs/) capture the full target PCB & 1S/2S2P 18650 battery architecture, whereas the active bench firmware in [`firmware/`](firmware/) currently runs on **breadboard power (`S-20-5` 5 V supply / USB-C)** with **onboard MCU LEDs** and a **shared 2.4 GHz Wi-Fi hotspot**.

---

## Quick Start

### 1. Configure Secrets (Required Before Flashing)
Wi-Fi credentials and device MAC addresses are intentionally excluded from Git via [`.gitignore`](.gitignore). Copy the template [`firmware/protocol/secrets.example.h`](firmware/protocol/secrets.example.h) to `secrets.h`:

```bash
cp firmware/protocol/secrets.example.h firmware/protocol/secrets.h
cp firmware/protocol/secrets.example.h firmware/arduino_robot/secrets.h
cp firmware/protocol/secrets.example.h firmware/arduino_handheld/secrets.h
```

Edit each `secrets.h` with your 2.4 GHz hotspot SSID, password, and the Robot ESP32-S3-CAM STA MAC address (`ROBOT_STA_MAC_BYTES`, or leave `{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}` if auto-learning).

### 2. Build & Flash Firmware
See [`firmware/README.md`](firmware/README.md) for full PlatformIO / `arduino-cli` commands, FQBN flags, pinouts, and bench test order.

### 3. Launch ROS 2 Jazzy Simulation (RViz2 + MoveIt 2)
See [`ros2_ws/README.md`](ros2_ws/README.md) for `colcon build` steps and launch commands (`arm_description` and `arm_moveit_config`).

### 4. Run Circuit & Wokwi Simulations
- **Analog `ngspice` checks** (divider, RC filter, reverse-polarity, servo droop):
  ```bash
  cd simulation/circuits
  ./run_all.sh
  ```
- **Wokwi firmware simulation**: Open [`simulation/firmware/`](simulation/firmware/) with PlatformIO + Wokwi (uses [`simulation/firmware/wokwi.toml`](simulation/firmware/wokwi.toml) and [`simulation/firmware/diagram.json`](simulation/firmware/diagram.json)).


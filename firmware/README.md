# Firmware (`ESP32-C3` Handheld + `ESP32-S3-CAM` Robot)

Embedded firmware and hardware bring-up tests for both microcontroller nodes, built on Arduino-ESP32 (`Wi-Fi` + `ESP-NOW` + `ArduinoOTA` + `esp32-camera` + `Adafruit_PWMServoDriver`).

---

## Folder Layout

| Directory | Role | Build System |
| :--- | :--- | :--- |
| [`protocol/`](protocol/) | Shared binary packet definitions ([`protocol.h`](protocol/protocol.h)) and [`secrets.example.h`](protocol/secrets.example.h) | Shared header (`-I ../protocol`) |
| [`handheld/`](handheld/) | **Canonical** Unit 1 source (`ESP32-C3 Super Mini`) | PlatformIO |
| [`robot/`](robot/) | **Canonical** Unit 2 source (`GOOUUU V1.5 ESP32-S3-CAM`) | PlatformIO |
| [`arduino_handheld/`](arduino_handheld/) | Synced standalone Arduino copy of `handheld/` | Arduino IDE / `arduino-cli` |
| [`arduino_robot/`](arduino_robot/) | Synced standalone Arduino copy of `robot/` | Arduino IDE / `arduino-cli` |
| [`bench_tests/`](bench_tests/) | Single-subsystem verification sketches (LCD, sticks, PCA9685, ESP-NOW, camera) | Arduino IDE / `arduino-cli` |
| [`robot_esp32/`](robot_esp32/) | Earlier SoftAP-only (`ROBOT_ARM_AP`) prototype sketch | Arduino IDE / `arduino-cli` (legacy) |

> **Important:** Edit [`handheld/src/main.cpp`](handheld/src/main.cpp), [`robot/src/main.cpp`](robot/src/main.cpp), and [`protocol/protocol.h`](protocol/protocol.h) first, then sync changes into `arduino_handheld/`, `arduino_robot/`, `bench_tests/`, and `ros2_ws/src/arm_hardware/include/arm_hardware/protocol.h`.

---

## Secrets Setup (`secrets.h`)

Both units connect to a shared 2.4 GHz Wi-Fi hotspot so `ESP-NOW` operates on the same Wi-Fi channel alongside `ArduinoOTA` and the robot MJPEG stream.

1. Copy [`protocol/secrets.example.h`](protocol/secrets.example.h) to gitignored `secrets.h`:
   - `firmware/protocol/secrets.h` (for PlatformIO builds)
   - `firmware/arduino_robot/secrets.h` (for Arduino Robot builds)
   - `firmware/arduino_handheld/secrets.h` (for Arduino Handheld builds)
   - Inside any `bench_tests/` folder you flash directly (`bench_camera_mjpeg/`, `bench_espnow_tx/`, `bench_espnow_rx/`)
2. Set `ROBOT_WIFI_SSID`, `ROBOT_WIFI_PASS`, and `ROBOT_STA_MAC_BYTES`.
   If `secrets.h` is omitted, [`protocol.h`](protocol/protocol.h) falls back to safe compile-time placeholders (`"YOUR_HOTSPOT_SSID"`).

---

## Pin Assignments (Current Breadboard Hardware)

### Unit 1 — Handheld Controller ([`handheld/include/pins.h`](handheld/include/pins.h))
- **MCU:** ESP32-C3 Super Mini (`4 MB` flash, USB-C 5 V / `S-20-5` 5 V supply; powered at `3V3` to joysticks)
- **Joysticks (`ADC1`):** `GPIO0` (`J1X`), `GPIO1` (`J1Y`), `GPIO3` (`J2X`), `GPIO4` (`J2Y`)
- **Buttons (`INPUT_PULLUP`):** `GPIO10` (Mode Select), `GPIO5` (Gripper Toggle)
- **16x4 I2C LCD:** `GPIO6` (`SDA`), `GPIO7` (`SCL`), auto-detects `0x27` / `0x3F`
- **Status LED:** `GPIO8` (onboard blue LED, active LOW)

### Unit 2 — Robot Node ([`robot/include/pins.h`](robot/include/pins.h))
- **MCU:** GOOUUU V1.5 ESP32-S3-CAM (`ESP32-S3-N16R8`: `16 MB` Flash, `8 MB` OPI PSRAM)
- **PCA9685 I2C (`VCC` from `3V3`!):** `GPIO1` (`SDA`), `GPIO2` (`SCL`)
- **PCA9685 Channels (`50 Hz`):** `Ch0` Base Yaw, `Ch1` Shoulder, `Ch2` Elbow, `Ch3` Wrist Pitch, `Ch4` Wrist Roll, `Ch5` Gripper
- **E-Stop / Arm Enable (`INPUT_PULLUP`):** `GPIO14` (`LOW` = Safe Hold)
- **Status LEDs:** `GPIO21` (`PIN_FAULT_LED`), `GPIO48` (onboard WS2812 RGB)
- **Camera Interface:** Reserved on `GPIO4–13`, `GPIO15–18` (do not reuse)

---

## Build & Flash Commands

### Arduino CLI (Verified)
**Unit 2 — Robot (`ESP32-S3-CAM`):**
```bash
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=default,FlashMode=qio,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi firmware/arduino_robot
```

**Unit 1 — Handheld (`ESP32-C3 Super Mini`):**
```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=min_spiffs firmware/arduino_handheld
```

### PlatformIO
- **Handheld:** `cd firmware/handheld && pio run` (env `esp32-c3-supermini`, OTA env `esp32-c3-supermini-ota`)
- **Robot:** `cd firmware/robot && pio run` (env `esp32-s3-cam`, OTA env `esp32-s3-cam-ota`)

Required libraries (see `platformio.ini`):
- `marcoschwartz/LiquidCrystal_I2C @ ^1.1.4`
- `adafruit/Adafruit PWM Servo Driver Library @ ^3.0.2`
- `esp32-camera` (bundled with `espressif32` Arduino core)

---

## Bench Bring-Up Order ([`bench_tests/`](bench_tests/))

1. [`bench_joystick.ino`](bench_tests/bench_joystick.ino) — Verify ADC1 deadband & center calibration on ESP32-C3.
2. [`bench_lcd.ino`](bench_tests/bench_lcd.ino) — Scan I2C (`0x27` / `0x3F`) and test 16x4 LCD rendering.
3. [`bench_pca9685/bench_pca9685.ino`](bench_tests/bench_pca9685/bench_pca9685.ino) — Sweep servo channels `0–5` safely before mounting linkages.
4. [`bench_espnow_rx/`](bench_tests/bench_espnow_rx/) + [`bench_espnow_tx/`](bench_tests/bench_espnow_tx/) — Confirm ESP-NOW link over shared 2.4 GHz hotspot channel.
5. [`bench_camera_mjpeg/bench_camera_mjpeg.ino`](bench_tests/bench_camera_mjpeg/bench_camera_mjpeg.ino) — Verify MJPEG HTTP stream and PSRAM stability before running full `arduino_robot`.


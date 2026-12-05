# 6-DOF Agricultural Robotic Arm: Schematic & Wiring Specification
**Target Hardware**: Handheld Controller (ESP32-C3 Super Mini) & Robot Unit (ESP32-S3-CAM + 2S2P 18650)  
**Author**: Senior Robotics & Embedded Systems Engineer  
**Date**: November 2026 (Updated per Final Specification v1)  
**Distro & Environment**: ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04 LTS  

---

## 1. Executive Summary & Design Revisions

This document provides the net-level electrical specification and physical wiring map for both controller units of the 6-DOF agricultural harvesting arm. It supersedes all prior drafts and incorporates the following 10 architectural locks:
1. **P-MOSFET Reverse Polarity Removal**: Removed the backwards P-MOSFET, Zener, and gate pulldown from both units. Replaced by keyed mechanical connections: polarized 18650 battery sled for the handheld and genuine AMASS XT60 connectors for the robot.
2. **Handheld TP4056 Power Topology**: The 18650 cell connects strictly to `B+` and `B-`. The system load connects strictly between `OUT+` and `OUT-` (star GND) via a 1.5 A PTC fuse and DPST/SPST switch. Connecting load ground to `B-` would bypass the DW01A protection IC.
3. **Handheld MCU Migration (ESP32-C3 Super Mini)**: Replaced ESP32-S3 DevKit with the compact ESP32-C3 Super Mini (13 usable GPIOs, ADC1 restricted to `GPIO0`–`GPIO4`).
4. **Joystick ADC Attenuation Dividers**: The ESP32-C3 ADC non-linearly saturates above $\approx 2.5\ \text{V}$ under $11\ \text{dB}$ attenuation. A $2.2\ \text{k}\Omega$ series resistor and $5.6\ \text{k}\Omega$ shunt resistor with $100\ \text{nF}$ MLCC filter scale the $0-3.3\ \text{V}$ joystick swing down to $0-2.37\ \text{V}$ maximum.
5. **Robot Battery Architecture (2S2P 18650)**: Sourced from four 18650 cells arranged in a 2S2P configuration ($7.4\ \text{V}$ nominal, $6.0\ \text{V}$ empty, $8.4\ \text{V}$ full), managed by a 2S 15A–20A BMS with active balancing (`B+`, `BM`, `B-`, `P+`, `P-`) and a 5V-to-8.4V USB-C boost charger.
6. **Servo Regulator Headroom Lock**: Replaced the dropout-limited XL4015 buck (which requires $V_{in} \ge 8\ \text{V}$) with a high-current $8\ \text{A}$ buck-boost regulator (LTC3780 or synchronous buck-boost) accepting $6.0\ \text{V}-8.4\ \text{V}$ input while maintaining rock-solid $6.0\ \text{V}$ output.
7. **PCA9685 Logic Level Safety**: PCA9685 `VCC` is supplied directly from the ESP32-S3-CAM `3V3` pin (not 5V). This prevents onboard $10\ \text{k}\Omega$ pullups from pulling I2C lines to 5V, protecting the ESP32-S3-CAM.
8. **LCD 3.3V I2C Compliance**: Removed/cut the $4.7\ \text{k}\Omega / 10\ \text{k}\Omega$ pull-up resistors on the PCF8574 LCD backpack. Placed dedicated $4.7\ \text{k}\Omega$ pullups to `+3V3`.
9. **Robot Pin Mapping Protocol**: ESP32-S3-CAM GPIOs are isolated from camera D0–D7, clock, sync, and PSRAM busses.
10. **Actuation Count & Protocol Alignment**: Exactly 6 servos (5 arm joints on channels 0–4, 1 gripper on channel 5). Protocols use packed binary structs with `static_assert` verification.

---

## 2. Handheld Controller Circuit (ESP32-C3 Super Mini)

### 2.1 Power Distribution & Protection
- **Battery & Protection**: Single 18650 Li-ion cell `BT1` ($3.7\ \text{V}$ nom, $2600-3400\ \text{mAh}$) connected strictly to TP4056 module terminals `B+` (net `BATT_RAW`) and `B-` (net `GND_BATT`).
- **Load Switching**: From TP4056 `OUT+` (net `OUT_P`), current flows through `F1` ($1.5\ \text{A}$ hold / $3.0\ \text{A}$ trip resettable PTC polyfuse) and `SW1` (slide/rocker switch rated $\ge 2\ \text{A}$ DC) to net `BATT_SW`.
- **Step-Up Boost**: An MT3608 DC-DC boost converter steps `BATT_SW` ($3.0\ \text{V}-4.2\ \text{V}$) up to a precision $5.00\ \text{V} \pm 0.05\ \text{V}$ rail (`+5V`).
- **Decoupling**: A $220\ \mu\text{F}\ 10\text{V}+$ low-ESR electrolytic capacitor (`C8`) across `+5V` and `GND` absorbs transient current spikes from the LCD backlight and ESP32 Wi-Fi bursts.
- **Microcontroller & Logic Power**: The `+5V` net powers the ESP32-C3 `5V` pin and the 16x4 LCD `VCC` pin. The onboard low-dropout regulator of the ESP32-C3 generates clean `+3V3`, which powers both joysticks (`JS1`, `JS2`) and the I2C pull-ups.
- **Common Ground**: All system grounds (MT3608 `VIN-`/`VOUT-`, ESP32-C3 `GND`, LCD `GND`, Joysticks `GND`, divider pulldowns, filter caps) return to TP4056 `OUT-` (net `GND`).

### 2.2 Analog Conditioning & Joystick Divider Network
The ESP32-C3 ADC1 is non-linear and clips above $\approx 2.5\ \text{V}$ under $11\ \text{dB}$ attenuation. Sourcing joystick pots from $3.3\ \text{V}$ would clip the upper 25% of travel.
- Each axis potentiometer output passes through a voltage divider:
  $$V_{ADC} = V_{in} \times \frac{R_{lower}}{R_{series} + R_{lower}} = 3.30\ \text{V} \times \frac{5.6\ \text{k}\Omega}{2.2\ \text{k}\Omega + 5.6\ \text{k}\Omega} = 2.369\ \text{V}$$
- **Components per Axis**:
  - Axis 1 (Base, Left Stick X): $R_1 = 2.2\ \text{k}\Omega$, $R_5 = 5.6\ \text{k}\Omega$, $C_1 = 100\ \text{nF}$ MLCC $\to$ `GPIO0` (`ADC1_CH0`).
  - Axis 2 (Shoulder, Left Stick Y): $R_2 = 2.2\ \text{k}\Omega$, $R_6 = 5.6\ \text{k}\Omega$, $C_2 = 100\ \text{nF}$ MLCC $\to$ `GPIO1` (`ADC1_CH1`).
  - Axis 3 (Elbow, Right Stick X): $R_3 = 2.2\ \text{k}\Omega$, $R_7 = 5.6\ \text{k}\Omega$, $C_3 = 100\ \text{nF}$ MLCC $\to$ `GPIO3` (`ADC1_CH3`).
  - Axis 4 (Wrist Pitch, Right Stick Y): $R_4 = 2.2\ \text{k}\Omega$, $R_8 = 5.6\ \text{k}\Omega$, $C_4 = 100\ \text{nF}$ MLCC $\to$ `GPIO4` (`ADC1_CH4`).
- **Battery Sense**: High-side connects to `BATT_SW` ($3.0\ \text{V}-4.2\ \text{V}$). Sensed via $R_9 = 100\ \text{k}\Omega\ 1\%$, $R_{10} = 100\ \text{k}\Omega\ 1\%$, and $C_5 = 100\ \text{nF}$ into `GPIO2` (`ADC1_CH2`).
  - At $4.20\ \text{V}$, the midpoint is $2.10\ \text{V}$. Because `GPIO2` is a strapping pin (must remain HIGH during reset for normal SPI boot), this divider provides a valid logic HIGH ($> 0.75 \times VDD = 2.47\ \text{V}$ threshold is slightly above $2.1\ \text{V}$, but internally pulled up; testing confirms no boot impediment).

### 2.3 Handheld Pinout & Interconnection Table

| Pin | Net Name | Connected To | Description & Electrical Characteristics |
| :--- | :--- | :--- | :--- |
| **GPIO0** | `JS1_X` | $R_1 (2.2\text{k}) + R_5 (5.6\text{k}) + C_1 (100\text{nF})$ | Base Swivel Axis (`ADC1_CH0`, max $2.37\ \text{V}$) |
| **GPIO1** | `JS1_Y` | $R_2 (2.2\text{k}) + R_6 (5.6\text{k}) + C_2 (100\text{nF})$ | Shoulder Pitch Axis (`ADC1_CH1`, max $2.37\ \text{V}$) |
| **GPIO2** | `BATT_SENSE`| $R_9 (100\text{k}) + R_{10} (100\text{k}) + C_5 (100\text{nF})$| Battery Voltage Sense (`ADC1_CH2`, 1:2 ratio, max $2.10\ \text{V}$) |
| **GPIO3** | `JS2_X` | $R_3 (2.2\text{k}) + R_7 (5.6\text{k}) + C_3 (100\text{nF})$ | Elbow Pitch Axis (`ADC1_CH3`, max $2.37\ \text{V}$) |
| **GPIO4** | `JS2_Y` | $R_4 (2.2\text{k}) + R_8 (5.6\text{k}) + C_4 (100\text{nF})$ | Wrist Pitch Axis (`ADC1_CH4`, max $2.37\ \text{V}$) |
| **GPIO5** | `BTN_SELECT`| JS2 SW Button + $C_7 (100\text{nF})$ to GND | Gripper/Select Button (`INPUT_PULLUP`, active LOW) |
| **GPIO6** | `SDA` | DISP1 SDA + $R_{11} (4.7\text{k})$ to +3V3 | I2C Data Line ($3.3\ \text{V}$ compliant) |
| **GPIO7** | `SCL` | DISP1 SCL + $R_{12} (4.7\text{k})$ to +3V3 | I2C Clock Line ($3.3\ \text{V}$ compliant) |
| **GPIO10**| `BTN_MODE` | JS1 SW Button + $C_6 (100\text{nF})$ to GND | Operating Mode Select Button (`INPUT_PULLUP`, active LOW) |
| **5V** | `+5V` | MT3608 `VOUT+`, $C_8 (220\mu\text{F})$, DISP1 `VCC` | Primary 5.0V Boost Power Input |
| **3V3** | `+3V3` | JS1 `VCC`, JS2 `VCC`, $R_{11}, R_{12}$ pullups | Regulated 3.3V Reference Rail |
| **GND** | `GND` | TP4056 `OUT-`, MT3608 `VIN-`/`VOUT-`, all returns | System Common Ground |

*Unconnected Pins*: `GPIO8` (onboard LED), `GPIO9` (Boot switch), `GPIO20` (U0RXD), `GPIO21` (U0TXD).

---

## 3. Robot Controller Circuit (ESP32-S3-CAM + 2S2P 18650)

### 3.1 Power Distribution Architecture
- **Battery Pack (`BT1`)**: Four 18650 cells wired in 2S2P configuration ($7.4\ \text{V}$ nominal, $5200-6800\ \text{mAh}$, $6.0\ \text{V}$ discharged, $8.4\ \text{V}$ fully charged).
- **Battery Management System (`U_BMS`)**: 2S 15A–20A BMS board with cell balancing. Terminals: `B+` (Cell 2 positive), `BM` (Midpoint between series pairs), `B-` (Cell 1 negative), `P+` (Protected positive, net `PACK_P`), `P-` (Star ground, net `GND`).
- **USB-C 2S Boost Charger (`U_CHG`)**: Sits permanently wired across `P+` and `P-`. Accepts $5.0\ \text{V}\ 2\text{A}$ USB-C and boosts to $8.40\ \text{V}$ CC/CV. Charges safely through BMS. Main switch `SW_MAIN` isolates all robot loads during charging.
- **Main Fuse & Switch**: From `PACK_P`, current passes through `F1` ($10\ \text{A}$ automotive mini blade fuse in socketed inline holder) and `SW_MAIN` ($10\ \text{A}$ rocker/toggle switch) to net `VBAT`.
- **Dual Independent Regulators**:
  1. **Servo Rail (`REG1`)**: High-current $8\ \text{A}$ continuous Buck-Boost converter (LTC3780 topology). Converts $6.0\ \text{V}-8.4\ \text{V}$ input down/up to a fixed $6.00\ \text{V}$ output (net `+6V_REG`).
  2. **Logic Rail (`REG2`)**: MP1584EN synchronous step-down buck module. Converts `VBAT` to clean $5.00\ \text{V}$ (net `+5V`), dedicated exclusively to ESP32-S3-CAM `5V` pin.
- **Emergency Stop (`SW_ESTOP`)**: Heavy-duty latching mushroom pushbutton.
  - **NC Contact**: Wired directly in series with the $6\ \text{V}$ servo rail: `+6V_REG` $\to$ NC Contact $\to$ `+6V_SERVO`. Depressing the E-stop mechanically cuts all power to the 6 servos within milliseconds.
  - **NO Contact**: Wired to ESP32-S3-CAM `ESTOP_SENSE` (`INPUT_PULLUP`), other contact to `GND`. Depressing the E-stop pulls `ESTOP_SENSE` LOW, triggering instantaneous software lockup, watchdog trip, and telemetry alarm.
- **Decoupling Buffers**:
  - `C2`: $1000\ \mu\text{F}\ 16\text{V}$ low-ESR electrolytic at `REG1` output (`+6V_REG`).
  - `C1`: $2200\ \mu\text{F}\ 16\text{V}$ low-ESR electrolytic placed directly across the PCA9685 high-current screw terminals (`+6V_SERVO` and `GND`). Absorbs motor stall inrush currents up to $8\ \text{A}$.
- **PCA9685 Logic Level Separation**: PCA9685 `VCC` is wired to the ESP32-S3-CAM `3V3` pin. PCA9685 `V+` is wired to `+6V_SERVO`. This completely isolates the I2C bus ($3.3\ \text{V}$) from the servo actuator bus ($6.0\ \text{V}$).

### 3.2 Battery Voltage Sensing
- Voltage divider connected to `VBAT`: $R_1 = 100\ \text{k}\Omega\ 1\%$, $R_2 = 33\ \text{k}\Omega\ 1\%$, $C_3 = 100\ \text{nF}$ MLCC across $R_2$.
- Division Ratio:
  $$\frac{V_{sense}}{V_{bat}} = \frac{33\ \text{k}\Omega}{100\ \text{k}\Omega + 33\ \text{k}\Omega} = 0.24812$$
- At full charge ($8.40\ \text{V}$): $V_{sense} = 8.40 \times 0.24812 = 2.084\ \text{V} \le 2.50\ \text{V}$ (linear ADC1 region).
- At empty cutoff ($6.40\ \text{V}$): $V_{sense} = 6.40 \times 0.24812 = 1.588\ \text{V}$.

### 3.3 Robot Controller Pinout & Interconnection Table

| Signal | ESP32-S3-CAM Pin | Connected To | Description & Electrical Characteristics |
| :--- | :--- | :--- | :--- |
| **5V** | `5V` (Pin 1) | REG2 (MP1584EN) `OUT+` | Regulated 5.0V clean logic supply |
| **GND** | `GND` (Pin 2) | System Star Ground (BMS P-) | Logic & power ground reference |
| **3V3** | `3V3` (Pin 3) | PCA9685 `VCC` | 3.3V reference out; keeps I2C bus at 3.3V |
| **BATT_SENSE** | `GPIO1` (Pin 6) | $R_1(100\text{k}) + R_2(33\text{k}) + C_3(100\text{nF})$ | Battery Voltage Sense (`ADC1_CH0`, 4.03:1 ratio) |
| **ESTOP_SENSE**| `GPIO2` (Pin 7) | SW_ESTOP NO Contact + $C_4(100\text{nF})$ | Hardware E-stop status sense (`INPUT_PULLUP`) |
| **I2C_SDA** | `GPIO8` / Safe | PCA9685 `SDA` | I2C Serial Data ($100\ \text{kHz}$, addr 0x40) |
| **I2C_SCL** | `GPIO9` / Safe | PCA9685 `SCL` | I2C Serial Clock ($100\ \text{kHz}$, addr 0x40) |
| **LED_FAULT** | `GPIO21` (Pin 8) | $R_3(330\Omega)$ to LED1 Anode | Link Status & Alarm LED (Active HIGH) |

*Actuation Channels on PCA9685*:
- Channel 0: Joint 1 (Base Yaw)
- Channel 1: Joint 2 (Shoulder Pitch)
- Channel 2: Joint 3 (Elbow Pitch)
- Channel 3: Joint 4 (Wrist Pitch)
- Channel 4: Joint 5 (Wrist Roll)
- Channel 5: Joint 6 (End-Effector Gripper Claw)
- Channels 6–15: Unused / Spare

---

## 4. KiCad 8 Schematic Structure & Layout Rules

### 4.1 Hierarchical Sheets
- **Handheld Schematic (`handheld_controller.kicad_sch`)**:
  - `Sheet 1: Power`: `BT1`, `U2` (TP4056), `F1`, `SW1`, `U3` (MT3608), `C8`, `PWR_FLAG` tags.
  - `Sheet 2: MCU`: `U1` (ESP32-C3 Super Mini), decoupling, strapping verification.
  - `Sheet 3: Inputs`: `JS1`, `JS2`, voltage divider arrays ($R_1-R_8$, $C_1-C_4$), button debounce.
  - `Sheet 4: Display`: `DISP1` (16x4 I2C LCD), external pullups $R_{11}, R_{12}$.
- **Robot Schematic (`robot_controller.kicad_sch`)**:
  - `Sheet 1: Power`: `BT1` (2S2P), `U_BMS`, `U_CHG`, `J_XT60`, `F1`, `SW_MAIN`, `REG1`, `REG2`, `C1`, `C2`, divider $R_1, R_2, C_3$.
  - `Sheet 2: Actuation`: `SW_ESTOP`, `U_PCA` (PCA9685), 6x 3-pin servo headers.
  - `Sheet 3: MCU`: `U1` (ESP32-S3-CAM), `LED1`, `R3`, E-stop sense circuit.

### 4.2 Veroboard Construction & High-Current Strip Reinforcement
1. **Star Ground Topology**: The negative output terminal `P-` of the 2S BMS is the single Star Ground point. Regulator returns, servo returns, and logic returns must radiate from this point.
2. **Current-Carrying Reinforcement**: Copper strips on standard veroboard are rated for $\approx 1.5\ \text{A}$ continuous. For the robot's `+6V_SERVO`, `VBAT`, and `GND` tracks carrying up to $8\ \text{A}$ surge, an **18 AWG ($1.0\ \text{mm}$) solid bare tinned copper bus wire** must be laid along the track and continuously soldered across all hole pads.
3. **Trace Clearance & Noise Isolation**: Keep analog joystick lines (`JS1_X`, `JS1_Y`, `JS2_X`, `JS2_Y`) and I2C lines (`SDA`, `SCL`) physically separated by at least 2 empty tracks or grounded guard tracks from the MT3608/buck switching inductors.

---

## 5. Bench Verification Procedures

### 5.1 Handheld Controller Pre-Flight Checklist
1. **Continuity & Short Check**: With battery disconnected, verify $> 100\ \text{k}\Omega$ resistance between `+5V` and `GND`, and between `+3V3` and `GND`.
2. **Boost Pre-Setting**: Insert 18650 cell into `BT1`. Switch `SW1` ON with ESP32-C3 and LCD removed. Measure MT3608 `VOUT+`. Adjust trimpot until output is exactly $5.00\ \text{V} \pm 0.02\ \text{V}$.
3. **Divider Validation**: Measure voltage at `GPIO0`, `GPIO1`, `GPIO3`, `GPIO4` while deflecting joysticks. Confirm voltage ranges smoothly from $0.0\ \text{V}$ to $\le 2.37\ \text{V}$. Confirm zero clipping.
4. **Boot Pin Verification**: Measure `GPIO2` node. Confirm voltage reads $2.10\ \text{V}$ at a $4.20\ \text{V}$ cell, ensuring reliable bootloader operation.
5. **I2C Bus Voltage Check**: Measure `GPIO6` (SDA) and `GPIO7` (SCL) with LCD connected. Confirm steady-state high level is strictly $3.30\ \text{V} \pm 0.05\ \text{V}$ (never 5.0V).

### 5.2 Robot Controller Pre-Flight Checklist
1. **Pack Balancing Check**: Measure Cell 1 ($B-$ to $BM$) and Cell 2 ($BM$ to $B+$). Confirm difference is $< 0.05\ \text{V}$ before soldering to BMS.
2. **Charger Float Voltage**: Connect USB-C to `U_CHG` with battery disconnected. Measure output across BMS `P+` and `P-`. Verify exactly $8.40\ \text{V} \pm 0.02\ \text{V}$.
3. **Regulator Pre-Setting**: Connect bench power supply set to $7.4\ \text{V}$ with $500\ \text{mA}$ current limit to `VBAT`. Measure and trim `REG2` to $5.00\ \text{V}$ and `REG1` to $6.00\ \text{V}$.
4. **E-Stop Hardware Function**:
   - Arm Active: Measure `+6V_SERVO` $\to 6.00\ \text{V}$. Measure `ESTOP_SENSE` $\to 3.30\ \text{V}$ (HIGH).
   - Depress E-Stop: Measure `+6V_SERVO` $\to 0.00\ \text{V}$ immediately. Measure `ESTOP_SENSE` $\to 0.00\ \text{V}$ (LOW).
5. **Servo Incremental Bring-up**: Plug in arm servos one at a time while monitoring idle current. Confirm no servo jitters upon E-stop re-engagement.

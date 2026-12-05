# KiCad Circuit Spec: Handheld (ESP32-C3 Super Mini) and Robot (2S2P 18650)

*Corrected from the Gemini drafts · 13 November 2026 · Draft v1*

This spec gives the circuit of each unit at net level, so you can draw it in KiCad without guessing. It replaces the uploaded Gemini drafts wherever they conflict. Section 1 lists what was wrong and what changed, sections 2 and 3 are the two circuits, section 4 is the KiCad structure, section 5 is the bench checks, and section 6 is the prompt to give Gemini.

## 1. What changed from the Gemini drafts

| # | Problem in the drafts | Fix in this spec |
| --- | --- | --- |
| 1 | The reverse-polarity P-MOSFET was wired with its source on the battery side, which is the load-switch orientation. A reversed battery still conducts through the body diode. | Removed from both units (the MOSFET, its zener and its gate resistor). Use keyed connectors instead: XT60 for the robot pack, a cell holder on the handheld. If you ever add it, the drain goes to the battery and the source to the load. |
| 2 | Handheld TP4056: B+ and OUT+ were split across the fuse, switch and MOSFET. On these modules OUT+ is the same node as B+, so that shorts the switch out. Load ground was tied straight to the cell negative, which bypasses the DW01A protection. | The cell connects only to B+ and B-. Everything else runs from OUT+ and OUT-: OUT+ to fuse to switch to boost, and all grounds to OUT-. |
| 3 | Handheld used an ESP32-S3 DevKitC. | ESP32-C3 Super Mini, with the pin map in section 2. It has 13 usable GPIOs and ADC1 only on GPIO0 to GPIO4. |
| 4 | Joysticks were wired straight to the ADC. The C3 ADC reads only up to about 2.5 V, but a joystick on 3.3 V swings to 3.3 V, so the top quarter of travel clips. | A 2.2 kohm and 5.6 kohm divider per axis (about 2.4 V maximum). |
| 5 | Robot battery was a 2S LiPo. | 2S2P 18650 pack with a 2S protection board (balancing) and a 2S 8.4 V charger on the board's P+ and P- terminals. |
| 6 | The 6 V servo regulator was an XL4015 fed from a 2S pack. The XL4015 chip is specified from 8 V in, and the pack runs from 8.4 V down to about 6.0 V. | Headroom decision and bench sweep in section 3.5. |
| 7 | PCA9685 logic was powered at 5 V. Modules usually pull SDA and SCL up to their own VCC, which would put 5 V on the ESP32-S3-CAM I2C pins. | PCA9685 VCC comes from the ESP32-S3-CAM 3V3 pin. Measure SDA to VCC on your module: if about 10 kohm, the pull-ups are already there; if not, add 4.7 kohm to 3V3. |
| 8 | The LCD backpack pull-ups go to 5 V, and the C3 is not 5 V tolerant. | Cut or remove the backpack's pull-up resistors and use 4.7 kohm to 3.3 V. |
| 9 | Robot pin map was inconsistent: E-stop on GPIO2 in one place and 'free' in another, and I2C on GPIO8 and GPIO9, which are camera data pins on some ESP32-S3-CAM boards. | Signals are named in section 3.4. Assign pins from your exact board's free list, then fill the table before drawing the symbol. |
| 10 | Packet structs assumed 6 joint targets and 7 servos, and the feedback packet was listed as 20 bytes but its fields add up to 22. | 5 joint targets plus the gripper, and recompute the sizes (see the prompt in section 6). |

## 2. Handheld circuit (ESP32-C3 Super Mini)

### 2.1 Power path

BT1 (one 18650 cell) connects to the TP4056 module at B+ and B-. From the module's OUT+ the path runs through F1 and SW1 to the net BATT\_SW, which feeds the MT3608 boost. The boost output is the +5V net, which feeds the C3 5V pin and the LCD. The C3's own regulator gives +3V3 for the joysticks and the I2C pull-ups. All grounds join at the module's OUT- (net GND).

### 2.2 Parts

| Ref | Part | Value | Note |
| --- | --- | --- | --- |
| BT1 | 18650 holder, one cell | 3.7 V | Cell connects only to U2 B+ and B- |
| U2 | TP4056 USB-C module with DW01A protection | 1 A charge | Needs B+, B-, OUT+ and OUT- pads; check your module has them. Switch the unit off while charging |
| F1 | Resettable PTC fuse | 1.5 A hold | Between OUT+ and SW1 |
| SW1 | Slide or rocker switch | 2 A or more | Many small slide switches are rated 0.5 A; avoid those |
| U3 | MT3608 boost module | 5.00 V out | Set the output with a meter before connecting anything else |
| U1 | ESP32-C3 Super Mini |  | 5V pin from +5V. Do not plug in USB while the unit is switched on |
| DISP1 | 16x4 I2C LCD with PCF8574 backpack | address 0x27 or 0x3F | VCC from +5V. Remove the backpack's pull-ups |
| JS1, JS2 | Analog joystick modules | 10 kohm | Power from +3V3 |
| R1 to R4 | Resistor | 2.2 kohm | One per axis, from the stick output to the ADC node |
| R5 to R8 | Resistor | 5.6 kohm | One per axis, ADC node to GND |
| C1 to C4 | Capacitor | 100 nF | One per axis, ADC node to GND |
| R9, R10 | Resistors, 1% | 100 kohm each | Battery divider: BATT\_SW to the GPIO2 node to GND |
| C5 | Capacitor | 100 nF | Across R10 |
| R11, R12 | Resistors | 4.7 kohm | I2C pull-ups from SDA and SCL to +3V3 |
| C6, C7 | Capacitors, optional | 100 nF | Button debounce, GPIO to GND |
| C8 | Electrolytic | 220 uF, 10 V or more | On +5V near the LCD |

### 2.3 Pin map of U1

| Pin | Signal | Connects to | Note |
| --- | --- | --- | --- |
| GPIO0 | JS1\_X | ADC node of axis 1 (R1, R5, C1) | Base |
| GPIO1 | JS1\_Y | ADC node of axis 2 (R2, R6, C2) | Shoulder |
| GPIO3 | JS2\_X | ADC node of axis 3 (R3, R7, C3) | Elbow |
| GPIO4 | JS2\_Y | ADC node of axis 4 (R4, R8, C4) | Wrist pitch |
| GPIO2 | BATT\_SENSE | R9 and R10 midpoint | Boot-sensitive pin. The node sits at 2.1 V at a 4.2 V cell. If the board ever fails to boot, remove this connection |
| GPIO6 | SDA | DISP1 SDA and R11 | Not GPIO8, which has the onboard LED |
| GPIO7 | SCL | DISP1 SCL and R12 | Not GPIO9, which is the BOOT button |
| GPIO10 | BTN\_MODE | JS1 SW | INPUT\_PULLUP, other side of the switch to GND |
| GPIO5 | BTN\_SELECT | JS2 SW | INPUT\_PULLUP |
| 5V | +5V | U3 output |  |
| 3V3 | +3V3 | JS1 and JS2 VCC, R11, R12 |  |

Leave GPIO8, GPIO9, GPIO20 and GPIO21 unconnected.

### 2.4 Nets

| Net | Connections |
| --- | --- |
| BATT\_RAW | BT1 plus, U2 B+ |
| GND\_BATT | BT1 minus, U2 B- |
| OUT\_P | U2 OUT+, F1 |
| BATT\_SW | F1 to SW1, then U3 IN+, R9 |
| +5V | U3 OUT+, U1 5V, DISP1 VCC, C8 |
| +3V3 | U1 3V3, JS1 VCC, JS2 VCC, R11, R12 |
| GND | U2 OUT-, U3 IN- and OUT-, U1 GND, DISP1 GND, JS1 and JS2 GND, R5 to R8, R10, C1 to C5, C8, switch returns |
| SDA, SCL | U1 GPIO6 and GPIO7, DISP1, R11 and R12 |
| AX1 to AX4 | Each joystick output through R1 to R4 to its ADC node, which carries R5 to R8, C1 to C4 and the GPIO |

### 2.5 Notes

- Charge with SW1 off. The TP4056 cannot tell load current from battery current, so charging with the unit on can stop early.
- Flash with SW1 off, powering the C3 from its own USB-C port.
- Firmware: show a low-battery warning at about 3.3 V. The DW01A cuts off near 2.4 V.

## 3. Robot circuit (ESP32-S3-CAM and 2S2P 18650)

### 3.1 Power path

The 2S2P pack connects to the protection board at B+, BM (the midpoint of the two series groups) and B-. The board's P- is the star ground, and P+ is the net PACK\_P. The 2S charger's output connects to PACK\_P and ground, so charging goes through the protection board. PACK\_P runs through F1 (10 A fuse) and SW\_MAIN to the net VBAT. VBAT feeds the 6 V regulator, the 5 V buck and the battery divider.

The 6 V regulator output goes to C2 and then through the E-stop's NC contact to the net +6V\_SERVO, which feeds the PCA9685 V+ terminal and C1. The 5 V buck feeds the ESP32-S3-CAM 5V pin, and the camera board's 3V3 pin feeds the PCA9685 VCC.

The charger sits ahead of the fuse and main switch, so SW\_MAIN off isolates the load. Still, never run the robot while charging: the charger would see the load current and might never finish.

### 3.2 Parts

| Ref | Part | Value | Note |
| --- | --- | --- | --- |
| BT1 | Four 18650 cells in holders, wired 2S2P | 7.4 V nominal | Same model and batch, within 0.05 V of each other before joining in parallel. High-drain cells if available |
| U\_BMS | 2S protection board with balancing | 15 A or more | Terminals B+, BM, B-, P+, P-, common charge and discharge port. BM goes to the midpoint between the series groups |
| U\_CHG | 2S Li-ion charger module, USB 5 V in | 8.40 V CC/CV out | Set 8.40 V with no cell connected, then check at the P+ and P- terminals. Charge current about 1 A |
| F1 | Mini blade fuse with holder | 10 A | Between PACK\_P and SW\_MAIN |
| SW\_MAIN | Rocker switch | 10 A DC or more |  |
| SW\_ESTOP | Latching mushroom E-stop, NC and NO contacts | 10 A | NC in series with the 6 V servo output; NO contact to a GPIO |
| REG1 | 6.0 V servo regulator | 8 A, input 6.0 to 8.4 V | See 3.5 |
| REG2 | MP1584EN buck module | 5.0 V out | Set before connecting U1 |
| U1 | ESP32-S3-CAM |  | 5V from REG2 |
| U\_PCA | PCA9685 servo driver module | address 0x40 | VCC from U1 3V3. V+ from +6V\_SERVO. OE to GND. Channels 0 to 4 are the joints, channel 5 the gripper |
| C1 | Electrolytic, low ESR | 2200 uF, 16 V | At the PCA9685 V+ terminal |
| C2 | Electrolytic, low ESR | 1000 uF, 16 V | At the REG1 output |
| R1, R2 | Resistors, 1% | 100 kohm, 33 kohm | VBAT to R1 to node to R2 to GND. At 8.4 V the node is 2.08 V |
| C3 | Capacitor | 100 nF | Across R2 |
| R3, LED1 | Resistor and red LED | 330 ohm | Fault and link indicator |
| C4 | Capacitor, optional | 100 nF | E-stop sense debounce |
| Wiring | 18 AWG for PACK\_P, VBAT, +6V and GND to the PCA9685; 22 AWG elsewhere |  | The balance wire (BM) can be 24 AWG |

### 3.3 Nets

| Net | Connections |
| --- | --- |
| PACK\_P | U\_BMS P+, U\_CHG OUT+, F1 |
| GND | U\_BMS P-, U\_CHG OUT-, REG1 and REG2 grounds, U1 GND, U\_PCA GND, C1, C2, R2, LED1 return, E-stop contact returns. One star point at the P- terminal |
| VBAT | SW\_MAIN output, REG1 IN+, REG2 IN+, R1 |
| +6V\_REG | REG1 OUT+, C2 plus, SW\_ESTOP NC input |
| +6V\_SERVO | SW\_ESTOP NC output, U\_PCA V+, C1 plus |
| +5V | REG2 OUT+, U1 5V |
| +3V3 | U1 3V3, U\_PCA VCC |
| I2C\_SDA, I2C\_SCL | U1 (pins from 3.4) to U\_PCA SDA and SCL |
| BATT\_SENSE | R1, R2 and C3 node to an ADC1 pin of U1 |
| ESTOP\_SENSE | SW\_ESTOP NO contact to U1 (INPUT\_PULLUP), other side to GND |
| LED\_FAULT | U1 pin to R3 to LED1 to GND |
| SERVO0 to SERVO5 | U\_PCA servo headers (signal, V+, GND) |

### 3.4 ESP32-S3-CAM pins to assign

| Signal | Needs | Rule |
| --- | --- | --- |
| I2C\_SDA and I2C\_SCL | Two free GPIOs | Not camera, PSRAM, flash, USB or strapping pins |
| BATT\_SENSE | A free ADC1 pin (GPIO1 to GPIO10) | ADC2 is unreliable while WiFi runs |
| ESTOP\_SENSE | Any free GPIO with an internal pull-up |  |
| LED\_FAULT | Any free GPIO, or the board's own LED if it is exposed |  |

Camera data pins differ from board to board, and on some boards GPIO8 and GPIO9 are camera lines, so do not copy the draft's I2C pins. Strapping pins on the S3 are GPIO0, GPIO3, GPIO45 and GPIO46. USB uses GPIO19 and GPIO20. Boards with octal PSRAM use GPIO35 to GPIO37. Tell me or Gemini your exact board model and the pins can be locked.

### 3.5 Servo regulator headroom (decision needed)

A 2S Li-ion pack runs from 8.4 V full to about 6.0 V empty. The XL4015 chip is specified from 8 V in, and module listings that quote 4 V still need about 1.5 V above the output, so a 6 V output needs roughly 7.5 V in. In the lower half of the discharge a plain XL4015 module can sag or shut down and the arm goes limp. Options:

- **A (recommended):** a buck-boost module rated 8 A at 6 V that accepts 5 to 9 V in. LTC3780-based modules are the common type; check the real current rating and heat.
- **B:** keep the XL4015 for the demo and set the firmware low-battery cutoff at about 7.6 V. It works, but wastes much of the pack.
- **C:** a 3S2P pack (9.0 to 12.6 V) with a 3S protection board and charger. The XL4015 and MP1584 stay in range.

Whichever you pick, bench-sweep it: a bench supply from 8.4 V down to 6.0 V in 0.2 V steps at about 2 A load, noting where +6V\_SERVO falls under 5.7 V.

### 3.6 Charging notes

- Check that the charger draws nothing from the pack when USB is unplugged (measure pack current). If it does, add a Schottky diode of 3 A or more in series with its output and raise its setpoint so the protection board sees 8.40 V.
- Charge on a non-flammable surface and stay with it the first few times.
- Keep the balance wire (BM) short and fused by the protection board only; never swap B+ and BM.

## 4. KiCad structure

- **Handheld:** one schematic with sheets Power (BT1, U2, F1, SW1, U3, C8), MCU (U1), Inputs (JS1, JS2, dividers, buttons) and Display (DISP1, pull-ups).
- **Robot:** sheets Power (BT1, U\_BMS, U\_CHG, F1, SW\_MAIN, REG1, REG2, capacitors, battery divider), Actuation (SW\_ESTOP, U\_PCA, servo headers) and MCU (U1, LED, sense lines).
- Model each module as a generic pin-header symbol and put the module name and pinout in the symbol fields. Name nets exactly as in the tables above.
- Add PWR\_FLAG to BATT\_RAW, GND, +5V, +3V3, PACK\_P, VBAT and +6V\_SERVO so the ERC does not complain about undriven power pins.
- Measure every module with calipers before choosing its footprint (the Super Mini is about 22.5 by 18 mm, but check yours).
- Layout: 2 to 3 mm traces or pours for PACK\_P, VBAT, +6V and GND; keep the ADC and I2C traces away from regulators and servo power.

## 5. Bench checks before power-on

**Handheld**

1. With a meter, check there is no short between +5V and GND, and that BATT\_SW connects to OUT+ only through the switch.
2. Cell in and switch on with no other modules: set U3 to 5.00 V, then connect U1 and DISP1.
3. Check SDA and SCL idle at 3.3 V, each ADC node reads 2.4 V or less at full stick deflection, and the GPIO2 node reads 2.1 V at a 4.2 V cell.
4. Switch off, plug the TP4056 into USB and confirm it shows charging.

**Robot**

1. Before connecting cells, check for shorts and the polarity of every module with a meter.
2. Bench supply at 7.4 V with a 200 mA limit: set REG2 to 5.0 V and REG1 to 6.0 V with no servos connected.
3. Set the charger to 8.40 V with no cell connected.
4. Measure each series group of the pack (4.1 to 4.2 V) before connecting the protection board, and check the BM tap.
5. Add U1 and the PCA9685, then servos one at a time. Confirm I2C at 3.3 V, and test the E-stop cut and re-arm (the arm must not jump when re-armed).
6. Run the section 3.5 sweep, then a brownout test with all joints moving while the camera streams.

## 6. Prompt to give Gemini

Paste the six uploaded files with this prompt. It updates the firmware and hardware plans without letting Gemini change anything else.

```
CONTEXT: You previously produced these files for my robotic-arm project: HARDWARE_DESIGN_REVIEW_REPORT.md, schematic_descriptions.md, bom_handheld.csv, bom_robot.csv, handheld_netlist.net, robot_netlist.net, plus the firmware, ESP-NOW and UDP protocol plans. I attach the current versions. Update them with ONLY the decisions below. Keep everything else unchanged and list every place you touched.

FINAL DECISIONS
1. Handheld MCU is an ESP32-C3 Super Mini (not ESP32-S3). Pin map: joystick axes GPIO0, 1, 3, 4 (ADC1); battery sense GPIO2 (100k/100k divider, boot-sensitive); I2C SDA GPIO6 and SCL GPIO7; buttons GPIO10 and GPIO5 (INPUT_PULLUP); GPIO8, 9, 20, 21 unused. The C3 ADC reads only to about 2.5 V at 11 dB, so each joystick axis uses a 2.2k series resistor plus 5.6k to ground with 100 nF (about 2.4 V maximum). Use analogReadMilliVolts. Build target is ESP32-C3 with USB CDC on boot. ESP-NOW on WiFi channel 1.
2. Handheld power: one 18650 cell on a TP4056 USB-C module with DW01A. The cell connects only to B+ and B-. The load runs from OUT+ and OUT-: OUT+ to a 1.5 A PTC to a switch rated 2 A or more to an MT3608 boost (5.00 V) to the C3 5V pin and LCD VCC; all grounds to OUT-. Remove the reverse-polarity MOSFET and its gate parts. Remove the LCD backpack pull-ups and use 4.7k pull-ups to 3.3 V. Switch off while charging or flashing.
3. Robot power: 2S2P 18650 pack (7.4 V nominal, 6.0 to 8.4 V), 2S protection board with balancing (B+, BM, B-, P+, P-), 2S 8.4 V charger module wired to P+ and P-, then a 10 A fuse, a 10 A main switch and the VBAT net. Remove the reverse-polarity MOSFET, zener and gate resistor. Use keyed XT60 connectors.
4. Robot rails: 5 V from an MP1584EN buck to the ESP32-S3-CAM 5V pin; PCA9685 VCC from the ESP32-S3-CAM 3V3 pin (not 5 V) so I2C stays at 3.3 V. The 6 V servo regulator must work from 6.0 to 8.4 V in: replace the XL4015 (8 V minimum input) with a buck-boost or low-dropout 8 A module, and give me a bench sweep procedure and a firmware low-battery threshold. E-stop NC contact in series with the 6 V servo output; NO contact to a GPIO with INPUT_PULLUP; the arm must not jump when the E-stop is released.
5. Robot pins: do NOT assume GPIO8 and GPIO9 for I2C (they are camera data pins on some boards). First ask me for the exact ESP32-S3-CAM board model, then assign SDA, SCL, an ADC1 battery pin, E-stop sense and a fault LED from pins that are free on that board.
6. Servos: 6 in total = 5 joints plus the gripper, on PCA9685 channels 0 to 5. Update the URDF and protocol assumptions to match.
7. Protocol: the command packet carries 5 joint targets (int16 milliradians), a gripper target, flags, reach status, sequence number and CRC-16. The feedback packet carries 5 joint positions, pack voltage in mV, status flags, sequence number and CRC-16. Recompute both struct sizes by adding the fields; do not copy my old byte counts (the feedback packet was wrongly listed as 20 bytes). Use packed structs and add static_assert checks on sizeof.
8. Battery thresholds: handheld warning at 3.3 V per cell; robot warning at 6.8 V and cutoff at 6.4 V (adjust after the regulator sweep). Charging happens with the unit switched off.

OUTPUT, in this order
A. A change log table: file, section, old value, new value, reason.
B. The full updated files: both BOMs (CSV), both KiCad netlists (.net), schematic_descriptions.md, the review report (re-run its checklist on the new design), pins.h for each unit, and protocol.h.
C. A pin-conflict table for each MCU: every GPIO used, its function, and any strapping, camera, PSRAM, USB or ADC2 conflict.
D. A power budget per rail at 6.0 V, 7.4 V and 8.4 V pack voltage for the robot, and at 3.0 V, 3.7 V and 4.2 V for the handheld.
E. At most 5 open questions.

RULES: do not add parts without telling me why; prefer fewer parts; mark anything you are unsure about as UNVERIFIED instead of guessing; never reuse a net name for two different nets.
```

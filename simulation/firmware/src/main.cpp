/**
 * @file main.cpp
 * @brief Wokwi Firmware Simulation: Handheld Controller & Robot Logic Loopback
 * 
 * Demonstrates:
 * 1. Handheld Controller: 4 ADC1 axes, 2 debounced buttons, I2C LCD, Mode FSM.
 * 2. Protocol serialization: Binary struct + CRC-16 sent at 20 Hz via Serial1 TX (GPIO 17).
 * 3. Robot Controller: Serial1 RX (GPIO 18) frame parser, 300 ms Watchdog timer.
 * 4. Actuation: Slew-rate-limited servo positioning on GPIO 7 (simulates joint movement).
 * 
 * Hardware Loopback: Pin 17 (TX1) is jumpered to Pin 18 (RX1).
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include "protocol.h"

// ================= Pin Assignments (ESP32-S3) =================
// ADC1 Only (ADC2 conflicts with Wi-Fi / ESP-NOW radio)
static const uint8_t PIN_JOY1_X = 1; // ADC1_CH0 (Base / Joint 1)
static const uint8_t PIN_JOY1_Y = 2; // ADC1_CH1 (Shoulder / Joint 2)
static const uint8_t PIN_JOY2_X = 3; // ADC1_CH2 (Elbow / Joint 3)
static const uint8_t PIN_JOY2_Y = 4; // ADC1_CH3 (Wrist Pitch / Joint 4)

static const uint8_t PIN_BTN_MODE = 5; // Left joystick push switch (Mode toggle)
static const uint8_t PIN_BTN_GRIP = 6; // Right joystick push switch (Grip toggle)

static const uint8_t PIN_SERVO_TEST = 7; // Direct PWM servo output
static const uint8_t PIN_I2C_SDA    = 8; // I2C SDA for PCF8574 LCD backpack
static const uint8_t PIN_I2C_SCL    = 9; // I2C SCL for PCF8574 LCD backpack
static const uint8_t PIN_LED_FAULT  = 10; // Watchdog Trip / Fault LED

static const uint8_t PIN_UART1_TX = 17; // Handheld transmitter
static const uint8_t PIN_UART1_RX = 18; // Robot receiver (Loopback jumper to Pin 17)

// ================= Constants & Configuration =================
static const uint32_t TX_INTERVAL_MS   = 50;  // 20 Hz transmission rate
static const uint32_t LCD_INTERVAL_MS  = 200; // 5 Hz display update rate
static const uint32_t WATCHDOG_TIMEOUT = 300; // 300 ms safety timeout
static const int16_t  ADC_DEADBAND     = 180; // Deadband around center ~2048

// ================= Peripherals =================
LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo testServo;

// ================= Global States =================
// Handheld State
ControlMode currentMode = MODE_MANUAL_LOWER;
bool gripperClosed = false;
uint16_t packetSeqCounter = 0;
bool simulateLinkDropout = false; // Set via Serial monitor 'k' to test watchdog

// Robot Receiver State
uint32_t lastPacketReceivedTime = 0;
bool watchdogFault = false;
float currentServoAngle = 90.0f;
float targetServoAngle = 90.0f;
const float MAX_SLEW_DEG_PER_SEC = 90.0f; // Slew rate limiter to prevent current spikes

// ================= Helper Functions =================

/**
 * @brief Reads an ADC1 pin and maps 12-bit ADC [0, 4095] to normalized [-1000, +1000].
 */
int16_t readNormalizedAxis(uint8_t pin) {
    int32_t raw = analogRead(pin);
    int32_t centered = raw - 2048; // Nominal mid-point
    if (abs(centered) < ADC_DEADBAND) {
        return 0;
    }
    // Scale non-deadband region to [-1000, +1000]
    if (centered > 0) {
        return (int16_t)(((centered - ADC_DEADBAND) * 1000) / (2047 - ADC_DEADBAND));
    } else {
        return (int16_t)(((centered + ADC_DEADBAND) * 1000) / (2048 - ADC_DEADBAND));
    }
}

/**
 * @brief Debounces an active-low momentary pushbutton.
 */
bool checkButtonPressed(uint8_t pin, uint32_t &lastDebounceTime, bool &lastState) {
    bool currentReading = (digitalRead(pin) == LOW);
    bool pressed = false;
    if (currentReading != lastState) {
        lastDebounceTime = millis();
    }
    if ((millis() - lastDebounceTime) > 40) { // 40 ms debounce window
        if (currentReading && !lastState) {
            pressed = true;
        }
    }
    lastState = currentReading;
    return pressed;
}

// ================= Setup =================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== 6-DOF ARM SIMULATION PREP: WOKWI ESP32-S3 ===");

    // Configure ADC1
    analogReadResolution(12);
    pinMode(PIN_JOY1_X, INPUT);
    pinMode(PIN_JOY1_Y, INPUT);
    pinMode(PIN_JOY2_X, INPUT);
    pinMode(PIN_JOY2_Y, INPUT);

    // Configure Buttons
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_GRIP, INPUT_PULLUP);
    pinMode(PIN_LED_FAULT, OUTPUT);
    digitalWrite(PIN_LED_FAULT, LOW);

    // Configure I2C LCD
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    lcd.init();
    lcd.backlight();
    lcd.setCursor(0, 0);
    lcd.print("6-DOF ARM INIT");
    lcd.setCursor(0, 1);
    lcd.print("ESP32-S3 READY");

    // Configure Hardware Serial1 for Loopback (TX1 -> RX1)
    Serial1.begin(115200, SERIAL_8N1, PIN_UART1_RX, PIN_UART1_TX);

    // Configure Servo PWM
    ESP32PWM::allocateTimer(0);
    testServo.setPeriodHertz(50); // 50 Hz analog servo PWM
    testServo.attach(PIN_SERVO_TEST, 500, 2500);
    testServo.write((int)currentServoAngle);

    lastPacketReceivedTime = millis();
    Serial.println("System initialized. Press 'k' in Serial to kill loopback (test watchdog).");
}

// ================= Main Loop =================
void loop() {
    static uint32_t lastTxTime = 0;
    static uint32_t lastLcdTime = 0;
    static uint32_t lastLoopTime = 0;
    static uint32_t lastBtnModeTime = 0;
    static uint32_t lastBtnGripTime = 0;
    static bool lastBtnModeState = false;
    static bool lastBtnGripState = false;

    uint32_t now = millis();
    float dt = (now - lastLoopTime) / 1000.0f;
    lastLoopTime = now;

    // --- Serial Command Interface for User Testing ---
    if (Serial.available()) {
        char ch = Serial.read();
        if (ch == 'k' || ch == 'K') {
            simulateLinkDropout = !simulateLinkDropout;
            Serial.printf("[TEST] Radio link dropout simulated: %s\n", simulateLinkDropout ? "ACTIVE (Link Cut)" : "RESTORED");
        }
    }

    // --- 1. Handheld Subsystem: Read Inputs & Update FSM ---
    if (checkButtonPressed(PIN_BTN_MODE, lastBtnModeTime, lastBtnModeState)) {
        if (currentMode == MODE_MANUAL_LOWER) {
            currentMode = MODE_MANUAL_UPPER;
        } else if (currentMode == MODE_MANUAL_UPPER) {
            currentMode = MODE_ROS_AUTO;
        } else {
            currentMode = MODE_MANUAL_LOWER;
        }
        Serial.printf("[HANDHELD] Mode changed to: %d\n", (int)currentMode);
    }

    if (checkButtonPressed(PIN_BTN_GRIP, lastBtnGripTime, lastBtnGripState)) {
        gripperClosed = !gripperClosed;
        Serial.printf("[HANDHELD] Gripper toggled: %s\n", gripperClosed ? "CLOSED" : "OPEN");
    }

    // --- 2. Handheld Subsystem: 20 Hz Packet Transmission ---
    if (now - lastTxTime >= TX_INTERVAL_MS) {
        lastTxTime = now;

        ArmControlPacket pkt;
        pkt.magic[0] = PACKET_MAGIC_BYTE1;
        pkt.magic[1] = PACKET_MAGIC_BYTE2;
        pkt.version  = PROTOCOL_VERSION;
        pkt.seq      = ++packetSeqCounter;
        pkt.mode     = (uint8_t)currentMode;
        pkt.axes[0]  = readNormalizedAxis(PIN_JOY1_X);
        pkt.axes[1]  = readNormalizedAxis(PIN_JOY1_Y);
        pkt.axes[2]  = readNormalizedAxis(PIN_JOY2_X);
        pkt.axes[3]  = readNormalizedAxis(PIN_JOY2_Y);
        pkt.buttons  = (currentMode == MODE_ROS_AUTO ? 0x04 : 0x00) | (gripperClosed ? 0x02 : 0x00);

        // CRC calculated across payload preceding CRC field
        pkt.crc = calculate_crc16((const uint8_t *)&pkt, sizeof(ArmControlPacket) - sizeof(uint16_t));

        // Transmit over Serial1 loopback unless intentional dropout test is active
        if (!simulateLinkDropout) {
            Serial1.write((const uint8_t *)&pkt, sizeof(ArmControlPacket));
        }
    }

    // --- 3. Robot Subsystem: Receiver Frame Parsing ---
    static uint8_t rxBuffer[sizeof(ArmControlPacket)];
    static uint8_t rxIndex = 0;
    static enum { STATE_SYNC1, STATE_SYNC2, STATE_PAYLOAD } parseState = STATE_SYNC1;

    while (Serial1.available()) {
        uint8_t b = Serial1.read();
        switch (parseState) {
            case STATE_SYNC1:
                if (b == PACKET_MAGIC_BYTE1) {
                    rxBuffer[0] = b;
                    parseState = STATE_SYNC2;
                }
                break;
            case STATE_SYNC2:
                if (b == PACKET_MAGIC_BYTE2) {
                    rxBuffer[1] = b;
                    rxIndex = 2;
                    parseState = STATE_PAYLOAD;
                } else {
                    parseState = STATE_SYNC1;
                }
                break;
            case STATE_PAYLOAD:
                rxBuffer[rxIndex++] = b;
                if (rxIndex >= sizeof(ArmControlPacket)) {
                    // Frame complete: verify CRC
                    ArmControlPacket *recvPkt = (ArmControlPacket *)rxBuffer;
                    uint16_t computedCrc = calculate_crc16((const uint8_t *)recvPkt, sizeof(ArmControlPacket) - sizeof(uint16_t));
                    if (computedCrc == recvPkt->crc && recvPkt->version == PROTOCOL_VERSION) {
                        // Valid packet received: feed watchdog
                        lastPacketReceivedTime = millis();
                        watchdogFault = false;
                        digitalWrite(PIN_LED_FAULT, LOW);

                        // If in manual mode, Joy1_Y commands Joint 2 (Base/Shoulder test angle)
                        if (recvPkt->mode == MODE_MANUAL_LOWER) {
                            // Map axis [-1000, 1000] to angle [0, 180]
                            targetServoAngle = 90.0f + (recvPkt->axes[1] * 90.0f / 1000.0f);
                        }
                    } else {
                        Serial.println("[ROBOT] CRC Mismatch / Frame Corrupted!");
                    }
                    parseState = STATE_SYNC1;
                }
                break;
        }
    }

    // --- 4. Robot Subsystem: 300 ms Watchdog Check ---
    if ((millis() - lastPacketReceivedTime) > WATCHDOG_TIMEOUT) {
        if (!watchdogFault) {
            watchdogFault = true;
            Serial.printf("[ROBOT SAFETY] WATCHDOG TIMEOUT (>300ms)! Freezing servos.\n");
        }
        // Visual alarm
        digitalWrite(PIN_LED_FAULT, (millis() / 150) % 2); // Rapid 3.3 Hz blink
        // Safety action: lock target to current angle to prevent drift
        targetServoAngle = currentServoAngle;
    }

    // --- 5. Robot Subsystem: Slew Rate Limiter & Servo Update ---
    float maxAngleDelta = MAX_SLEW_DEG_PER_SEC * dt;
    if (targetServoAngle > currentServoAngle) {
        currentServoAngle += min(targetServoAngle - currentServoAngle, maxAngleDelta);
    } else if (targetServoAngle < currentServoAngle) {
        currentServoAngle -= min(currentServoAngle - targetServoAngle, maxAngleDelta);
    }
    testServo.write((int)currentServoAngle);

    // --- 6. Handheld Subsystem: 5 Hz LCD Refresh ---
    if (now - lastLcdTime >= LCD_INTERVAL_MS) {
        lastLcdTime = now;
        lcd.setCursor(0, 0);
        switch (currentMode) {
            case MODE_MANUAL_LOWER: lcd.print("M:MAN_LOWER "); break;
            case MODE_MANUAL_UPPER: lcd.print("M:MAN_UPPER "); break;
            case MODE_ROS_AUTO:     lcd.print("M:ROS_AUTO  "); break;
            default:                lcd.print("M:UNKNOWN   "); break;
        }
        lcd.print(gripperClosed ? "[G:X]" : "[G:O]");

        lcd.setCursor(0, 1);
        if (watchdogFault) {
            lcd.print("LINK LOST! STOP ");
        } else {
            char buf[17];
            snprintf(buf, sizeof(buf), "S:%03d A1:%03d", (int)currentServoAngle, (int)readNormalizedAxis(PIN_JOY1_Y));
            lcd.print(buf);
        }
    }
}

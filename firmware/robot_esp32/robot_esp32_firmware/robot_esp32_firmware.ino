/**
 * @file robot_esp32_firmware.ino
 * @brief ESP32-S3-CAM Robot Firmware: Binary UDP Receiver, ESP-NOW & PCA9685 Driver
 * 
 * Target: ESP32-S3-CAM (Arduino / PlatformIO)
 * Peripherals:
 *  - I2C (SDA: GPIO 8, SCL: GPIO 9) -> PCA9685 16-ch 12-bit PWM
 *  - ADC1 (GPIO 1) -> 2S LiPo Battery Divider (100k / 47k)
 *  - E-Stop Sense (GPIO 2) -> Active-Low Emergency Stop feedback
 *  - Wi-Fi SoftAP (SSID: ROBOT_ARM_AP, Channel 1, IP: 192.168.4.1)
 *  - UDP Socket: Port 8888 (Control receiver & Telemetry sender)
 *  - ESP-NOW: Receives Handheld joysticks & buttons on Channel 1
 * 
 * Core Rule: Manual input from the handheld ALWAYS overrides ROS commands.
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include "protocol.h"

// ================= Pin Assignments (ESP32-S3-CAM) =================
// Non-camera pins reserved for robot control (Matches Verified Hardware Schematic)
static const uint8_t PIN_I2C_SDA     = 8;  // I2C SDA for PCA9685 (IO8)
static const uint8_t PIN_I2C_SCL     = 9;  // I2C SCL for PCA9685 (IO9)
static const uint8_t PIN_ADC_BATTERY = 1;  // ADC1_CH0 Battery divider (IO1)
static const uint8_t PIN_STATUS_LED  = 21; // Red Status / Heartbeat LED (IO21)
// Note: IO2 is unallocated / FREE in hardware schematic for optional extension

// PCA9685 I2C Address & Register definitions
static const uint8_t PCA9685_ADDR    = 0x40;
static const uint8_t PCA9685_MODE1   = 0x00;
static const uint8_t PCA9685_PRESCALE= 0xFE;
static const uint8_t PCA9685_LED0_ON = 0x06;

// Servos: Channels 0-5 = Arm Joints 1-6; Channel 6 = Gripper Claw
static const uint8_t NUM_SERVOS = 7;
static const uint16_t SERVO_MIN_US = 500;  // 0 degrees
static const uint16_t SERVO_MAX_US = 2500; // 180 degrees

// ================= Global Communication Objects =================
WiFiUDP udpServer;
IPAddress laptopIp(192, 168, 4, 2); // Default laptop client IP on SoftAP
uint16_t laptopPort = DEFAULT_PC_UDP_PORT;

// Handheld Control Packet Structure (from ESP-NOW)
struct __attribute__((packed)) HandheldControlPacket {
    uint8_t  magic[2];     // 0xAA, 0x55
    uint8_t  version;
    uint16_t seq;
    uint8_t  mode;         // 0: MANUAL_A, 1: MANUAL_B, 2: ROS
    int16_t  axes[4];      // -1000 to +1000
    uint8_t  buttons;      // Bit 0: Mode, Bit 1: Grip
    uint16_t crc;
};

// ================= System State Machine =================
RobotOperatingMode activeMode = MODE_MANUAL_A;
RobotFaultCode activeFault = FAULT_NONE;

uint32_t lastUdpRxTime = 0;
uint32_t lastEspNowRxTime = 0;
uint32_t lastTelemetryTxTime = 0;
uint16_t telemetrySeq = 0;

// Joint angles in radians [-pi, +pi]
float currentJoints[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float targetJoints[6]  = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float currentGripper   = 0.0f; // 0.0 (open) to 1.0 (closed)
float targetGripper    = 0.0f;

const float MAX_SLEW_RAD_PER_SEC = 1.57f; // ~90 deg/s slew cap

// Handheld stick deadband threshold
static const int16_t HANDHELD_OVERRIDE_THRESHOLD = 250;

// ================= Low-Level PCA9685 Driver =================
void writePcaRegister(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

void initPca9685() {
    writePcaRegister(PCA9685_MODE1, 0x00); // Normal mode
    delay(5);
    // Set 50 Hz PWM frequency: 25MHz / (4096 * 50Hz) - 1 ≈ 121 (0x79)
    writePcaRegister(PCA9685_MODE1, 0x10); // Sleep mode to set prescale
    writePcaRegister(PCA9685_PRESCALE, 0x79);
    writePcaRegister(PCA9685_MODE1, 0x00); // Wake
    delay(5);
    writePcaRegister(PCA9685_MODE1, 0xa1); // Auto-increment, restart
}

void setServoPulse(uint8_t channel, uint16_t microseconds) {
    if (channel >= 16) return;
    // Map microseconds (500 to 2500) to 12-bit PCA9685 ticks (0 to 4095) for 20ms period
    uint16_t offTick = (uint16_t)(((uint32_t)microseconds * 4096) / 20000);
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(PCA9685_LED0_ON + 4 * channel);
    Wire.write(0);          // ON LSB
    Wire.write(0);          // ON MSB
    Wire.write(offTick & 0xFF);         // OFF LSB
    Wire.write((offTick >> 8) & 0xFF);  // OFF MSB
    Wire.endTransmission();
}

// ================= Conversion Helpers =================
uint16_t radiansToMicroseconds(float rad, float min_rad, float max_rad) {
    float clamped = constrain(rad, min_rad, max_rad);
    float norm = (clamped - min_rad) / (max_rad - min_rad);
    return (uint16_t)(SERVO_MIN_US + norm * (SERVO_MAX_US - SERVO_MIN_US));
}

uint16_t readBatteryMillivolts() {
    uint32_t raw = analogRead(PIN_ADC_BATTERY);
    // 12-bit ADC (3.3V reference) across 100k / 47k divider: V_in = V_adc * (147 / 47)
    // Factor: (raw / 4095) * 3.3 * (147 / 47) * 1000
    return (uint16_t)((raw * 2516) / 1000);
}

// ================= ESP-NOW Callback (Handheld Input) =================
void onEspNowDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    if (len != sizeof(HandheldControlPacket)) return;
    HandheldControlPacket *pkt = (HandheldControlPacket *)data;

    // Verify CRC
    uint16_t crc = calculate_crc16(data, len - sizeof(uint16_t));
    if (crc != pkt->crc) return;

    lastEspNowRxTime = millis();

    // Mode authority check
    if (pkt->mode == 0) activeMode = MODE_MANUAL_A;
    else if (pkt->mode == 1) activeMode = MODE_MANUAL_B;
    else if (pkt->mode == 2) activeMode = MODE_ROS;

    // RULE 1: If Handheld is in manual mode, drive directly
    if (activeMode == MODE_MANUAL_A) {
        // Joy1 X & Y control Joints 1 & 2; Joy2 X & Y control Joints 3 & 4
        targetJoints[0] += (pkt->axes[0] / 1000.0f) * 0.05f;
        targetJoints[1] += (pkt->axes[1] / 1000.0f) * 0.05f;
        targetJoints[2] += (pkt->axes[2] / 1000.0f) * 0.05f;
        targetJoints[3] += (pkt->axes[3] / 1000.0f) * 0.05f;
        activeFault = FAULT_MANUAL_OVERRIDE;
    } else if (activeMode == MODE_MANUAL_B) {
        // Joy1 X controls Joint 5 (Roll); Joy2 Y controls Joint 6 (Wrist Flex / Gripper)
        targetJoints[4] += (pkt->axes[0] / 1000.0f) * 0.05f;
        targetGripper   += (pkt->axes[3] / 1000.0f) * 0.05f;
        activeFault = FAULT_MANUAL_OVERRIDE;
    } else if (activeMode == MODE_ROS) {
        // RULE 2: If in ROS mode, BUT operator moves a stick, INSTANTLY OVERRIDE!
        if (abs(pkt->axes[0]) > HANDHELD_OVERRIDE_THRESHOLD ||
            abs(pkt->axes[1]) > HANDHELD_OVERRIDE_THRESHOLD ||
            abs(pkt->axes[2]) > HANDHELD_OVERRIDE_THRESHOLD ||
            abs(pkt->axes[3]) > HANDHELD_OVERRIDE_THRESHOLD) {
            activeMode = MODE_MANUAL_A;
            activeFault = FAULT_MANUAL_OVERRIDE;
            Serial.println("[SAFETY] Handheld joystick touched! Preempting ROS authority.");
        }
    }
}

// ================= Setup =================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== 6-DOF ROBOT UNIT FIRMWARE (UDP + ESP-NOW) ===");

    pinMode(PIN_ESTOP_SENSE, INPUT_PULLUP);
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    analogReadResolution(12);

    // Initialize I2C and PCA9685
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    initPca9685();
    Serial.println("PCA9685 initialized @ 50 Hz PWM.");

    // 1. Configure Wi-Fi SoftAP on Channel 1
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP("ROBOT_ARM_AP", "harvest123", 1, 0, 4); // Fixed Channel 1
    delay(100);
    Serial.print("SoftAP running. Robot IP: ");
    Serial.println(WiFi.softAPIP());

    // 2. Configure UDP Server on Port 8888
    udpServer.begin(DEFAULT_ROBOT_UDP_PORT);
    Serial.printf("UDP Server listening on port %d\n", DEFAULT_ROBOT_UDP_PORT);

    // 3. Configure ESP-NOW on the same Channel 1
    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onEspNowDataRecv);
        Serial.println("ESP-NOW initialized successfully on Channel 1.");
    } else {
        Serial.println("ESP-NOW initialization failed!");
    }

    lastUdpRxTime = millis();
}

// ================= Main Loop =================
void loop() {
    uint32_t now = millis();
    static uint32_t lastLoopTime = 0;
    float dt = (now - lastLoopTime) / 1000.0f;
    lastLoopTime = now;

    // --- 1. Battery Voltage & E-Stop Checks ---
    uint16_t batteryMv = readBatteryMillivolts();
    if (batteryMv < 6400 && batteryMv > 4000) { // < 6.4V for 2S LiPo cutoff
        activeFault = FAULT_BROWNOUT_DETECTED;
    }
    if (digitalRead(PIN_ESTOP_SENSE) == LOW) {
        activeFault = FAULT_HARDWARE_ESTOP;
    }

    // --- 2. Process Incoming UDP Packets from Laptop (ROS 2) ---
    int packetSize = udpServer.parsePacket();
    if (packetSize > 0) {
        uint8_t buffer[64];
        int bytesRead = udpServer.read(buffer, sizeof(buffer));

        if (bytesRead == sizeof(UdpJointCommandPacket)) {
            UdpJointCommandPacket *cmd = (UdpJointCommandPacket *)buffer;
            
            // Check Magic & Version
            if (cmd->magic[0] == UDP_MAGIC_0 && cmd->magic[1] == UDP_MAGIC_1 &&
                cmd->version == UDP_PROTOCOL_VERSION) {
                
                uint16_t computedCrc = calculate_crc16(buffer, sizeof(UdpJointCommandPacket) - sizeof(uint16_t));
                if (computedCrc == cmd->crc) {
                    lastUdpRxTime = now;
                    laptopIp = udpServer.remoteIP();
                    laptopPort = udpServer.remotePort();

                    // Check for E-Stop Command
                    if (cmd->cmd_type == CMD_EMERGENCY_STOP || (cmd->flags & 0x01)) {
                        activeFault = FAULT_HARDWARE_ESTOP;
                    }

                    // RULE 3: Accept ROS targets ONLY if activeMode == MODE_ROS
                    if (activeMode == MODE_ROS && activeFault == FAULT_NONE) {
                        for (int i = 0; i < 6; ++i) {
                            targetJoints[i] = (float)cmd->joint_targets[i] / 1000.0f;
                        }
                        targetGripper = (float)cmd->gripper_target / 1000.0f;
                    }
                } else {
                    activeFault = FAULT_CRC_CORRUPTION;
                }
            }
        }
    }

    // --- 3. Watchdog Check (300 ms) in ROS Mode ---
    if (activeMode == MODE_ROS) {
        if ((now - lastUdpRxTime) > WATCHDOG_TIMEOUT_MS) {
            activeFault = FAULT_WATCHDOG_TIMEOUT;
            // Freeze target angles at current positions to halt motion
            for (int i = 0; i < 6; ++i) targetJoints[i] = currentJoints[i];
            targetGripper = currentGripper;
        }
    }

    // --- 4. Slew Rate Limiter & PCA9685 Servo Drive ---
    if (activeFault != FAULT_HARDWARE_ESTOP && activeFault != FAULT_BROWNOUT_DETECTED) {
        float maxDelta = MAX_SLEW_RAD_PER_SEC * dt;
        for (int i = 0; i < 6; ++i) {
            if (targetJoints[i] > currentJoints[i]) {
                currentJoints[i] += min(targetJoints[i] - currentJoints[i], maxDelta);
            } else if (targetJoints[i] < currentJoints[i]) {
                currentJoints[i] -= min(currentJoints[i] - targetJoints[i], maxDelta);
            }
            // Drive PCA9685 Channel 0 to 5 (assuming ±pi/2 or specific joint limits)
            uint16_t pulse = radiansToMicroseconds(currentJoints[i], -2.79f, 2.79f);
            setServoPulse(i, pulse);
        }

        // Gripper (Channel 6): [0.0, 1.0] -> [500, 2500] us
        if (targetGripper > currentGripper) currentGripper += min(targetGripper - currentGripper, maxDelta);
        else if (targetGripper < currentGripper) currentGripper -= min(currentGripper - targetGripper, maxDelta);
        setServoPulse(6, (uint16_t)(SERVO_MIN_US + currentGripper * (SERVO_MAX_US - SERVO_MIN_US)));

        digitalWrite(PIN_STATUS_LED, (activeFault == FAULT_NONE) ? LOW : ((now / 200) % 2));
    }

    // --- 5. Transmit Telemetry Back to Laptop (20 Hz) ---
    if (now - lastTelemetryTxTime >= 50) {
        lastTelemetryTxTime = now;

        UdpJointFeedbackPacket fb;
        fb.magic[0]     = UDP_MAGIC_0;
        fb.magic[1]     = UDP_MAGIC_1;
        fb.version      = UDP_PROTOCOL_VERSION;
        fb.length       = sizeof(UdpJointFeedbackPacket);
        fb.resp_type    = RESP_TELEMETRY;
        fb.seq          = ++telemetrySeq;
        fb.timestamp_ms = now;
        fb.mode         = (uint8_t)activeMode;
        fb.fault_code   = (uint8_t)activeFault;

        for (int i = 0; i < 6; ++i) {
            fb.joint_feedback[i] = (int16_t)round(currentJoints[i] * 1000.0f);
        }
        fb.gripper_feedback = (int16_t)round(currentGripper * 1000.0f);
        fb.battery_mv       = batteryMv;
        fb.crc = calculate_crc16((const uint8_t *)&fb, sizeof(fb) - sizeof(uint16_t));

        udpServer.beginPacket(laptopIp, laptopPort);
        udpServer.write((const uint8_t *)&fb, sizeof(fb));
        udpServer.endPacket();
    }
}

/**
 * @file main.cpp
 * @brief Unit 1: Handheld Controller Firmware (ESP32-C3 Super Mini)
 * 
 * Target: ESP32-C3 Super Mini (Arduino Framework + USB CDC on Boot)
 * Power Architecture: S-20-5 5.0V PSU / USB-C 5V (No batteries)
 * 
 * Features:
 * - 4 Analog Joystick axes on ADC1 (KY-023 powered from 3V3 pin, read via analogReadMilliVolts)
 * - 2 Debounced pushbuttons (Mode Switch on GPIO10, Gripper Select on GPIO5)
 * - 4-State Mode Machine: JOINT A, JOINT B, ROS, DRIVE
 * - 16x4 I2C LCD on GPIO6 (SDA) & GPIO7 (SCL) @ 100 kHz (X-marquee scrolling, auto 0x27 / 0x3F)
 * - 50 Hz (20 ms) ESP-NOW transmission on Wi-Fi Channel 1 or shared Hotspot
 * - 5 Hz Telemetry reception from Robot + OTA Firmware Upload via ROBOT_ARM_AP (handheld-c3.local)
 *   Note: Hold BOTH Mode + Select buttons for 1.5s anytime to re-join ROBOT_ARM_AP for OTA.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "pins.h"
#include "protocol.h"

#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT == 0)
#error "Enable Tools -> USB CDC On Boot -> Enabled so Serial Monitor works on ESP32-C3 Super Mini!"
#endif

// ================= Configuration & Calibration =================
static const int32_t  DEFAULT_DEADBAND_MV = 220;   // Wide mV deadband rejects spring/pot rest drift
static const int16_t  MIN_TX_AXIS         = 150;   // Gate small residual values to exact 0 before TX
static const int32_t  ADC_EFFECTIVE_MAX_MV= 2450;  // Safe upper bound before C3 ADC1 2.5V saturation
static const uint32_t TX_PERIOD_MS        = 20;    // 50 Hz transmission rate (low latency + steady watchdog margin)
static const uint32_t LCD_PERIOD_MS       = 50;    // Non-blocking 1-row-per-tick LCD service (~6ms max I2C)
static const uint32_t LINK_TIMEOUT_MS     = 1200;  // Telemetry watchdog timeout
static const uint32_t WIFI_CONNECT_MS     = 8000;  // Initial non-blocking window to join hotspot

// Robot GOOUUU V1.5 ESP32-S3-CAM STA MAC Address (loaded from secrets.h)
uint8_t robotMac[6] = ROBOT_STA_MAC_BYTES;

// Auto-detected LCD Driver (0x27 or 0x3F, 16 columns x 4 rows)
LiquidCrystal_I2C *lcd = nullptr;
bool lcdPresent = false;

// Axis calibration storage (in millivolts)
struct AxisCalib {
    int32_t center_mv;
    int32_t deadband_mv;
};
AxisCalib calib[4];

// Operating Mode State Machine
RobotOperatingMode currentMode = MODE_JOINT_A;
bool joy2WristMode = false; // false = Joy2 controls Elbow/WristPitch; true = WristRoll/Gripper

// Button Debounce Timers (raw edge state kept separate from stable latched state)
uint32_t lastModeBtnDebounce   = 0;
bool     lastModeBtnRaw        = HIGH;
bool     lastModeBtnStable     = HIGH;
uint32_t lastSelectBtnDebounce = 0;
bool     lastSelectBtnRaw      = HIGH;
bool     lastSelectBtnStable   = HIGH;
uint32_t bothHeldStartMs       = 0;

// Latest normalized joystick axes for LCD & Serial diagnostics
int16_t  lastAxes[4]           = {0, 0, 0, 0};

// Wi-Fi / OTA State
bool     wifiAttempting  = false;
uint32_t wifiAttemptMs   = 0;
bool     otaInitialized  = false;
volatile bool otaUpdating = false;

// Packet Buffers
EspNowControlPacket   txPacket;
EspNowTelemetryPacket rxTelemPacket;
uint16_t txSeqNumber     = 0;
volatile uint32_t lastTelemRxTime = 0;
volatile bool     linkActive      = false;

// String Tables
const char* MODE_NAMES[]  = {"JOINT A", "JOINT B", "ROS    ", "DRIVE  ", "FAULT  "};
const char* REACH_NAMES[] = {"NONE    ", "TOO FAR ", "IN RANGE"};

// ================= Helper Functions =================

// Drive ESP32-C3 Super Mini onboard blue LED (GPIO 8, Active LOW) on state changes
void setHandheldLed(bool on) {
    static int8_t lastState = -1;
    int8_t next = on ? 1 : 0;
    if (next != lastState) {
        digitalWrite(PIN_ONBOARD_LED, on ? LOW : HIGH);
        lastState = next;
    }
}

uint8_t detectLcdAddress() {
    const uint8_t addrs[2] = {0x27, 0x3F};
    for (uint8_t i = 0; i < 2; i++) {
        Wire.beginTransmission(addrs[i]);
        if (Wire.endTransmission() == 0) {
            return addrs[i];
        }
    }
    return 0;
}

// Explicit HD44780 DDRAM row offsets for 16x4 displays (many LiquidCrystal_I2C
// libraries hardcode 20x4 offsets 0x14/0x54, shifting Rows 2 & 3 right by 4 cols).
void lcdSetCursor16x4(uint8_t col, uint8_t row) {
    static const uint8_t ROW_ADDR_16X4[4] = {0x00, 0x40, 0x10, 0x50};
    if (row > 3) row = 3;
    lcd->command(0x80 | (ROW_ADDR_16X4[row] + col));
}

/**
 * @brief Samples ADC1 channels 100 times to establish resting centers in millivolts.
 */
void calibrateJoysticks() {
    if (lcdPresent) {
        lcd->clear();
        lcdSetCursor16x4(0, 0);
        lcd->print("Calibrating Joy ");
        lcdSetCursor16x4(0, 1);
        lcd->print("Do Not Touch!   ");
    }
    
    int32_t sums[4] = {0, 0, 0, 0};
    int32_t minMv[4] = {5000, 5000, 5000, 5000};
    int32_t maxMv[4] = {0, 0, 0, 0};
    const uint8_t PINS[4] = {PIN_JOY1_X, PIN_JOY1_Y, PIN_JOY2_X, PIN_JOY2_Y};
    const int SAMPLES = 120;
    for (int i = 0; i < SAMPLES; i++) {
        for (int a = 0; a < 4; a++) {
            int32_t v = analogReadMilliVolts(PINS[a]);
            sums[a] += v;
            if (v < minMv[a]) minMv[a] = v;
            if (v > maxMv[a]) maxMv[a] = v;
        }
        delay(8);
    }

    for (int i = 0; i < 4; i++) {
        calib[i].center_mv = sums[i] / SAMPLES;
        int32_t devLow = calib[i].center_mv - minMv[i];
        int32_t devHigh = maxMv[i] - calib[i].center_mv;
        int32_t jitter = (devLow > devHigh) ? devLow : devHigh;
        int32_t autoDb = jitter + 100;
        calib[i].deadband_mv = (autoDb > DEFAULT_DEADBAND_MV) ? autoDb : DEFAULT_DEADBAND_MV;
    }

    Serial.printf("[CAL] Centers(mV): J1X=%ld(db=%ld) J1Y=%ld(db=%ld) J2X=%ld(db=%ld) J2Y=%ld(db=%ld)\n",
                  calib[0].center_mv, calib[0].deadband_mv,
                  calib[1].center_mv, calib[1].deadband_mv,
                  calib[2].center_mv, calib[2].deadband_mv,
                  calib[3].center_mv, calib[3].deadband_mv);
    
    if (lcdPresent) {
        lcdSetCursor16x4(0, 2);
        lcd->print("Calibration OK! ");
        delay(400);
        lcd->clear();
    }
}

/**
 * @brief Reads axis via analogReadMilliVolts, applies deadband, maps to [-1000, +1000].
 * Positive span uses ADC_EFFECTIVE_MAX_MV (~2450 mV) to avoid ESP32-C3 saturation region.
 */
int16_t readNormalizedAxis(uint8_t idx, uint8_t pin) {
    // 12-sample average suppresses single-shot Wi-Fi TX RF spikes on C3 ADC1
    int32_t sum = 0;
    for (int s = 0; s < 12; s++) {
        sum += analogReadMilliVolts(pin);
    }
    int32_t mv = sum / 12;
    int32_t centered = mv - calib[idx].center_mv;
    
    if (abs(centered) <= calib[idx].deadband_mv) {
        return 0;
    }
    
    int16_t val = 0;
    if (centered > 0) {
        int32_t span = ADC_EFFECTIVE_MAX_MV - (calib[idx].center_mv + calib[idx].deadband_mv);
        if (span <= 50) span = 50;
        val = (int16_t)(((centered - calib[idx].deadband_mv) * 1000) / span);
    } else {
        int32_t span = calib[idx].center_mv - calib[idx].deadband_mv;
        if (span <= 50) span = 50;
        val = (int16_t)(((centered + calib[idx].deadband_mv) * 1000) / span);
    }
    val = constrain(val, -1000, 1000);
    // Ensure zero small axis commands leave the handheld
    return (abs(val) < MIN_TX_AXIS) ? 0 : val;
}

bool isButtonPressed(uint8_t pin, uint32_t &lastEdgeMs, bool &lastRaw, bool &stableState) {
    bool reading = digitalRead(pin);
    if (reading != lastRaw) {
        lastEdgeMs = millis();
        lastRaw = reading;
    }
    if ((millis() - lastEdgeMs) > 40) {
        if (reading != stableState) {
            stableState = reading;
            if (stableState == LOW) {
                return true;
            }
        }
    }
    return false;
}

// ================= ESP-NOW Callbacks (Types defined in pins.h) =================

void onDataSent(EspNowSendArg info, esp_now_send_status_t status) {
    (void)info; (void)status;
}

void onDataRecv(EspNowRecvArg recv_info, const uint8_t *data, int data_len) {
    const uint8_t *srcMac = ESPNOW_GET_MAC(recv_info);
    if (data_len == sizeof(EspNowTelemetryPacket)) {
        EspNowTelemetryPacket incoming;
        memcpy(&incoming, data, sizeof(EspNowTelemetryPacket));
        
        if (incoming.magic == ESPNOW_MAGIC_TELEM) {
            uint16_t crc = calculate_crc16((uint8_t*)&incoming, sizeof(EspNowTelemetryPacket) - sizeof(uint16_t));
            if (crc == incoming.crc) {
                rxTelemPacket = incoming;
                lastTelemRxTime = millis();
                linkActive = true;
                
                if (robotMac[0] == 0xFF) {
                    memcpy(robotMac, srcMac, 6);
                    esp_now_peer_info_t peer = {};
                    memcpy(peer.peer_addr, robotMac, 6);
                    peer.channel = ROBOT_WIFI_CHANNEL;
                    peer.encrypt = false;
                    esp_now_add_peer(&peer);
                }
            }
        }
    }
}

// ================= Wi-Fi STA & OTA Manager =================

void startWifiOtaAttempt() {
    wifiAttempting = true;
    wifiAttemptMs  = millis();
    WiFi.begin(ROBOT_WIFI_SSID, ROBOT_WIFI_PASS);
    Serial.printf("[WIFI] Joining hotspot '%s' for ESP-NOW & OTA...\n", ROBOT_WIFI_SSID);
}

void setupOTA() {
    ArduinoOTA.setHostname("handheld-c3");

    ArduinoOTA.onStart([]() {
        otaUpdating = true;
        setHandheldLed(true);
        if (lcdPresent) {
            lcd->clear();
            lcdSetCursor16x4(0, 0);
            lcd->print("OTA UPDATE MODE ");
            lcdSetCursor16x4(0, 1);
            lcd->print("DO NOT POWER OFF");
        }
        Serial.println("\n[OTA] Handheld update starting...");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        if (lcdPresent && total > 0) {
            char buf[17];
            uint8_t pct = (progress * 100U) / total;
            snprintf(buf, sizeof(buf), "Progress: %3u%%  ", pct);
            lcdSetCursor16x4(0, 2);
            lcd->print(buf);
        }
    });

    ArduinoOTA.onEnd([]() {
        if (lcdPresent) {
            lcdSetCursor16x4(0, 3);
            lcd->print("DONE! REBOOTING ");
        }
        Serial.println("\n[OTA] Done. Rebooting...");
    });

    ArduinoOTA.onError([](ota_error_t error) {
        otaUpdating = false;
        Serial.printf("[OTA] Error[%u]\n", error);
    });

    ArduinoOTA.begin();
    otaInitialized = true;
    Serial.print("[OTA] Ready! IP: ");
    Serial.println(WiFi.localIP());
}

void serviceWifiOta() {
    if (WiFi.status() == WL_CONNECTED) {
        wifiAttempting = false;
        if (!otaInitialized) {
            MDNS.begin("handheld-c3");
            setupOTA();
        }
        ArduinoOTA.handle();
    } else if (wifiAttempting && (millis() - wifiAttemptMs > WIFI_CONNECT_MS)) {
        // Fallback to Channel 1 if hotspot isn't active yet
        wifiAttempting = false;
        otaInitialized = false;
        WiFi.disconnect(false);
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        Serial.println("[WIFI] Hotspot not found; locked to Channel 1 for ESP-NOW.");
    }
}

// ================= 16x4 I2C LCD Steady Context-Aware Dashboard =================
// All lines are strictly <= 16 characters and held steady (no dizzy scrolling),
// writing at most 1 changed row per 50 ms tick to keep ESP-NOW stall-free.

void formatFixed16(const char *text, char out16[17]) {
    snprintf(out16, 17, "%-16.16s", text);
}

void updateLcdDisplay() {
    if (!lcdPresent) return;

    static char prevLcd[4][17] = {"", "", "", ""};
    static uint8_t nextRow = 0;
    uint32_t now = millis();

    // Find which joystick axis currently has the largest deflection
    int activeAx = -1;
    int16_t maxMag = 0;
    for (int i = 0; i < 4; i++) {
        int16_t m = abs(lastAxes[i]);
        if (m > maxMag) {
            maxMag = m;
            activeAx = i;
        }
    }

    int grip_pct = constrain((int)(rxTelemPacket.gripper_pos / 10), 0, 99);
    char rowText[4][17];

    // Row 0: Master Mode + Joy2 Bank + ESP-NOW Link
    if (currentMode == MODE_ROS) {
        snprintf(rowText[0], 17, "AUTO:ROS2   L:%-2s", linkActive ? "OK" : "NO");
    } else if (currentMode == MODE_JOINT_B) {
        snprintf(rowText[0], 17, "MAN:ROL/GR  L:%-2s", linkActive ? "OK" : "NO");
    } else if (currentMode == MODE_JOINT_A) {
        snprintf(rowText[0], 17, "MAN:ELB/WP  L:%-2s", linkActive ? "OK" : "NO");
    } else {
        snprintf(rowText[0], 17, "DRIVE MODE  L:%-2s", linkActive ? "OK" : "NO");
    }

    // Row 1: Context-Specific Status (Vision/Target in ROS 2, Live Stick in Manual)
    if (currentMode == MODE_ROS) {
        if (rxTelemPacket.reach_status == REACH_IN_RANGE) {
            formatFixed16("Target: IN RANGE", rowText[1]);
        } else if (rxTelemPacket.reach_status == REACH_TOO_FAR) {
            formatFixed16("Target: TOO FAR", rowText[1]);
        } else {
            formatFixed16("Target: SCANNING", rowText[1]);
        }
    } else if (activeAx >= 0) {
        const char *axName = "Base";
        if (activeAx == 1) axName = "Shld";
        else if (activeAx == 2) axName = (currentMode == MODE_JOINT_B) ? "Roll" : "Elbw";
        else if (activeAx == 3) axName = (currentMode == MODE_JOINT_B) ? "Grip" : "WPit";
        snprintf(rowText[1], 17, "J%d%c>%-4s %+6d ",
                 (activeAx < 2) ? 1 : 2, (activeAx % 2 == 0) ? 'X' : 'Y',
                 axName, lastAxes[activeAx]);
    } else if (currentMode == MODE_JOINT_B) {
        formatFixed16("J1:Bs/Sh J2:Rl/G", rowText[1]);
    } else {
        formatFixed16("J1:Bs/Sh J2:El/P", rowText[1]);
    }

    // Row 2: Live Joint Angles (steady 3.0s page swap, or locks onto active bank)
    bool showBank2 = (currentMode == MODE_JOINT_B) || (activeAx == 3) ||
                     ((currentMode == MODE_ROS || activeAx < 0) && ((now / 3000) % 2 == 1));
    if (showBank2) {
        snprintf(rowText[2], 17, "P%+3d R%+3d G:%02d%% ",
                 (int)rxTelemPacket.joint_angles_deg[3],
                 (int)rxTelemPacket.joint_angles_deg[4],
                 grip_pct);
    } else {
        snprintf(rowText[2], 17, "B%+3d S%+3d E%+3d  ",
                 (int)rxTelemPacket.joint_angles_deg[0],
                 (int)rxTelemPacket.joint_angles_deg[1],
                 (int)rxTelemPacket.joint_angles_deg[2]);
    }

    // Row 3: Faults / Safety Override / Gripper % & Wi-Fi
    if (rxTelemPacket.fault_code != FAULT_NONE) {
        if (rxTelemPacket.fault_code == FAULT_WATCHDOG_TIMEOUT) {
            formatFixed16((currentMode == MODE_ROS) ? "FLT:NO ROS2 UDP" : "FLT:NO SIGNAL", rowText[3]);
        } else if (rxTelemPacket.fault_code == FAULT_HARDWARE_ESTOP) {
            formatFixed16("FLT:E-STOP ACTV", rowText[3]);
        } else if (rxTelemPacket.fault_code == FAULT_PCA9685_I2C_ERROR) {
            formatFixed16("FLT:SERVO DRIVER", rowText[3]);
        } else {
            formatFixed16("FLT:MAN OVERRIDE", rowText[3]);
        }
    } else if (digitalRead(PIN_BTN_MODE) == LOW) {
        formatFixed16("ModeBtn PRESSED", rowText[3]);
    } else if (digitalRead(PIN_BTN_SELECT) == LOW) {
        formatFixed16("Joy2Sw PRESSED", rowText[3]);
    } else if (currentMode == MODE_ROS) {
        snprintf(rowText[3], 17, "G:%02d%%  Stick=OVR", grip_pct);
    } else {
        snprintf(rowText[3], 17, "Grip:%02d%% WiFi:%-2s",
                 grip_pct, (WiFi.status() == WL_CONNECTED) ? "OK" : "NO");
    }

    // Write AT MOST 1 changed 16-char row per LCD tick using explicit 16x4 row addresses
    for (int tries = 0; tries < 4; tries++) {
        uint8_t r = (nextRow + tries) % 4;
        if (strncmp(rowText[r], prevLcd[r], 16) != 0) {
            lcdSetCursor16x4(0, r);
            lcd->print(rowText[r]);
            memcpy(prevLcd[r], rowText[r], 17);
            nextRow = (r + 1) % 4;
            break;
        }
    }
}

// ================= Setup & Main Loop =================

void setup() {
    Serial.begin(115200);
    uint32_t usbWait = millis();
    while (!Serial && (millis() - usbWait < 1500)) {
        delay(50);
    }
    delay(400);
    
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_SELECT, INPUT_PULLUP);
    
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    
    // 100 kHz I2C keeps LCD writes under ~7ms per 16-char row
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
    uint8_t lcdAddr = detectLcdAddress();
    if (lcdAddr != 0) {
        lcd = new LiquidCrystal_I2C(lcdAddr, 16, 4);
        lcd->init();
        lcd->backlight();
        lcdPresent = true;
        Serial.printf("[LCD] 16x4 LCD detected at 0x%02X\n", lcdAddr);
    } else {
        Serial.println("[WARN] No I2C LCD detected on GPIO6/GPIO7 (checked 0x27 & 0x3F)");
    }
    
    // Wi-Fi Station Mode joining hotspot BEFORE joystick calibration so the
    // 3.3V rail & RF bias during active radio are baked into resting centers.
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    startWifiOtaAttempt();
    delay(400);

    calibrateJoysticks();
    
    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] ESP-NOW initialization failed!");
        return;
    }
    
    esp_now_register_send_cb(onDataSent);
    esp_now_register_recv_cb(onDataRecv);
    
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, robotMac, 6);
    peer.channel = 0; // 0 = follow connected hotspot Wi-Fi channel automatically
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    pinMode(PIN_ONBOARD_LED, OUTPUT);
    setHandheldLed(false);
}

void loop() {
    serviceWifiOta();
    if (otaUpdating) {
        delay(5);
        return;
    }

    uint32_t now = millis();
    
    // Hold Mode + Select together for 1.5s to retry joining ROBOT_ARM_AP for OTA
    if (digitalRead(PIN_BTN_MODE) == LOW && digitalRead(PIN_BTN_SELECT) == LOW) {
        if (bothHeldStartMs == 0) bothHeldStartMs = now;
        else if ((now - bothHeldStartMs > 1500) && WiFi.status() != WL_CONNECTED && !wifiAttempting) {
            bothHeldStartMs = 0;
            startWifiOtaAttempt();
        }
    } else {
        bothHeldStartMs = 0;
    }

    // 1. Process Debounced Pushbuttons
    // Left Stick SW (GPIO 10): Toggle Manual <-> Autonomous ROS 2 Mode
    if (isButtonPressed(PIN_BTN_MODE, lastModeBtnDebounce, lastModeBtnRaw, lastModeBtnStable)) {
        if (currentMode == MODE_ROS) {
            currentMode = joy2WristMode ? MODE_JOINT_B : MODE_JOINT_A;
        } else {
            currentMode = MODE_ROS;
        }
        Serial.printf("[BTN] Mode SW(G%u) -> %s\n",
                      PIN_BTN_MODE, MODE_NAMES[currentMode]);
    }

    // Right Stick SW (GPIO 5): Switch Joy 2 between Elbow/WristPitch <-> WristRoll/Gripper
    if (isButtonPressed(PIN_BTN_SELECT, lastSelectBtnDebounce, lastSelectBtnRaw, lastSelectBtnStable)) {
        joy2WristMode = !joy2WristMode;
        if (currentMode != MODE_ROS) {
            currentMode = joy2WristMode ? MODE_JOINT_B : MODE_JOINT_A;
        }
        Serial.printf("[BTN] Joy2 SW(G%u) -> Joy2 now controls: %s\n",
                      PIN_BTN_SELECT, joy2WristMode ? "WristRoll(Ch4) + Gripper(Ch5)" : "Elbow(Ch2) + WristPitch(Ch3)");
    }
    
    // 2. Read Normalized Analog Axes via analogReadMilliVolts
    int16_t a0 = readNormalizedAxis(0, PIN_JOY1_X);
    int16_t a1 = readNormalizedAxis(1, PIN_JOY1_Y);
    int16_t a2 = readNormalizedAxis(2, PIN_JOY2_X);
    int16_t a3 = readNormalizedAxis(3, PIN_JOY2_Y);
    lastAxes[0] = a0;
    lastAxes[1] = a1;
    lastAxes[2] = a2;
    lastAxes[3] = a3;
    
    // Sovereign Safety Override: Stick movement immediately exits ROS mode back to Manual
    if (currentMode == MODE_ROS && (abs(a0) > 250 || abs(a1) > 250 || abs(a2) > 250 || abs(a3) > 250)) {
        currentMode = joy2WristMode ? MODE_JOINT_B : MODE_JOINT_A;
        Serial.println("[SAFE] Stick moved -> Exited ROS 2 mode back to Manual");
    }
    
    // 3. 50 Hz Transmission Loop (every 20 ms)
    static uint32_t lastTxTime = 0;
    if (now - lastTxTime >= TX_PERIOD_MS) {
        lastTxTime = now;
        
        txPacket.magic = ESPNOW_MAGIC_CTRL;
        txPacket.mode  = (uint8_t)currentMode;
        txPacket.seq   = txSeqNumber++;
        txPacket.axis[0] = a0;
        txPacket.axis[1] = a1;
        txPacket.axis[2] = a2;
        txPacket.axis[3] = a3;
        
        txPacket.buttons = 0;
        if (joy2WristMode) txPacket.buttons |= 0x02;
        txPacket.handheld_battery_pct = 100; // S-20-5 / USB 5V powered
        
        txPacket.crc = calculate_crc16((uint8_t*)&txPacket, sizeof(EspNowControlPacket) - sizeof(uint16_t));
        esp_now_send(robotMac, (uint8_t*)&txPacket, sizeof(EspNowControlPacket));
    }

    // 4. Serial Monitor Mapping & Command Log (2 Hz while sticks active, 1 Hz idle)
    static uint32_t lastSerialLog = 0;
    bool stickMoving = (a0 != 0 || a1 != 0 || a2 != 0 || a3 != 0);
    if (now - lastSerialLog >= (stickMoving ? 500 : 1000)) {
        lastSerialLog = now;
        if (currentMode == MODE_JOINT_B) {
            Serial.printf("[TX MAN-ROL/GR] J1X->Ch0(Base):%+5d J1Y->Ch1(Shld):%+5d | J2X->Ch4(Roll):%+5d J2Y->Ch5(Grip):%+5d | Link:%s\n",
                          a0, a1, a2, a3, linkActive ? "OK" : "NO");
        } else if (currentMode == MODE_ROS) {
            Serial.printf("[TX AUTO-ROS2] Reach:%u | Grip:%ld%% | Link:%s\n",
                          rxTelemPacket.reach_status, (long)constrain(rxTelemPacket.gripper_pos / 10, 0, 100),
                          linkActive ? "OK" : "NO");
        } else {
            Serial.printf("[TX MAN-ELB/WP] J1X->Ch0(Base):%+5d J1Y->Ch1(Shld):%+5d | J2X->Ch2(Elbw):%+5d J2Y->Ch3(WPit):%+5d | Link:%s\n",
                          a0, a1, a2, a3, linkActive ? "OK" : "NO");
        }
    }
    
    // 4. Telemetry Watchdog Check (sample millis() AFTER reading Wi-Fi task timestamp to avoid underflow)
    uint32_t rxT = lastTelemRxTime;
    uint32_t rxNow = millis();
    if (linkActive && (int32_t)(rxNow - rxT) > LINK_TIMEOUT_MS) {
        linkActive = false;
    }
    
    // 5. 5 Hz LCD Display Refresh
    static uint32_t lastLcdTime = 0;
    if (now - lastLcdTime >= LCD_PERIOD_MS) {
        lastLcdTime = now;
        updateLcdDisplay();
    }

    // 6. Onboard Blue LED (GPIO 8, Active LOW) System Status:
    //   Fast 4Hz blink = Link:NO | 1Hz blink = ROS2 Auto | Double-pulse = Roll/Grip | Solid ON = Manual Elb/WP
    if (!linkActive) {
        setHandheldLed((now % 250) < 125);
    } else if (currentMode == MODE_ROS) {
        setHandheldLed((now % 1000) < 500);
    } else if (currentMode == MODE_JOINT_B) {
        uint32_t m = now % 1000;
        setHandheldLed((m < 120) || (m >= 240 && m < 360));
    } else {
        setHandheldLed(true);
    }
}

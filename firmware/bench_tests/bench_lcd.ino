/**
 * @file bench_lcd.ino
 * @brief Bench Test 2: Handheld 20x4 I2C LCD Scanner & Layout Test (ESP32-C3 Super Mini).
 * 
 * Hardware:
 *   - 20x4 LCD with PCF8574 backpack (auto-detects 0x27 or 0x3F)
 *   - SDA: GPIO 6, SCL: GPIO 7 (50 kHz clock)
 *   - LCD VCC: 5.0V (Verify backpack I2C pull-ups against 3.3V tolerance!)
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

static const uint8_t PIN_I2C_SDA = 6;
static const uint8_t PIN_I2C_SCL = 7;

LiquidCrystal_I2C *lcd = nullptr;

const char* MODES[] = {"JOINT A", "JOINT B", "ROS    ", "DRIVE  ", "FAULT  "};
const char* REACH_STR[] = {"NONE    ", "TOO FAR ", "IN REACH"};

uint8_t scanI2cLcd() {
    const uint8_t candidates[2] = {0x27, 0x3F};
    for (uint8_t i = 0; i < 2; i++) {
        Wire.beginTransmission(candidates[i]);
        if (Wire.endTransmission() == 0) {
            return candidates[i];
        }
    }
    return 0;
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("=================================================");
    Serial.println("  BENCH TEST 2: ESP32-C3 20x4 I2C LCD Display    ");
    Serial.println("=================================================");
    
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 50000);

    uint8_t addr = scanI2cLcd();
    if (addr == 0) {
        Serial.println("[ERROR] No LCD found at 0x27 or 0x3F on GPIO6(SDA)/GPIO7(SCL)!");
        while (true) delay(1000);
    }
    Serial.printf("[OK] Found 20x4 I2C LCD at address 0x%02X\n", addr);

    lcd = new LiquidCrystal_I2C(addr, 20, 4);
    lcd->init();
    lcd->backlight();
    lcd->clear();
    
    lcd->setCursor(0, 0);
    lcd->print("   AGRI-ARM 6-DOF   ");
    lcd->setCursor(0, 1);
    lcd->print("  ESP32-C3 + S3CAM  ");
    lcd->setCursor(0, 2);
    lcd->print("  20x4 LCD VERIFIED ");
    lcd->setCursor(0, 3);
    lcd->print("  PSU: 5.0V 4A OK   ");
    delay(1500);
    lcd->clear();
}

void updateLcdDashboard(uint8_t modeIdx, bool linkOk, int16_t j1, int16_t j2, int16_t j3,
                        uint8_t reachIdx, const char* faultMsg) {
    char lineBuffer[21];
    
    snprintf(lineBuffer, sizeof(lineBuffer), "MOD:%-7s LINK:%-3s",
             MODES[modeIdx], linkOk ? "OK " : "NO ");
    lcd->setCursor(0, 0);
    lcd->print(lineBuffer);
    
    snprintf(lineBuffer, sizeof(lineBuffer), "1:%+03d 2:%+03d 3:%+03d   ", j1, j2, j3);
    lcd->setCursor(0, 1);
    lcd->print(lineBuffer);
    
    snprintf(lineBuffer, sizeof(lineBuffer), "REACH:%-14s", REACH_STR[reachIdx]);
    lcd->setCursor(0, 2);
    lcd->print(lineBuffer);
    
    if (faultMsg != nullptr && strlen(faultMsg) > 0) {
        snprintf(lineBuffer, sizeof(lineBuffer), "FLT:%-16s", faultMsg);
    } else {
        snprintf(lineBuffer, sizeof(lineBuffer), "PWR:5.0V PSU OTA:OK ");
    }
    lcd->setCursor(0, 3);
    lcd->print(lineBuffer);
}

void loop() {
    static uint32_t step = 0;
    step++;
    
    uint8_t modeIdx = (step / 20) % 4;
    bool linkOk = (step % 50 < 45);
    int16_t mockJ1 = (int16_t)(sin(step * 0.1) * 60.0);
    int16_t mockJ2 = (int16_t)(cos(step * 0.1) * 45.0);
    int16_t mockJ3 = (int16_t)(sin(step * 0.05) * 80.0);
    uint8_t reachIdx = (step / 15) % 3;
    
    updateLcdDashboard(modeIdx, linkOk, mockJ1, mockJ2, mockJ3, reachIdx, linkOk ? nullptr : "LOST LINK!");
    delay(200);
}

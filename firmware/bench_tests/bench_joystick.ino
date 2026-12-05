/**
 * @file bench_joystick.ino
 * @brief Bench Test 1: ESP32-C3 Super Mini Joysticks ADC1 Millivolt Calibration Test.
 * 
 * Target: ESP32-C3 Super Mini (Enable USB CDC On Boot)
 * Hardware:
 *   - Joy 1 & 2 VCC -> ESP32-C3 3V3 pin (NEVER 5V!)
 *   - Joy 1 X: GPIO 0 (ADC1_CH0) - Base / Joint 1
 *   - Joy 1 Y: GPIO 1 (ADC1_CH1) - Shoulder / Joint 2
 *   - Joy 2 X: GPIO 3 (ADC1_CH3) - Elbow / Joint 3
 *   - Joy 2 Y: GPIO 4 (ADC1_CH4) - Wrist Pitch / Joint 4
 *   - Joy 1 Switch: GPIO 10 (Active LOW, internal pull-up)
 *   - Joy 2 Switch: GPIO 5  (Active LOW, internal pull-up)
 * 
 * Official Reference: Espressif ESP32-C3 ADC Documentation
 * https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/api-reference/peripherals/adc_oneshot.html
 */

#include <Arduino.h>

// ESP32-C3 Super Mini Pinout
static const uint8_t PIN_JOY1_X   = 0;
static const uint8_t PIN_JOY1_Y   = 1;
static const uint8_t PIN_JOY2_X   = 3;
static const uint8_t PIN_JOY2_Y   = 4;
static const uint8_t PIN_BTN_MODE = 10;
static const uint8_t PIN_BTN_GRIP = 5;

struct AxisCalibration {
    int32_t center_mv;
    int32_t deadband_mv;
};

AxisCalibration calib[4];
const int32_t DEFAULT_DEADBAND_MV  = 80;
const int32_t ADC_EFFECTIVE_MAX_MV = 2450; // Caps before ESP32-C3 ~2.5V ADC1 saturation

void calibrateJoysticks() {
    Serial.println("\n[CALIBRATION] Calibrating resting centers (mV)... DO NOT TOUCH JOYSTICKS!");
    int32_t sum[4] = {0, 0, 0, 0};
    const int SAMPLES = 100;
    
    for (int i = 0; i < SAMPLES; i++) {
        sum[0] += analogReadMilliVolts(PIN_JOY1_X);
        sum[1] += analogReadMilliVolts(PIN_JOY1_Y);
        sum[2] += analogReadMilliVolts(PIN_JOY2_X);
        sum[3] += analogReadMilliVolts(PIN_JOY2_Y);
        delay(10);
    }
    
    for (int i = 0; i < 4; i++) {
        calib[i].center_mv = sum[i] / SAMPLES;
        calib[i].deadband_mv = DEFAULT_DEADBAND_MV;
        Serial.printf("  Axis %d Center: %ld mV (Deadband +/- %ld mV)\n",
                      i, calib[i].center_mv, calib[i].deadband_mv);
        if (calib[i].center_mv < 1100 || calib[i].center_mv > 2100) {
            Serial.printf("  [WARNING] Axis %d center abnormal! Verify 3.3V supply & GND.\n", i);
        }
    }
    Serial.println("[CALIBRATION] Complete!\n");
}

int16_t readNormalizedAxis(uint8_t axisIdx, uint8_t pin, int32_t &outMv) {
    outMv = analogReadMilliVolts(pin);
    int32_t centered = outMv - calib[axisIdx].center_mv;
    
    if (abs(centered) <= calib[axisIdx].deadband_mv) {
        return 0;
    }
    
    int16_t normalized = 0;
    if (centered > 0) {
        int32_t range = ADC_EFFECTIVE_MAX_MV - (calib[axisIdx].center_mv + calib[axisIdx].deadband_mv);
        if (range <= 50) range = 50;
        normalized = (int16_t)(((centered - calib[axisIdx].deadband_mv) * 1000) / range);
    } else {
        int32_t range = calib[axisIdx].center_mv - calib[axisIdx].deadband_mv;
        if (range <= 50) range = 50;
        normalized = (int16_t)(((centered + calib[axisIdx].deadband_mv) * 1000) / range);
    }
    
    return constrain(normalized, -1000, 1000);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("=================================================");
    Serial.println("  BENCH TEST 1: ESP32-C3 Joysticks & Buttons     ");
    Serial.println("=================================================");
    
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_GRIP, INPUT_PULLUP);
    
    calibrateJoysticks();
}

void loop() {
    int32_t mv0, mv1, mv2, mv3;
    int16_t a0 = readNormalizedAxis(0, PIN_JOY1_X, mv0);
    int16_t a1 = readNormalizedAxis(1, PIN_JOY1_Y, mv1);
    int16_t a2 = readNormalizedAxis(2, PIN_JOY2_X, mv2);
    int16_t a3 = readNormalizedAxis(3, PIN_JOY2_Y, mv3);
    
    bool btnModePressed = (digitalRead(PIN_BTN_MODE) == LOW);
    bool btnGripPressed = (digitalRead(PIN_BTN_GRIP) == LOW);
    
    Serial.printf("J1: [%+5d(%4ldmV), %+5d(%4ldmV)] | J2: [%+5d(%4ldmV), %+5d(%4ldmV)] | MODE:%s | GRIP:%s\n",
                  a0, mv0, a1, mv1, a2, mv2, a3, mv3,
                  btnModePressed ? "ON " : "OFF",
                  btnGripPressed ? "ON " : "OFF");
    
    delay(50);
}

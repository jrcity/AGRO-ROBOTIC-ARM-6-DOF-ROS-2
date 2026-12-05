/**
 * @file pins.h
 * @brief Pin Assignments for Unit 1: Handheld Controller (ESP32-C3 Super Mini)
 * 
 * Hardware Target: ESP32-C3 Super Mini (4MB Flash)
 * Power Architecture: S-20-5 5.0V PSU / USB-C 5V (No batteries; GPIO2 spare)
 * Display: 16x4 I2C LCD (PCF8574 Backpack, Address 0x27 or 0x3F)
 * Joysticks: 2x KY-023 Dual-Axis Modules powered from +3V3 pin
 */

#ifndef HANDHELD_PINS_H
#define HANDHELD_PINS_H

#include <stdint.h>

// ================= Analog Inputs (ADC1 Only: GPIO0 - GPIO4) =================
// Joysticks powered from ESP32-C3 3V3 pin (NEVER 5V!).
// Without 2.2k/5.6k dividers, ADC1 saturates above ~2500 mV (top ~25% of positive throw).
static const uint8_t PIN_JOY1_X     = 0;  // GPIO0 (ADC1_CH0): Left Stick VRX (Base / Joint 1)
static const uint8_t PIN_JOY1_Y     = 1;  // GPIO1 (ADC1_CH1): Left Stick VRY (Shoulder / Joint 2)
static const uint8_t PIN_JOY2_X     = 3;  // GPIO3 (ADC1_CH3): Right Stick VRX (Elbow / Joint 3)
static const uint8_t PIN_JOY2_Y     = 4;  // GPIO4 (ADC1_CH4): Right Stick VRY (Wrist Pitch / Joint 4)

// ================= Digital Inputs (Pushbuttons) =================
static const uint8_t PIN_BTN_MODE   = 10; // GPIO10: Left Stick SW (Mode Select, INPUT_PULLUP)
static const uint8_t PIN_BTN_SELECT = 5;  // GPIO5:  Right Stick SW (Gripper Toggle, INPUT_PULLUP)

// ================= I2C Interface (16x4 LCD Backpack) =================
static const uint8_t PIN_I2C_SDA    = 6;  // GPIO6: I2C SDA
static const uint8_t PIN_I2C_SCL    = 7;  // GPIO7: I2C SCL

// ================= Onboard Status LED (ESP32-C3 Super Mini) =================
static const uint8_t PIN_ONBOARD_LED = 8; // GPIO8: Onboard Blue LED (Active LOW)

// ================= Reserved / Spare Pins =================
// GPIO2:  Spare (formerly BATT_SENSE; boot-sensitive strapping pin)
// GPIO9:  Onboard BOOT Button (strapping pin)
// GPIO20: U0RXD / USB D-
// GPIO21: U0TXD / USB D+

// ================= ESP-NOW Core 2.x / 3.x+ Type Compatibility =================
#include <esp_now.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
typedef const wifi_tx_info_t* EspNowSendArg;
#else
typedef const uint8_t* EspNowSendArg;
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
typedef const esp_now_recv_info_t* EspNowRecvArg;
#define ESPNOW_GET_MAC(arg) ((arg)->src_addr)
#else
typedef const uint8_t* EspNowRecvArg;
#define ESPNOW_GET_MAC(arg) (arg)
#endif

#endif // HANDHELD_PINS_H

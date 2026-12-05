/**
 * @file pins.h
 * @brief Pin Assignments for Unit 2: Robot Actuator & Vision Node
 * 
 * Verified Hardware Target: V1.5 GOOUUU ESP32-S3-CAM (ESP32-S3-N16R8: 16MB Flash, 8MB OPI PSRAM)
 * Power Architecture: S-20-5 5.0V 4A AC-DC Supply (No batteries)
 * 
 * Reserved Internal / Onboard Functions on GOOUUU V1.5 (DO NOT REUSE):
 *   - Camera DVP:  GPIO4(SIOD), GPIO5(SIOC), GPIO6(VSYNC), GPIO7(HREF), GPIO13(PCLK),
 *                  GPIO15(XCLK), GPIO8(Y4), GPIO9(Y3), GPIO10(Y5), GPIO11(Y2),
 *                  GPIO12(Y6), GPIO16(Y9), GPIO17(Y8), GPIO18(Y7)
 *   - Octal PSRAM: GPIO35, GPIO36, GPIO37 (Internal OPI PSRAM on N16R8)
 *   - MicroSD:     GPIO38(CMD), GPIO39(CLK), GPIO40(D0)
 *   - USB OTG:     GPIO19(D-), GPIO20(D+)
 *   - UART0 TTL:   GPIO43(TX0), GPIO44(RX0)
 *   - Onboard RGB: GPIO48 (WS2812 RGB LED)
 *   - Strapping:   GPIO0, GPIO3, GPIO45, GPIO46
 */

#ifndef ROBOT_PINS_H
#define ROBOT_PINS_H

#include <stdint.h>

// ================= Camera Interface (GOOUUU V1.5 ESP32-S3-CAM OV2640) =================
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    15  // GPIO15
#define CAM_PIN_SIOD     4  // GPIO4  (Camera SCCB SDA)
#define CAM_PIN_SIOC     5  // GPIO5  (Camera SCCB SCL)

#define CAM_PIN_D7      16  // Y9 / GPIO16
#define CAM_PIN_D6      17  // Y8 / GPIO17
#define CAM_PIN_D5      18  // Y7 / GPIO18
#define CAM_PIN_D4      12  // Y6 / GPIO12
#define CAM_PIN_D3      10  // Y5 / GPIO10
#define CAM_PIN_D2       8  // Y4 / GPIO8
#define CAM_PIN_D1       9  // Y3 / GPIO9
#define CAM_PIN_D0      11  // Y2 / GPIO11

#define CAM_PIN_VSYNC    6  // GPIO6
#define CAM_PIN_HREF     7  // GPIO7
#define CAM_PIN_PCLK    13  // GPIO13

// ================= Free Peripheral Pin Assignments (Verified Free on GOOUUU V1.5) =================
// PCA9685 I2C Bus (Logic powered strictly from ESP32-S3-CAM 3V3 pin!)
static const uint8_t PIN_PCA_SDA      = 1;   // GPIO1 (Right header G1 - free, non-camera)
static const uint8_t PIN_PCA_SCL      = 2;   // GPIO2 (Right header G2 - free, non-camera)

// Soft Arm Enable / E-Stop Slide Switch (INPUT_PULLUP; LOW = Arm Disabled / Safe Hold)
static const uint8_t PIN_ESTOP_SENSE  = 14;  // GPIO14 (Left header G14 - free, next to 5V/GND)

// Status / Link / Fault LED (Active HIGH through 220 ohm resistor to GND)
static const uint8_t PIN_FAULT_LED    = 21;  // GPIO21 (Right header G21 - free, next to GND)

// Onboard WS2812 RGB LED (Available on GOOUUU V1.5 if needed)
static const uint8_t PIN_ONBOARD_RGB  = 48;  // GPIO48

// ================= PCA9685 Actuation Channels (0 - 5) =================
#define PCA_CH_BASE_YAW       0  // Joint 1: Base Turret Yaw
#define PCA_CH_SHOULDER_PITCH 1  // Joint 2: Shoulder Pitch
#define PCA_CH_ELBOW_PITCH    2  // Joint 3: Elbow Pitch
#define PCA_CH_WRIST_PITCH    3  // Joint 4: Wrist Pitch
#define PCA_CH_WRIST_ROLL     4  // Joint 5: Wrist Roll
#define PCA_CH_GRIPPER        5  // Joint 6: End-Effector Gripper Claw

// ================= ESP-NOW Core 2.x / 3.x+ Type Compatibility =================
#include <esp_now.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
typedef const esp_now_recv_info_t* EspNowRecvArg;
#define ESPNOW_GET_MAC(arg) ((arg)->src_addr)
#else
typedef const uint8_t* EspNowRecvArg;
#define ESPNOW_GET_MAC(arg) (arg)
#endif

#endif // ROBOT_PINS_H

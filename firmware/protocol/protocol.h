/**
 * @file protocol.h
 * @brief Unified Binary Protocol for ESP-NOW and UDP Wireless Control Links.
 * 
 * Shared between:
 * - Unit 1: ESP32-C3 Handheld Controller (ESP-NOW Transmitter @ 20 Hz)
 * - Unit 2: ESP32-S3-CAM Robot Unit (ESP-NOW Receiver & UDP Socket Server)
 * - ROS 2 PC: ros2_control Hardware Interface (UDP Port 8888)
 * 
 * Specification: KiCad Circuit Spec Handheld (ESP32-C3) and Robot (2S2P 18650) v1
 * Joint Count: 5 arm joints + 1 gripper = 6 servos total.
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ================= Protocol Magic & Configuration =================
#define ESPNOW_MAGIC_CTRL       0xA5
#define ESPNOW_MAGIC_TELEM      0x5A

#define UDP_MAGIC_0             0xAA
#define UDP_MAGIC_1             0x55
#define UDP_PROTOCOL_VERSION    0x01

#define DEFAULT_ROBOT_UDP_PORT  8888
#define DEFAULT_PC_UDP_PORT     8889
#define WATCHDOG_TIMEOUT_MS     500

// Shared 2.4 GHz Hotspot Network (credentials loaded from gitignored secrets.h)
#define ROBOT_WIFI_CHANNEL      0   // 0 = follow connected AP channel automatically
#if defined(__has_include) && __has_include("secrets.h")
#  include "secrets.h"
#else
#  define ROBOT_WIFI_SSID      "YOUR_HOTSPOT_SSID"
#  define ROBOT_WIFI_PASS      "YOUR_HOTSPOT_PASSWORD"
#  define ROBOT_STA_MAC_BYTES  {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
#endif

// ================= Operating Modes =================
enum RobotOperatingMode : uint8_t {
    MODE_JOINT_A  = 0x00, // Handheld Joysticks control Joint 1-4 (Base, Shoulder, Elbow, Wrist Pitch)
    MODE_MANUAL_A = 0x00, // Backward-compatible alias
    MODE_JOINT_B  = 0x01, // Handheld Joysticks control Joint 5 (Wrist Roll) & Gripper
    MODE_MANUAL_B = 0x01, // Backward-compatible alias
    MODE_ROS      = 0x02, // Autonomous ROS 2 Laptop Control (via UDP Port 8888)
    MODE_DRIVE    = 0x03, // Handheld Joysticks control optional 4-wheel mobile base
    MODE_FAULT    = 0x04  // Safety Fault State (Watchdog timeout or E-Stop Active)
};

// ================= Fruit Reachability Status =================
enum FruitReachStatus : uint8_t {
    REACH_NONE    = 0x00, // No fruit detected
    REACH_TOO_FAR = 0x01, // Fruit detected but outside arm kinematic workspace
    REACH_IN_RANGE= 0x02  // Fruit within grasp envelope (IK solution feasible)
};

// ================= Fault Codes =================
enum RobotFaultCode : uint8_t {
    FAULT_NONE              = 0x00,
    FAULT_WATCHDOG_TIMEOUT  = 0x01, // >300 ms packet interruption
    FAULT_MANUAL_OVERRIDE   = 0x02, // Joystick displaced while in ROS mode
    FAULT_HARDWARE_ESTOP    = 0x03, // Physical E-Stop button opened
    FAULT_BROWNOUT_DETECTED = 0x04, // 2S Li-ion < 6.4 V or 1S < 3.0 V
    FAULT_CRC_CORRUPTION    = 0x05, // Frame failed CRC checksum
    FAULT_PCA9685_I2C_ERROR = 0x06  // PCA9685 bus acknowledge failed
};

// ================= Command Types (ROS UDP) =================
enum UdpCommandType : uint8_t {
    CMD_HEARTBEAT      = 0x01,
    CMD_JOINT_TARGETS  = 0x02,
    CMD_EMERGENCY_STOP = 0x03,
    CMD_CLEAR_FAULT    = 0x04
};

enum UdpResponseType : uint8_t {
    RESP_HEARTBEAT_ACK = 0x81,
    RESP_TELEMETRY     = 0x82,
    RESP_FAULT_ALARM   = 0x83
};

#pragma pack(push, 1)

// ================= ESP-NOW Packets =================

/**
 * @brief 16-Byte Handheld -> Robot Control Packet (Transmitted at 20 Hz).
 * Packed size: 16 bytes.
 */
struct EspNowControlPacket {
    uint8_t  magic;                // 0xA5 (1 byte)
    uint8_t  mode;                 // RobotOperatingMode (1 byte)
    uint16_t seq;                  // Monotonic sequence number (2 bytes)
    int16_t  axis[4];              // 4 normalized axes [-1000 to +1000] (8 bytes)
    uint8_t  buttons;              // Bit 0: Mode Btn, Bit 1: Grip Btn, Bit 2-7: Spare (1 byte)
    uint8_t  handheld_battery_pct; // Handheld 1S Li-ion percentage (0-100%) (1 byte)
    uint16_t crc;                  // CRC-16 across preceding 14 bytes (2 bytes)
};

/**
 * @brief 22-Byte Robot -> Handheld Telemetry Packet (Transmitted at 5 Hz).
 * 5 arm joint angles + 1 gripper position.
 * Packed size: 22 bytes.
 */
struct EspNowTelemetryPacket {
    uint8_t  magic;                // 0x5A (1 byte)
    uint8_t  active_mode;          // Echoed active mode (1 byte)
    uint8_t  fault_code;           // Active RobotFaultCode (1 byte)
    uint8_t  reach_status;         // FruitReachStatus (1 byte)
    uint16_t robot_battery_mv;     // Robot 2S Li-ion voltage in millivolts (2 bytes)
    int16_t  joint_angles_deg[5];  // 5 Arm joints in integer degrees [-90 to +90] (10 bytes)
    int16_t  gripper_pos;          // Gripper displacement (0 = closed, 1000 = open) (2 bytes)
    uint16_t seq;                  // Echoed sequence counter (2 bytes)
    uint16_t crc;                  // CRC-16 across preceding 20 bytes (2 bytes)
};

// ================= UDP Packets (ROS 2 <-> Robot) =================

/**
 * @brief 21-Byte Command Packet sent from PC ros2_control to Robot Unit (50 Hz).
 * 5 arm joint targets + gripper target.
 * Packed size: 21 bytes.
 */
struct UdpJointCommandPacket {
    uint8_t  magic[2];             // 0xAA, 0x55 (2 bytes)
    uint8_t  version;              // 0x01 (1 byte)
    uint16_t seq;                  // Monotonic sequence counter (2 bytes)
    uint8_t  flags;                // Bit 0: E-Stop, Bit 1: Soft Enable, Bit 2: Req Telemetry (1 byte)
    int16_t  joint_targets[5];     // 5 Arm Joints in milliradians (-3142 to +3142) (10 bytes)
    int16_t  gripper_target;       // Gripper: 0 (closed) to 1000 (open) (2 bytes)
    uint8_t  reach_status;         // Relayed to handheld: 0=None, 1=Too Far, 2=In Range (1 byte)
    uint16_t crc;                  // CRC-16 across preceding 19 bytes (2 bytes)
};

/**
 * @brief 20-Byte Feedback Packet sent from Robot Unit to PC ros2_control (50 Hz).
 * 5 arm joint feedback positions + battery voltage.
 * Packed size: 20 bytes.
 */
struct UdpJointFeedbackPacket {
    uint8_t  magic[2];             // 0xAA, 0x55 (2 bytes)
    uint8_t  version;              // 0x01 (1 byte)
    uint16_t seq;                  // Echoed sequence counter (2 bytes)
    uint8_t  status_flags;         // Bit 0: Hardware E-Stop, Bit 1: Handheld Active (1 byte)
    int16_t  joint_positions[5];   // 5 Arm Joints feedback in milliradians (10 bytes)
    uint16_t battery_mv;           // Measured 2S Li-ion voltage in millivolts (2 bytes)
    uint16_t crc;                  // CRC-16 across preceding 18 bytes (2 bytes)
};

#pragma pack(pop)

// ================= Compile-Time Size Assertions =================
#if defined(__cplusplus)
static_assert(sizeof(EspNowControlPacket) == 16, "EspNowControlPacket size must be exactly 16 bytes");
static_assert(sizeof(EspNowTelemetryPacket) == 22, "EspNowTelemetryPacket size must be exactly 22 bytes");
static_assert(sizeof(UdpJointCommandPacket) == 21, "UdpJointCommandPacket size must be exactly 21 bytes");
static_assert(sizeof(UdpJointFeedbackPacket) == 20, "UdpJointFeedbackPacket size must be exactly 20 bytes");
#endif

// ================= CRC-16-CCITT Implementation =================
/**
 * @brief Standard CRC-16-CCITT (Polynomial 0x1021, Initial 0xFFFF).
 */
static inline uint16_t calculate_crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif // PROTOCOL_H

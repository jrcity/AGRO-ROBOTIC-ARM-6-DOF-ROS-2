/**
 * @file protocol.h
 * @brief Binary UDP Protocol between ROS 2 PC and ESP32-S3-CAM Robot Unit.
 * 
 * Target: ROS 2 Jazzy (x86_64 PC) & ESP32-S3 (Xtensa Dual-Core LX7).
 * Encapsulates: 6 joint targets, gripper, sequence, timestamp, CRC-16, and fault states.
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define UDP_MAGIC_0 0xAA
#define UDP_MAGIC_1 0x55
#define UDP_PROTOCOL_VERSION 0x01

#define DEFAULT_ROBOT_UDP_PORT 8888
#define DEFAULT_PC_UDP_PORT 8889
#define WATCHDOG_TIMEOUT_MS 300

// Command Types (PC -> Robot)
enum UdpCommandType : uint8_t {
    CMD_HEARTBEAT      = 0x01,
    CMD_JOINT_TARGETS  = 0x02,
    CMD_EMERGENCY_STOP = 0x03,
    CMD_CLEAR_FAULT    = 0x04
};

// Response Types (Robot -> PC)
enum UdpResponseType : uint8_t {
    RESP_HEARTBEAT_ACK = 0x81,
    RESP_TELEMETRY     = 0x82,
    RESP_FAULT_ALARM   = 0x83
};

// Operating Modes (Sovereign Authority: Handheld > ROS)
enum RobotOperatingMode : uint8_t {
    MODE_MANUAL_A = 0x00, // Handheld Joysticks control Joint 1-4
    MODE_MANUAL_B = 0x01, // Handheld Joysticks control Joint 5-6 & Gripper
    MODE_ROS      = 0x02, // Autonomous / ros2_control Laptop Authority
    MODE_FAULT    = 0x03  // Watchdog timeout or E-Stop Active
};

// Fault Code Table
enum RobotFaultCode : uint8_t {
    FAULT_NONE               = 0x00,
    FAULT_WATCHDOG_TIMEOUT   = 0x01, // No valid packet for >300ms in ROS mode
    FAULT_MANUAL_OVERRIDE    = 0x02, // Handheld joystick moved or mode switched
    FAULT_HARDWARE_ESTOP     = 0x03, // Physical E-stop switch opened
    FAULT_BROWNOUT_DETECTED  = 0x04, // 2S LiPo voltage < 6.4V
    FAULT_CRC_CORRUPTION     = 0x05, // Frame failed CRC checksum
    FAULT_PCA9685_I2C_ERROR  = 0x06  // PCA9685 I2C transmission failed
};

#pragma pack(push, 1)

/**
 * @brief Command Packet sent from PC ros2_control to Robot Unit (28 bytes).
 */
struct UdpJointCommandPacket {
    uint8_t  magic[2];          // 0xAA, 0x55
    uint8_t  version;           // 0x01
    uint8_t  length;            // sizeof(UdpJointCommandPacket) = 28
    uint8_t  cmd_type;          // UdpCommandType enum
    uint16_t seq;               // Monotonic sequence number
    uint32_t timestamp_ms;      // PC uptime / heartbeat timestamp (ms)
    int16_t  joint_targets[6];  // 6 Arm Joints in milliradians (-3142 to +3142)
    int16_t  gripper_target;    // Gripper: 0 (closed) to 1000 (open)
    uint8_t  flags;             // Bit 0: Soft E-Stop, Bit 1: Req Telemetry
    uint16_t crc;               // CRC-16-CCITT across preceding 26 bytes
};

/**
 * @brief Telemetry/Feedback Packet sent from Robot Unit to PC ros2_control (31 bytes).
 */
struct UdpJointFeedbackPacket {
    uint8_t  magic[2];          // 0xAA, 0x55
    uint8_t  version;           // 0x01
    uint8_t  length;            // sizeof(UdpJointFeedbackPacket) = 31
    uint8_t  resp_type;         // UdpResponseType enum
    uint16_t seq;               // Echoed sequence or telemetry counter
    uint32_t timestamp_ms;      // ESP32 uptime (millis())
    uint8_t  mode;              // Active RobotOperatingMode
    uint8_t  fault_code;        // Active RobotFaultCode
    int16_t  joint_feedback[6]; // Current joint angles in milliradians
    int16_t  gripper_feedback;  // Current gripper angle / position
    uint16_t battery_mv;        // Measured 2S LiPo voltage (millivolts)
    uint16_t crc;               // CRC-16-CCITT across preceding 29 bytes
};

#pragma pack(pop)

/**
 * @brief Fast CRC-16-CCITT Calculation (Polynomial 0x1021, Init 0xFFFF).
 */
inline uint16_t calculate_crc16(const uint8_t *data, uint16_t len) {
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

#endif // PROTOCOL_H

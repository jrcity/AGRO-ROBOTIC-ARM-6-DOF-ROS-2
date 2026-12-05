/**
 * @file protocol.h
 * @brief Shared binary packet protocol between Handheld Controller and Robot Unit.
 * 
 * Target: ESP32-S3 (Arduino Framework / ROS 2 Jazzy ecosystem)
 * Designed for low-latency transmission over ESP-NOW or Serial loopback.
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define PACKET_MAGIC_BYTE1 0xAA
#define PACKET_MAGIC_BYTE2 0x55
#define PROTOCOL_VERSION   0x01

/**
 * @brief Control operating modes for the 6-DOF Agricultural Arm.
 */
enum ControlMode : uint8_t {
    MODE_MANUAL_LOWER = 0, // Joysticks control Base, Shoulder, Elbow, Wrist Pitch
    MODE_MANUAL_UPPER = 1, // Joysticks control Wrist Roll, Gripper
    MODE_ROS_AUTO     = 2, // Autonomous ROS 2 MoveIt / trajectory playback
    MODE_FAULT_ESTOP  = 3  // Watchdog timeout (>300ms) or hardware E-stop active
};

/**
 * @brief Fixed-size packed binary control frame.
 * Packed attribute ensures zero struct padding across compilers and architectures.
 */
struct __attribute__((packed)) ArmControlPacket {
    uint8_t  magic[2];     // Synchronization header: 0xAA, 0x55
    uint8_t  version;      // Packet protocol version (0x01)
    uint16_t seq;          // Monotonically increasing sequence number
    uint8_t  mode;         // ControlMode enum value
    int16_t  axes[4];      // Normalized joystick inputs [-1000, +1000]
    uint8_t  buttons;      // Bit 0: Mode Toggle, Bit 1: Gripper State
    uint16_t crc;          // CRC-16-CCITT covering byte 0 through sizeof-3
};

/**
 * @brief Fast CRC-16-CCITT (Polynomial 0x1021, Init 0xFFFF).
 * Validates transmission integrity against RF dropouts and framing corruption.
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

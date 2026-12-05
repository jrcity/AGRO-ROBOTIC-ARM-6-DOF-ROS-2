/**
 * @file bench_espnow_rx.ino
 * @brief Bench Test 4B: Robot ESP-NOW Receiver & Telemetry Echo Test (5 Hz).
 *
 * Hardware Target: GOOUUU V1.5 ESP32-S3-CAM (Arduino: ESP32S3 Dev Module)
 *   - Upload Port: TTL USB-C (/dev/ttyUSB0), USB CDC On Boot: Disabled
 * Radio: Connects to shared 2.4 GHz hotspot (see secrets.h) so both MCUs share
 *        the exact same Wi-Fi channel; falls back to Channel 1 if offline.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "espnow_compat.h"
#include "protocol.h"

// Peer MAC (auto-learned from first valid Handheld packet, or broadcast initially)
uint8_t handheldMacAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

EspNowControlPacket rxCtrlPacket;
EspNowTelemetryPacket txTelemPacket;

volatile uint32_t packetsReceived = 0;
volatile uint32_t crcErrors = 0;
volatile uint32_t lastPacketTime = 0;
volatile bool newlyPaired = false;

void onDataRecv(EspNowRecvArg recv_info, const uint8_t *data, int data_len) {
    const uint8_t *srcMac = ESPNOW_GET_MAC(recv_info);
    if (data_len == sizeof(EspNowControlPacket)) {
        EspNowControlPacket temp;
        memcpy(&temp, data, sizeof(EspNowControlPacket));

        if (temp.magic == ESPNOW_MAGIC_CTRL) {
            uint16_t calcCrc = calculate_crc16((uint8_t*)&temp, sizeof(EspNowControlPacket) - 2);
            if (calcCrc == temp.crc) {
                rxCtrlPacket = temp;
                packetsReceived++;
                lastPacketTime = millis();

                // Learn handheld MAC dynamically on first valid packet
                if (handheldMacAddress[0] == 0xFF) {
                    memcpy(handheldMacAddress, srcMac, 6);
                    esp_now_peer_info_t peer = {};
                    memcpy(peer.peer_addr, handheldMacAddress, 6);
                    peer.channel = 0; // Follow active Wi-Fi channel
                    peer.encrypt = false;
                    esp_now_add_peer(&peer);
                    newlyPaired = true;
                }
            } else {
                crcErrors++;
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(800);
    Serial.println("=================================================");
    Serial.println("  BENCH TEST 4B: ESP-NOW Receiver (ESP32-S3-CAM) ");
    Serial.println("=================================================");

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(ROBOT_WIFI_SSID, ROBOT_WIFI_PASS);
    Serial.printf("[WIFI] Joining '%s' to sync channel", ROBOT_WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t0 < 10000)) {
        delay(300);
        Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WIFI] Connected! IP: %s | Channel: %d\n",
                      WiFi.localIP().toString().c_str(), WiFi.channel());
    } else {
        WiFi.disconnect();
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        Serial.println("[WIFI] Hotspot not found -> Fallback to standalone Channel 1");
    }

    Serial.print("[WIFI] Robot STA MAC: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] ESP-NOW initialization failed!");
        return;
    }

    esp_now_register_recv_cb(onDataRecv);

    // Register broadcast peer initially on active Wi-Fi channel (channel = 0)
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, handheldMacAddress, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    Serial.println("[OK] Robot Receiver ready. Listening for 20 Hz packets...");
}

void loop() {
    static uint32_t lastTelem = 0;
    static uint32_t lastPrint = 0;
    uint32_t now = millis();

    if (newlyPaired) {
        newlyPaired = false;
        Serial.printf("[AUTO-PAIR] Paired with Handheld MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                      handheldMacAddress[0], handheldMacAddress[1], handheldMacAddress[2],
                      handheldMacAddress[3], handheldMacAddress[4], handheldMacAddress[5]);
    }

    // Send Telemetry at 5 Hz (every 200 ms) back to Handheld
    if (now - lastTelem >= 200) {
        lastTelem = now;

        txTelemPacket.magic = ESPNOW_MAGIC_TELEM;
        txTelemPacket.active_mode = rxCtrlPacket.mode;
        txTelemPacket.fault_code = (now - lastPacketTime > WATCHDOG_TIMEOUT_MS) ? FAULT_WATCHDOG_TIMEOUT : FAULT_NONE;
        txTelemPacket.reach_status = REACH_IN_RANGE;
        txTelemPacket.robot_battery_mv = 5000; // Mock 5.00 V S-20-5 PSU
        txTelemPacket.joint_angles_deg[0] = 0;
        txTelemPacket.joint_angles_deg[1] = 0;
        txTelemPacket.joint_angles_deg[2] = 0;
        txTelemPacket.joint_angles_deg[3] = 0;
        txTelemPacket.joint_angles_deg[4] = 0;
        txTelemPacket.gripper_pos = 500;
        txTelemPacket.seq = rxCtrlPacket.seq;

        txTelemPacket.crc = calculate_crc16((uint8_t*)&txTelemPacket, sizeof(EspNowTelemetryPacket) - 2);

        esp_now_send(handheldMacAddress, (uint8_t*)&txTelemPacket, sizeof(EspNowTelemetryPacket));
    }

    // Status log at 1 Hz
    if (now - lastPrint >= 1000) {
        lastPrint = now;
        bool linkAlive = (lastPacketTime != 0) && (now - lastPacketTime <= WATCHDOG_TIMEOUT_MS);
        if (!linkAlive) {
            memset(&rxCtrlPacket, 0, sizeof(rxCtrlPacket)); // Fail-safe zero when transmitter disconnects
        }
        Serial.printf("[RX STATS] Ch:%d | Received: %lu | CRC Err: %lu | Watchdog: %s | Axis[0]: %+5d | Axis[1]: %+5d\n",
                      WiFi.channel(), (unsigned long)packetsReceived, (unsigned long)crcErrors,
                      linkAlive ? "OK  " : "TRIP",
                      rxCtrlPacket.axis[0], rxCtrlPacket.axis[1]);
    }
}

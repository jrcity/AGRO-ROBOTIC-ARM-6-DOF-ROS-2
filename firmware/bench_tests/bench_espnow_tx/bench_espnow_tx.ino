/**
 * @file bench_espnow_tx.ino
 * @brief Bench Test 4A: Handheld ESP-NOW Transmitter Test (20 Hz, 16-byte packet).
 *
 * Hardware Target: ESP32-C3 Super Mini (Arduino: ESP32C3 Dev Module)
 *   - CRITICAL Arduino IDE Setting: USB CDC On Boot -> "Enabled"
 * Radio: Connects to shared 2.4 GHz hotspot (see secrets.h) so both MCUs share
 *        the exact same Wi-Fi channel; falls back to Channel 1 if offline.
 *
 * Official Reference: Espressif ESP-NOW User Guide (ESP32-C3)
 * https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/api-reference/network/esp_now.html
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "espnow_compat.h"
#include "protocol.h"

#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT == 0)
#error "Enable Tools -> USB CDC On Boot -> Enabled so Serial Monitor works on ESP32-C3 Super Mini!"
#endif

static const uint8_t PIN_C3_LED = 8; // Onboard blue LED (Active LOW)

// Robot GOOUUU V1.5 ESP32-S3-CAM STA MAC Address (loaded from secrets.h)
uint8_t robotMacAddress[6] = ROBOT_STA_MAC_BYTES;

EspNowControlPacket txPacket;
EspNowTelemetryPacket rxTelemPacket;

volatile uint32_t packetsSent = 0;
volatile uint32_t packetsAcked = 0;
volatile uint32_t telemReceived = 0;

void onDataSent(EspNowSendArg info, esp_now_send_status_t status) {
    (void)info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        packetsAcked++;
    }
}

void onDataRecv(EspNowRecvArg recv_info, const uint8_t *data, int data_len) {
    (void)recv_info;
    if (data_len == sizeof(EspNowTelemetryPacket)) {
        EspNowTelemetryPacket temp;
        memcpy(&temp, data, sizeof(EspNowTelemetryPacket));
        if (temp.magic == ESPNOW_MAGIC_TELEM) {
            uint16_t calcCrc = calculate_crc16((uint8_t*)&temp, sizeof(EspNowTelemetryPacket) - 2);
            if (calcCrc == temp.crc) {
                rxTelemPacket = temp;
                telemReceived++;
            }
        }
    }
}

void setup() {
    pinMode(PIN_C3_LED, OUTPUT);
    digitalWrite(PIN_C3_LED, HIGH); // LED OFF (Active LOW)
    Serial.begin(115200);
    // Allow native ESP32-C3 USB-CDC port to enumerate on host
    uint32_t usbWait = millis();
    while (!Serial && (millis() - usbWait < 2000)) {
        delay(50);
    }
    delay(400);
    Serial.println("=================================================");
    Serial.println("  BENCH TEST 4A: ESP-NOW TX (ESP32-C3 SuperMini) ");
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

    Serial.print("[WIFI] Handheld ESP32-C3 MAC: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] ESP-NOW initialization failed!");
        return;
    }

    esp_now_register_send_cb(onDataSent);
    esp_now_register_recv_cb(onDataRecv);

    // Register Robot Peer on active Wi-Fi channel (channel = 0)
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, robotMacAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("[ERROR] Failed to add peer!");
    } else {
        Serial.println("[OK] Peer registered. Starting 20 Hz transmission...");
    }
}

void loop() {
    static uint32_t lastTx = 0;
    static uint32_t lastReport = 0;
    static esp_err_t lastSendErr = ESP_OK;
    uint32_t now = millis();

    // Transmit at 20 Hz (every 50 ms)
    if (now - lastTx >= 50) {
        lastTx = now;

        txPacket.magic = ESPNOW_MAGIC_CTRL;
        txPacket.mode = MODE_JOINT_A;
        txPacket.seq = (uint16_t)(packetsSent & 0xFFFF);

        // Mock sinusoidal stick displacement
        txPacket.axis[0] = (int16_t)(sin(packetsSent * 0.1) * 800.0);
        txPacket.axis[1] = (int16_t)(cos(packetsSent * 0.1) * 800.0);
        txPacket.axis[2] = 0;
        txPacket.axis[3] = 0;
        txPacket.buttons = 0x00;
        txPacket.handheld_battery_pct = 100;

        // Compute CRC-16 across preceding 14 bytes
        txPacket.crc = calculate_crc16((uint8_t*)&txPacket, sizeof(EspNowControlPacket) - 2);

        lastSendErr = esp_now_send(robotMacAddress, (uint8_t*)&txPacket, sizeof(EspNowControlPacket));
        packetsSent++;
    }

    // Print transmitted payload + link stats at 1 Hz (matches S3-CAM [RX STATS])
    if (now - lastReport >= 1000) {
        lastReport = now;
        digitalWrite(PIN_C3_LED, !digitalRead(PIN_C3_LED)); // Heartbeat blink
        float pdr = (packetsSent > 0) ? (100.0f * packetsAcked / packetsSent) : 0.0f;
        Serial.printf("[TX DATA ] Seq:%5u | Mode:%u | Axis:[%+5d, %+5d, %+5d, %+5d] | Btns:0x%02X | CRC:0x%04X\n",
                      txPacket.seq, txPacket.mode,
                      txPacket.axis[0], txPacket.axis[1], txPacket.axis[2], txPacket.axis[3],
                      txPacket.buttons, txPacket.crc);
        Serial.printf("[TX STATS] Ch:%d | Sent:%lu | Acked:%lu (PDR:%5.1f%%) | TelemRx:%lu | SendErr:0x%X\n",
                      WiFi.channel(), (unsigned long)packetsSent, (unsigned long)packetsAcked, pdr,
                      (unsigned long)telemReceived, (unsigned int)lastSendErr);
    }
}

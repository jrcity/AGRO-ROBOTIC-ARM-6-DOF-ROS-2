#ifndef SECRETS_H
#define SECRETS_H

/**
 * Copy this template to "secrets.h" (which is gitignored) inside:
 *   - firmware/protocol/secrets.h
 *   - firmware/arduino_robot/secrets.h
 *   - firmware/arduino_handheld/secrets.h
 *   - any bench_tests sketch folder you compile directly
 * Then fill in your local 2.4 GHz Wi-Fi credentials and Robot STA MAC.
 */
#define ROBOT_WIFI_SSID      "YOUR_HOTSPOT_SSID"
#define ROBOT_WIFI_PASS      "YOUR_HOTSPOT_PASSWORD"

// Robot ESP32-S3-CAM STA MAC Address (or leave {0xFF,...} to auto-learn on first telemetry packet)
#define ROBOT_STA_MAC_BYTES  {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

#endif // SECRETS_H


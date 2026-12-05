#ifndef ESPNOW_COMPAT_H
#define ESPNOW_COMPAT_H

#include <esp_now.h>
#include <esp_idf_version.h>

// ESP32 Arduino Core 2.x vs 3.x+ (ESP-IDF >= 5.0 / 5.5) callback compatibility
// Placed in header so Arduino's .ino prototype generator resolves typedefs cleanly.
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

#endif // ESPNOW_COMPAT_H


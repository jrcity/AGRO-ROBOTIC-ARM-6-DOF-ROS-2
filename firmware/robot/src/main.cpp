/**
 * @file main.cpp
 * @brief Unit 2: Robot Controller Firmware (GOOUUU V1.5 ESP32-S3-CAM)
 *
 * Hardware Target: V1.5 GOOUUU ESP32-S3-CAM (ESP32-S3-N16R8, 16MB Flash, 8MB
 * OPI PSRAM) Power Architecture: S-20-5 5.0V 4A AC-DC Supply (No batteries)
 *
 * Features:
 * - FreeRTOS Dual-Core Execution:
 *     - Core 0: OV3660 HTTP Server (Port 80: /, /stream, /jpg)
 *     - Core 1: Control Loop, ESP-NOW Receiver (20 Hz), UDP Server (Port 8888,
 * 50 Hz), ArduinoOTA
 * - 6-Servo PCA9685 Driver: 5 Arm Joints (Channels 0-4) + 1 Gripper Jaw
 * (Channel 5)
 * - Trapezoidal Slew-Rate, Acceleration Limiting & Mechanical Joint Limits
 * - Dual-Authority Arbitration (Handheld Joystick input ALWAYS overrides ROS
 * commands)
 * - 300 ms Safety Communication Watchdog & Soft Enable / E-Stop Switch (GPIO14)
 * - Safe Re-Arming (re-aligns targets to current posture without jumping)
 * - Wireless OTA Firmware Upload over SoftAP (192.168.4.1:3232, hostname:
 * robot-arm-s3cam)
 */

// clang-format off
// Keep <Arduino.h> and <WiFi.h> BEFORE esp_http_server.h so IPAddress.h
// is parsed before lwip/inet.h defines the INADDR_NONE macro.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <lwip/sockets.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "pins.h"
#include "protocol.h"
// clang-format on

// ================= Actuation & Kinematic Limits =================
#define NUM_SERVOS 6
// Use Wire (I2C_NUM_0) for PCA9685 because ESP32 Core 4.0.0 Camera SCCB
// (sccb-ng) claims I2C port 1 (Wire1) internally.
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire);

const uint16_t US_MIN = 500;  // -90 deg pulse width
const uint16_t US_MAX = 2500; // +90 deg pulse width

struct JointConstraints {
  float min_deg;
  float max_deg;
  float max_vel; // deg/sec
  float max_acc; // deg/sec^2
};

// Global speed multiplier (0.80 = 80% speed across all 6 servos)
static constexpr float SERVO_SPEED_SCALE = 0.80f;
// Joystick polarity multipliers (+1.0f = normal, -1.0f = inverted)
static constexpr float BASE_JOY_DIR     = -1.0f;
static constexpr float SHOULDER_JOY_DIR = +1.0f;
static constexpr float ELBOW_JOY_DIR    = +1.0f;

// Default Test 1 folded C/hook pose (keeps Shoulder vertical at 0 deg to avoid overheating):
//   Ch0 Base=0 (centered on cold boot; retained on Serial 'c'), Ch1 Shoulder=0 (vertical),
//   Ch2 Elbow=-85 (forearm horizontal), Ch3 WristPitch=+70 (wrist up), Ch4 Roll=0, Ch5 Gripper=45
static constexpr float HOME_DEG[NUM_SERVOS] = {0.0f, 0.0f, -85.0f, +70.0f, 0.0f, 45.0f};

// Symmetric velocity/acceleration limits across full -90..+90 travel (scaled to 80%).
const JointConstraints CONSTRAINTS[NUM_SERVOS] = {
    {-90.0f, +90.0f, 65.0f * SERVO_SPEED_SCALE, 100.0f}, // Joint 1: Base Yaw (PCA Ch 0 -> 52.0 deg/s)
    {-90.0f, +90.0f, 55.0f * SERVO_SPEED_SCALE, 100.0f}, // Joint 2: Shoulder Pitch (PCA Ch 1 -> 44.0 deg/s)
    {-90.0f, +90.0f, 60.0f * SERVO_SPEED_SCALE, 100.0f}, // Joint 3: Elbow Pitch (PCA Ch 2 -> 48.0 deg/s)
    {-90.0f, +90.0f, 75.0f * SERVO_SPEED_SCALE, 120.0f}, // Joint 4: Wrist Pitch (PCA Ch 3 -> 60.0 deg/s)
    {-90.0f, +90.0f, 85.0f * SERVO_SPEED_SCALE, 130.0f}, // Joint 5: Wrist Roll (PCA Ch 4 -> 68.0 deg/s)
    {0.0f, +90.0f, 28.0f * SERVO_SPEED_SCALE, 100.0f}    // Joint 6: Gripper Jaw (22.4 deg/s -> ~4.0s stroke)
};

struct ServoState {
  float current_deg;
  float current_vel;
  float target_deg;
};

ServoState servos[NUM_SERVOS];

// ================= Communications & Buffers =================
WiFiUDP udpServer;
uint8_t udpRxBuffer[64];
IPAddress lastPcIp(192, 168, 4, 2);
uint16_t lastPcPort = DEFAULT_PC_UDP_PORT;

uint8_t handheldMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
EspNowControlPacket rxHandheldPacket;
EspNowTelemetryPacket txHandheldTelem;
portMUX_TYPE espnowMux = portMUX_INITIALIZER_UNLOCKED;

// State Variables
RobotOperatingMode activeMode = MODE_JOINT_A;
RobotFaultCode activeFault = FAULT_NONE;
FruitReachStatus fruitStatus = REACH_NONE;

uint32_t lastHandheldPacketTime = 0;
uint32_t lastUdpPacketTime = 0;
bool estopTriggered = false;
bool pcaDetected = false;
bool forcePcaRefresh = true;
volatile bool otaUpdating = false;

// HTTP Server Handles (Port 80 for / and /jpg; Port 81 for /stream)
static httpd_handle_t web_httpd = NULL;
static httpd_handle_t stream_httpd = NULL;
esp_err_t camInitErr = ESP_FAIL;
uint16_t camPid = 0;

// ================= Math & Utility Functions =================

uint16_t usToCounts(uint16_t us) {
  return (uint16_t)((us * 4096UL) / 20000UL); // 50 Hz = 20,000 us frame
}

uint16_t degToUs(uint8_t idx, float deg) {
  float clamped =
      constrain(deg, CONSTRAINTS[idx].min_deg, CONSTRAINTS[idx].max_deg);
  if (idx == 5) {
    // Gripper: 0 deg = 500 us, 45 deg (boot reset) = 1500 us, 90 deg = 2500 us
    return (uint16_t)(US_MIN + (clamped / 90.0f) * (US_MAX - US_MIN));
  }
  // Arm joints 0..4: 0 deg (boot reset) = exact 1500 us (matches bench_pca9685 'c')
  // while CONSTRAINTS[idx].min_deg / max_deg still enforce safe travel stops.
  float us = 1500.0f + (clamped / 90.0f) * 1000.0f;
  return (uint16_t)constrain((int)us, US_MIN, US_MAX);
}

// Drive onboard WS2812 RGB LED (GPIO 48) only when color changes.
// GOOUUU V1.5 ESP32-S3-CAM swaps R/G byte order in rgbLedWrite() (arg1=Green, arg2=Red).
void setRobotRgb(uint8_t r, uint8_t g, uint8_t b) {
  static uint8_t lr = 255, lg = 255, lb = 255;
  if (r != lr || g != lg || b != lb) {
    rgbLedWrite(PIN_ONBOARD_RGB, g, r, b);
    lr = r;
    lg = g;
    lb = b;
  }
}

/**
 * @brief Trapezoidal Slew-Rate and Acceleration Limiting.
 */
void updateServos(float dt) {
  if (!pcaDetected || otaUpdating)
    return;

  static uint16_t lastCounts[NUM_SERVOS] = {0};
  static uint32_t lastGripMoveMs = 0;
  static bool gripIdleOff = false;
  if (lastGripMoveMs == 0) {
    lastGripMoveMs = millis();
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    float err = servos[i].target_deg - servos[i].current_deg;
    if (i == 5) {
      // Pure linear constant-speed slew for Gripper so click-to-open/close glides smoothly
      float maxStep = CONSTRAINTS[5].max_vel * dt;
      if (fabs(err) <= maxStep) {
        servos[5].current_deg = servos[5].target_deg;
      } else {
        servos[5].current_deg += (err > 0.0f ? maxStep : -maxStep);
      }
      servos[5].current_vel = 0.0f;
    } else if (fabs(err) < 0.15f) {
      servos[i].current_deg = servos[i].target_deg;
      servos[i].current_vel = 0.0f;
    } else {
      float dir = (err > 0.0f) ? 1.0f : -1.0f;
      float maxAcc = CONSTRAINTS[i].max_acc;
      float maxVel = CONSTRAINTS[i].max_vel;

      float stopDist =
          (servos[i].current_vel * servos[i].current_vel) / (2.0f * maxAcc);

      if (fabs(err) <= stopDist && (servos[i].current_vel * dir > 0)) {
        servos[i].current_vel -= dir * maxAcc * dt;
        if (servos[i].current_vel * dir < 0.0f)
          servos[i].current_vel = 0.0f;
      } else {
        servos[i].current_vel += dir * maxAcc * dt;
        if (fabs(servos[i].current_vel) > maxVel) {
          servos[i].current_vel = dir * maxVel;
        }
      }
      servos[i].current_deg += servos[i].current_vel * dt;
    }

    servos[i].current_deg = constrain(
        servos[i].current_deg, CONSTRAINTS[i].min_deg, CONSTRAINTS[i].max_deg);

    uint16_t us = degToUs(i, servos[i].current_deg);
    uint16_t counts = usToCounts(us);
    if (i == 5) {
      // Auto-silence gripper PWM after 350 ms idle so servo stops buzzing/twitching
      bool gripMoving = (counts != lastCounts[5]) ||
                        (fabs(servos[5].target_deg - servos[5].current_deg) > 0.05f);
      if (gripMoving) {
        lastGripMoveMs = millis();
        gripIdleOff = false;
        pwm.setPWM(5, 0, counts);
        lastCounts[5] = counts;
      } else if (!gripIdleOff && (millis() - lastGripMoveMs >= 350)) {
        pwm.setPWM(5, 0, 4096); // PCA9685 FULL_OFF: releases PWM cleanly until next stick command
        gripIdleOff = true;
      } else if (forcePcaRefresh) {
        pwm.setPWM(5, 0, gripIdleOff ? 4096 : counts);
      }
    } else if (forcePcaRefresh || counts != lastCounts[i]) {
      pwm.setPWM(i, 0, counts);
      lastCounts[i] = counts;
    }
  }
  forcePcaRefresh = false;
}

/**
 * @brief Checks PCA9685 MODE1 register (0x00) & I2C health; auto-recovers
 *        from power brownout resets (SLEEP=1) or I2C bus stalls so servos never freeze.
 */
void checkAndRecoverPca9685() {
  Wire.beginTransmission(0x40);
  Wire.write((uint8_t)0x00); // MODE1 register
  uint8_t err = Wire.endTransmission(false);
  uint8_t mode1 = 0xFF;
  if (err == 0 && Wire.requestFrom((uint8_t)0x40, (uint8_t)1) == 1) {
    mode1 = Wire.read();
  }

  // Healthy PCA9685 after pwm.begin() has SLEEP(0x10)=0 and AI(0x20)=1
  if (err != 0 || mode1 == 0xFF || (mode1 & 0x10) != 0 || (mode1 & 0x20) == 0) {
    Serial.printf("[PCA-RECOVER] Glitch detected (i2cErr=%u, MODE1=0x%02X) -> Re-initializing PCA9685!\n",
                  err, mode1);
    Wire.end();
    delay(2);
    Wire.begin(PIN_PCA_SDA, PIN_PCA_SCL, 100000);
    Wire.setTimeOut(20);
    Wire.beginTransmission(0x40);
    pcaDetected = (Wire.endTransmission() == 0);
    if (pcaDetected) {
      pwm.begin();
      pwm.setOscillatorFrequency(27000000);
      pwm.setPWMFreq(50);
      forcePcaRefresh = true;
      if (activeFault == FAULT_PCA9685_I2C_ERROR) {
        activeFault = FAULT_NONE;
      }
      Serial.println("[PCA-RECOVER] PCA9685 restored to 50 Hz!");
    } else {
      activeFault = FAULT_PCA9685_I2C_ERROR;
    }
  } else {
    pcaDetected = true;
    if (activeFault == FAULT_PCA9685_I2C_ERROR) {
      activeFault = FAULT_NONE;
    }
    // Periodically refresh outputs at 1 Hz in case a single I2C frame dropped
    forcePcaRefresh = true;
  }
}

// ================= ESP-NOW Receive Callback (Types defined in pins.h)
// =================

void onEspNowRecv(EspNowRecvArg recv_info, const uint8_t *data, int len) {
  const uint8_t *srcMac = ESPNOW_GET_MAC(recv_info);
  if (len == sizeof(EspNowControlPacket)) {
    EspNowControlPacket temp;
    memcpy(&temp, data, sizeof(EspNowControlPacket));

    if (temp.magic == ESPNOW_MAGIC_CTRL) {
      uint16_t crc = calculate_crc16(
          (uint8_t *)&temp, sizeof(EspNowControlPacket) - sizeof(uint16_t));
      if (crc == temp.crc) {
        portENTER_CRITICAL(&espnowMux);
        rxHandheldPacket = temp;
        lastHandheldPacketTime = millis();
        portEXIT_CRITICAL(&espnowMux);

        if (handheldMac[0] == 0xFF) {
          memcpy(handheldMac, srcMac, 6);
          esp_now_peer_info_t peer = {};
          memcpy(peer.peer_addr, handheldMac, 6);
          peer.channel = 0; // Follow active Wi-Fi channel
          peer.encrypt = false;
          esp_now_add_peer(&peer);
        }
      }
    }
  }
}

// ================= HTTP MJPEG Streamer & Calibration Page (Core 0)
// =================

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t index_handler(httpd_req_t *req) {
  char html[2304];
  String ipStr = WiFi.localIP().toString();
  snprintf(html, sizeof(html),
           "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
           "<title>Robot Arm S3-CAM</title>"
           "<style>body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:14px}"
           ".box{position:relative;display:inline-block;border:2px solid #444;background:#000}"
           "#v{display:block;width:min(94vw,800px);aspect-ratio:4/3;object-fit:contain}"
           ".ch{position:absolute;top:50%%;left:50%%;width:24px;height:24px;margin:-12px 0 0 -12px;"
           "border:2px solid #0f0;border-radius:50%%;pointer-events:none}"
           ".bar{margin:10px auto;display:flex;gap:8px;justify-content:center;flex-wrap:wrap}"
           "button{background:#222;color:#eee;border:1px solid #555;padding:6px 12px;border-radius:4px;cursor:pointer}"
           "button:hover{background:#353}.err{color:#f55;font-weight:bold}</style></head>"
           "<body><h3>6-DOF Agri-Arm Vision (GOOUUU V1.5)</h3>"
           "<p>Cam: <span class='%s'>%s (0x%X)</span> | PID: 0x%04X | PSRAM: <span class='%s'>%s</span></p>"
           "<div class='box'><img id='v' src='http://%s:81/stream'><div class='ch'></div></div>"
           "<div class='bar'>"
           "<button onclick='sc(6,20)'>320x240 Fast</button>"
           "<button onclick='sc(8,18)'>400x296 Steady</button>"
           "<button onclick='sc(9,20)'>480x320 Smooth</button>"
           "<button onclick='sc(10,22)'>640x480 Sharp</button>"
           "</div>"
           "<p><a href='/jpg' target='_blank' style='color:#4af'>Capture JPG</a> | "
           "Raw stream: <code>http://%s:81/stream</code></p>"
           "<script>function sc(fs,q){fetch('/cam?fs='+fs+'&q='+q);}</script>"
           "</body></html>",
           (camInitErr == ESP_OK) ? "" : "err",
           (camInitErr == ESP_OK) ? "OK" : "FAILED", (unsigned int)camInitErr,
           camPid, psramFound() ? "" : "err",
           psramFound() ? "DETECTED" : "NOT FOUND (Enable OPI PSRAM!)",
           ipStr.c_str(), ipStr.c_str());
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, strlen(html));
}

static esp_err_t cam_ctrl_handler(httpd_req_t *req) {
  if (camInitErr != ESP_OK) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  char qbuf[64] = {0};
  if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
    char val[12];
    if (httpd_query_key_value(qbuf, "fs", val, sizeof(val)) == ESP_OK) {
      int fs = atoi(val);
      if (fs >= FRAMESIZE_QQVGA && fs <= FRAMESIZE_VGA) {
        s->set_framesize(s, (framesize_t)fs);
      }
    }
    if (httpd_query_key_value(qbuf, "q", val, sizeof(val)) == ESP_OK) {
      int q = atoi(val);
      if (q >= 10 && q <= 40) {
        s->set_quality(s, q);
      }
    }
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t jpg_handler(httpd_req_t *req) {
  if (camInitErr != ESP_OK) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition",
                     "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  if (camInitErr != ESP_OK) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char hdr_buf[128];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
    return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  int nodelay = 1;
  int sock = httpd_req_to_sockfd(req);
  if (sock >= 0) {
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
  }

  int misses = 0;
  uint32_t sentFrames = 0;
  uint32_t dropBad = 0;
  uint64_t totalBytes = 0;
  uint32_t statT0 = millis();

  while (!otaUpdating) {
    fb = esp_camera_fb_get();
    if (!fb) {
      if (++misses > 10) {
        Serial.println("[CAM] Camera capture stalled");
        res = ESP_FAIL;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(15));
      continue;
    }

    // Validate complete JPEG frame: SOI (0xFF 0xD8) and EOI (0xFF 0xD9 near tail)
    bool validJpg = (fb->len >= 128 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8);
    if (validJpg) {
      bool foundEoi = false;
      size_t tailStart = (fb->len > 16) ? (fb->len - 16) : 2;
      for (size_t i = fb->len - 1; i > tailStart; i--) {
        if (fb->buf[i - 1] == 0xFF && fb->buf[i] == 0xD9) {
          foundEoi = true;
          break;
        }
      }
      validJpg = foundEoi;
    }
    if (!validJpg) {
      dropBad++;
      esp_camera_fb_return(fb);
      fb = NULL;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    misses = 0;

    // Combine boundary + JPEG part header into 1 chunk (2 TCP writes per frame instead of 3)
    size_t hlen = snprintf(hdr_buf, sizeof(hdr_buf), "%sContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                           _STREAM_BOUNDARY, (unsigned int)fb->len);
    res = httpd_resp_send_chunk(req, hdr_buf, hlen);
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }

    if (res == ESP_OK) {
      sentFrames++;
      totalBytes += fb->len;
    }
    esp_camera_fb_return(fb);
    fb = NULL;

    if (res != ESP_OK)
      break;

    uint32_t nowMs = millis();
    if (nowMs - statT0 >= 5000) {
      float sec = (nowMs - statT0) / 1000.0f;
      float fps = sentFrames / sec;
      float avgKb = (sentFrames > 0) ? (totalBytes / (1024.0f * sentFrames)) : 0.0f;
      Serial.printf("[CAM-STAT] Stream: %.1f fps | Avg: %.1f KB | DropBad: %lu\n",
                    fps, avgKb, (unsigned long)dropBad);
      sentFrames = 0;
      totalBytes = 0;
      dropBad = 0;
      statT0 = nowMs;
    }

    vTaskDelay(pdMS_TO_TICKS(10)); // Yield 10ms to Core 0 Wi-Fi/ESP-NOW without throttling
  }
  return res;
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.stack_size = 8192;
  config.core_id = 0;
  config.lru_purge_enable = true;

  httpd_uri_t index_uri = {.uri = "/",
                           .method = HTTP_GET,
                           .handler = index_handler,
                           .user_ctx = NULL};
  httpd_uri_t jpg_uri = {.uri = "/jpg",
                         .method = HTTP_GET,
                         .handler = jpg_handler,
                         .user_ctx = NULL};
  httpd_uri_t cam_uri = {.uri = "/cam",
                         .method = HTTP_GET,
                         .handler = cam_ctrl_handler,
                         .user_ctx = NULL};

  if (httpd_start(&web_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(web_httpd, &index_uri);
    httpd_register_uri_handler(web_httpd, &jpg_uri);
    httpd_register_uri_handler(web_httpd, &cam_uri);
  }

  httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
  stream_cfg.server_port = 81;
  stream_cfg.ctrl_port = 32769;
  stream_cfg.stack_size = 6144;
  stream_cfg.core_id = 0;
  stream_cfg.max_open_sockets = 4;
  stream_cfg.lru_purge_enable = true;

  httpd_uri_t stream_uri = {.uri = "/stream",
                            .method = HTTP_GET,
                            .handler = stream_handler,
                            .user_ctx = NULL};
  if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }

  Serial.println("[HTTP] Port 80 (/, /jpg) & Port 81 (/stream) started.");
}

void cameraTask(void *pvParameters) {
  camera_config_t config = {}; // Zero-init all fields (Core 3.x safety)
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_D0;
  config.pin_d1 = CAM_PIN_D1;
  config.pin_d2 = CAM_PIN_D2;
  config.pin_d3 = CAM_PIN_D3;
  config.pin_d4 = CAM_PIN_D4;
  config.pin_d5 = CAM_PIN_D5;
  config.pin_d6 = CAM_PIN_D6;
  config.pin_d7 = CAM_PIN_D7;
  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;
  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;
  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz =
      10000000; // 10 MHz prevents OV3660 LCD_CAM DMA -> FB-OVF glitches
  config.frame_size = FRAMESIZE_CIF;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  // Single buffer in internal SRAM avoids OPI PSRAM bus contention & GRAB_LATEST tearing on OV3660
  config.fb_location = CAMERA_FB_IN_DRAM;
  config.jpeg_quality = 18;
  config.fb_count = 1;
  config.jpeg_buffer_size = 36864; // 36 KB internal SRAM fits QVGA/CIF/HVGA/VGA cleanly

  camInitErr = esp_camera_init(&config);
  if (camInitErr != ESP_OK) {
    Serial.printf("[CAM] Camera init failed with error 0x%x\n", camInitErr);
  } else {
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      camPid = s->id.PID;
      if (camPid == OV3660_PID) {
        s->set_vflip(s, 1);
        s->set_brightness(s, 1);
        s->set_saturation(s, -2);
      }
      s->set_gainceiling(s, GAINCEILING_16X);
      s->set_framesize(s, FRAMESIZE_CIF);
      Serial.printf("[CAM] Ready PID=0x%04X CIF(400x296) q=18 @ 10MHz DRAM-1buf\n", camPid);
    }
    vTaskDelay(pdMS_TO_TICKS(300));
  }

  startCameraServer();
  vTaskDelete(NULL);
}

// ================= OTA Setup =================

void setupOTA() {
  ArduinoOTA.setHostname("robot-arm-s3cam");

  ArduinoOTA.onStart([]() {
    otaUpdating = true;
    // Put PCA9685 into sleep / hold outputs safely during flash erase
    if (pcaDetected) {
      pwm.sleep();
    }
    setRobotRgb(24, 16, 0); // Amber: OTA flash upload
    digitalWrite(PIN_FAULT_LED, HIGH);
    Serial.println("\n[OTA] Robot firmware upload starting...");
  });

  ArduinoOTA.onEnd(
      []() { Serial.println("\n[OTA] Upload complete. Rebooting..."); });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    static uint8_t lastPct = 255;
    uint8_t pct = (progress * 100U) / total;
    if (pct / 10 != lastPct / 10) {
      lastPct = pct;
      Serial.printf("[OTA] Progress: %u%%\n", pct);
    }
  });

  ArduinoOTA.onError([](ota_error_t error) {
    otaUpdating = false;
    if (pcaDetected) {
      pwm.wakeup();
    }
    Serial.printf("[OTA] Error[%u]\n", error);
  });

  ArduinoOTA.begin();
  Serial.print("[OTA] Ready! IP: ");
  Serial.print(WiFi.localIP());
  Serial.println(" (hostname: robot-arm-s3cam.local)");
}

// ================= Setup & Main Control Loop =================

void setup() {
  // Initialize I2C and silence ALL PCA9685 channels IMMEDIATELY on reset BEFORE pwm.begin(),
  // because PCA9685 keeps stale registers across ESP32 RST and pwm.begin() briefly sets 1000 Hz.
  Wire.begin(PIN_PCA_SDA, PIN_PCA_SCL, 100000);
  Wire.setTimeOut(20);
  Wire.beginTransmission(0x40);
  pcaDetected = (Wire.endTransmission() == 0);
  if (pcaDetected) {
    Wire.beginTransmission(0x40);
    Wire.write((uint8_t)0xFB); // ALL_LED_ON_H
    Wire.write((uint8_t)0x00);
    Wire.endTransmission();

    Wire.beginTransmission(0x40);
    Wire.write((uint8_t)0xFD); // ALL_LED_OFF_H
    Wire.write((uint8_t)0x10); // Bit 4 = FULL_OFF across Ch 0..15
    Wire.endTransmission();
  }

  Serial.begin(115200);
  delay(300);

  pinMode(PIN_FAULT_LED, OUTPUT);
  digitalWrite(PIN_FAULT_LED, LOW);
  setRobotRgb(0, 24, 0); // Blinking/booting green until handheld connects
  pinMode(PIN_ESTOP_SENSE, INPUT_PULLUP);

  if (pcaDetected) {
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    for (int ch = 0; ch < NUM_SERVOS; ch++) {
      pwm.setPWM(ch, 0, 4096); // Confirm every servo stays OFF until its sequential turn
    }
    delay(150);
    Serial.println("[PCA9685] Found at 0x40 on GPIO1(SDA)/GPIO2(SCL)");
  } else {
    activeFault = FAULT_PCA9685_I2C_ERROR;
    Serial.println("[ERROR] PCA9685 NOT found at 0x40! Check VCC=3V3, GND, "
                   "SDA=G1, SCL=G2.");
  }

  // Initialize Test 1 default home pose (sequentially one joint after another)
  Serial.println("[CAL] Starting sequential servo homing to Test 1 C-pose...");
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].current_deg = HOME_DEG[i];
    servos[i].target_deg = HOME_DEG[i];
    servos[i].current_vel = 0.0f;
    if (pcaDetected) {
      uint16_t us = degToUs(i, servos[i].current_deg);
      Serial.printf("[CAL] Homing Ch %d -> %.0f deg (%u us)\n",
                    i, servos[i].current_deg, us);
      pwm.setPWM(i, 0, usToCounts(us));
      // Calibrate one servo at a time (800 ms settle per joint) so reset never moves all servos at once
      setRobotRgb(0, (i % 2 == 0) ? 24 : 0, 0);
      delay(800);
    }
  }
  Serial.println("[CAL] Sequential homing complete. Type 'h' in Serial Monitor for calibration commands.");

  // Connect to Shared Hotspot (2.4 GHz band; credentials in secrets.h)
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.begin(ROBOT_WIFI_SSID, ROBOT_WIFI_PASS);
  Serial.printf("[WIFI] Connecting to '%s'", ROBOT_WIFI_SSID);
  uint32_t wifiT0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - wifiT0 < 15000)) {
    bool bootBlink = ((millis() % 1000) < 500);
    setRobotRgb(0, bootBlink ? 24 : 0, 0);
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WIFI] Connected! IP: %s | Ch: %d\n",
                  WiFi.localIP().toString().c_str(), WiFi.channel());
  } else {
    WiFi.disconnect(false);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    Serial.println("[WARN] Hotspot not found within 15s -> Locked to Channel 1 for ESP-NOW.");
  }

  // Setup mDNS + ArduinoOTA
  MDNS.begin("robot-arm-s3cam");
  setupOTA();

  // Initialize UDP Socket Server for ROS 2 PC
  udpServer.begin(DEFAULT_ROBOT_UDP_PORT);
  Serial.printf("[UDP] Listening on port %d\n", DEFAULT_ROBOT_UDP_PORT);

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW init failed!");
  } else {
    esp_now_register_recv_cb(onEspNowRecv);
  }

  // Launch Camera Task pinned to Core 0 (8 KB stack for esp_camera_init + httpd)
  xTaskCreatePinnedToCore(cameraTask, "CameraTask", 8192, NULL, 1, NULL, 0);
}

// Sequential runtime calibration helper over Serial Monitor (115200 baud)
void processCalibrationSerial(bool estopActive) {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char cmd = line.charAt(0);
  if (cmd == 'c' || cmd == 'C') {
    if (estopActive || !pcaDetected) {
      Serial.println("[CAL] Cannot calibrate: E-Stop active or PCA9685 missing.");
      return;
    }
    Serial.println("[CAL] Moving sequentially to Test 1 C-pose (retaining Base Ch 0)...");
    Serial.printf("[CAL] Ch 0 retained at %.0f deg\n", servos[0].current_deg);
    servos[0].target_deg = servos[0].current_deg;
    servos[0].current_vel = 0.0f;
    for (int i = 1; i < NUM_SERVOS; i++) {
      servos[i].current_deg = HOME_DEG[i];
      servos[i].target_deg = HOME_DEG[i];
      servos[i].current_vel = 0.0f;
      uint16_t us = degToUs(i, servos[i].current_deg);
      pwm.setPWM(i, 0, usToCounts(us));
      Serial.printf("[CAL] Ch %d -> %.0f deg (%u us)\n", i, servos[i].current_deg, us);
      delay(800);
    }
    forcePcaRefresh = true;
    Serial.println("[CAL] Sequential Test 1 C-pose calibration complete!");
  } else if (cmd == 'z' || cmd == 'Z') {
    if (estopActive || !pcaDetected) {
      Serial.println("[CAL] Cannot zero: E-Stop active or PCA9685 missing.");
      return;
    }
    Serial.println("[CAL] Centering all servos sequentially to vertical 1500 us...");
    for (int i = 0; i < NUM_SERVOS; i++) {
      servos[i].current_deg = (i == 5) ? 45.0f : 0.0f;
      servos[i].target_deg = servos[i].current_deg;
      servos[i].current_vel = 0.0f;
      uint16_t us = degToUs(i, servos[i].current_deg);
      pwm.setPWM(i, 0, usToCounts(us));
      Serial.printf("[CAL] Ch %d -> %.0f deg (%u us)\n", i, servos[i].current_deg, us);
      delay(800);
    }
    forcePcaRefresh = true;
    Serial.println("[CAL] Sequential vertical center complete!");
  } else if (cmd == 's' || cmd == 'S') {
    int ch = 0;
    float deg = 0.0f;
    if (sscanf(line.c_str() + 1, "%d %f", &ch, &deg) == 2 && ch >= 0 && ch < NUM_SERVOS) {
      if (estopActive || !pcaDetected) {
        Serial.println("[CAL] Blocked: E-Stop active or PCA9685 missing.");
        return;
      }
      if (activeMode == MODE_FAULT) {
        Serial.println("[CAL] Link lost (watchdog hold active) -> connect handheld or use bench_pca9685 for 's'.");
        return;
      }
      servos[ch].target_deg = constrain(deg, CONSTRAINTS[ch].min_deg, CONSTRAINTS[ch].max_deg);
      Serial.printf("[CAL] Ch %d target -> %.1f deg\n", ch, servos[ch].target_deg);
    } else {
      Serial.println("[ERR] Usage: s <ch 0-5> <deg>");
    }
  } else if (cmd == 'h' || cmd == 'H' || cmd == '?') {
    Serial.println("[CAL] Serial commands: 'c' = Test 1 C-pose (keeps Base) | 'z' = vertical 1500 us | 's <ch> <deg>' = move joint");
  }
}

void loop() {
  ArduinoOTA.handle();
  if (otaUpdating) {
    delay(5);
    return;
  }

  static uint32_t lastLoopTime = millis();
  uint32_t now = millis();
  float dt = (now - lastLoopTime) / 1000.0f;
  if (dt <= 0.0f || dt > 0.1f)
    dt = 0.01f;
  lastLoopTime = now;

  // 1. Soft Enable / E-Stop Slide Switch Check (GPIO14, Active LOW)
  bool estopActive = (digitalRead(PIN_ESTOP_SENSE) == LOW);
  processCalibrationSerial(estopActive);
  if (estopActive) {
    activeFault = FAULT_HARDWARE_ESTOP;
    activeMode = MODE_FAULT;
    estopTriggered = true;
  } else if (estopTriggered) {
    // Safe re-arming: re-align target setpoints to current rested angles to
    // prevent jump
    for (int i = 0; i < NUM_SERVOS; i++) {
      servos[i].target_deg = servos[i].current_deg;
      servos[i].current_vel = 0.0f;
    }
    estopTriggered = false;
    if (activeFault == FAULT_HARDWARE_ESTOP) {
      activeFault = FAULT_NONE;
    }
  }

  // Nominal 5V PSU telemetry (S-20-5 replaces batteries; no ADC divider fault
  // lockout)
  uint16_t psuMv = estopActive ? 0 : 5000;

  // 2. UDP Command Processing (ROS 2 PC Interface, 21 bytes)
  int packetSize = udpServer.parsePacket();
  if (packetSize >= sizeof(UdpJointCommandPacket)) {
    udpServer.read(udpRxBuffer, sizeof(UdpJointCommandPacket));
    UdpJointCommandPacket *cmd = (UdpJointCommandPacket *)udpRxBuffer;

    if (cmd->magic[0] == UDP_MAGIC_0 && cmd->magic[1] == UDP_MAGIC_1 &&
        cmd->version == UDP_PROTOCOL_VERSION) {
      uint16_t crc = calculate_crc16(
          udpRxBuffer, sizeof(UdpJointCommandPacket) - sizeof(uint16_t));
      if (crc == cmd->crc) {
        lastUdpPacketTime = now;
        lastPcIp = udpServer.remoteIP();
        lastPcPort = udpServer.remotePort();

        if (!estopActive && activeMode == MODE_ROS &&
            activeFault == FAULT_NONE) {
          for (int i = 0; i < 5; i++) {
            float deg = (cmd->joint_targets[i] / 1000.0f) * (180.0f / M_PI);
            servos[i].target_deg = deg;
          }
          servos[5].target_deg = (cmd->gripper_target / 1000.0f) * 90.0f;
        }
      }
    }
  }

  // 3. Sovereign Arbitration & Watchdog (300 ms, atomic snapshot avoids unsigned underflow)
  EspNowControlPacket hhPkt;
  uint32_t hhTime;
  portENTER_CRITICAL(&espnowMux);
  hhPkt = rxHandheldPacket;
  hhTime = lastHandheldPacketTime;
  portEXIT_CRITICAL(&espnowMux);

  uint32_t checkNow = millis(); // Read AFTER hhTime so (checkNow - hhTime) cannot underflow
  bool handheldAlive = (hhTime > 0) &&
                       ((int32_t)(checkNow - hhTime) <= WATCHDOG_TIMEOUT_MS);
  bool udpAlive = (lastUdpPacketTime > 0) &&
                  ((int32_t)(checkNow - lastUdpPacketTime) <= WATCHDOG_TIMEOUT_MS);

  if (!estopActive) {
    if (handheldAlive) {
      activeMode = (RobotOperatingMode)hhPkt.mode;

      bool stickDisplaced = (abs(hhPkt.axis[0]) > 250 ||
                             abs(hhPkt.axis[1]) > 250 ||
                             abs(hhPkt.axis[2]) > 250 ||
                             abs(hhPkt.axis[3]) > 250);
      if (activeMode == MODE_ROS && stickDisplaced) {
        activeMode = MODE_JOINT_A;
        activeFault = FAULT_MANUAL_OVERRIDE;
      } else if (activeMode == MODE_ROS && !udpAlive) {
        activeFault = FAULT_WATCHDOG_TIMEOUT;
        activeMode = MODE_FAULT;
      } else if (activeFault == FAULT_WATCHDOG_TIMEOUT ||
                 activeFault == FAULT_MANUAL_OVERRIDE) {
        activeFault = FAULT_NONE;
      }
    } else {
      activeFault = FAULT_WATCHDOG_TIMEOUT;
      activeMode = MODE_FAULT;
    }
  }

  // 4. Update Targets Based on Active Mode
  bool joy2WristBank = (activeMode == MODE_JOINT_B);

  if (!estopActive && handheldAlive && activeFault == FAULT_NONE &&
      (activeMode == MODE_JOINT_A || activeMode == MODE_JOINT_B)) {
    // Reject small residual axis noise (< +-150) and start ramp smoothly from 0 at threshold
    static const int16_t ROBOT_AXIS_DEADBAND = 150;
    auto applyStick = [&](int16_t raw) -> float {
      if (abs(raw) < ROBOT_AXIS_DEADBAND) return 0.0f;
      float mag = (float)(abs(raw) - ROBOT_AXIS_DEADBAND) / (1000.0f - ROBOT_AXIS_DEADBAND);
      return (raw > 0) ? mag : -mag;
    };

    // Joy 1 ALWAYS controls Base (Ch0, inverted) and Shoulder (Ch1, normal) at 80% speed
    servos[0].target_deg += BASE_JOY_DIR * applyStick(hhPkt.axis[0]) * (45.0f * SERVO_SPEED_SCALE) * dt;     // J1X -> Ch0 Base (36.0 deg/s)
    servos[1].target_deg += SHOULDER_JOY_DIR * applyStick(hhPkt.axis[1]) * (45.0f * SERVO_SPEED_SCALE) * dt; // J1Y -> Ch1 Shoulder (36.0 deg/s)

    if (activeMode == MODE_JOINT_A) {
      // Bank A: Joy 2 controls Elbow (Ch2, normal) + Wrist Pitch (Ch3, normal) at 80% speed
      servos[2].target_deg += ELBOW_JOY_DIR * applyStick(hhPkt.axis[2]) * (45.0f * SERVO_SPEED_SCALE) * dt; // J2X -> Ch2 Elbow (36.0 deg/s)
      servos[3].target_deg += applyStick(hhPkt.axis[3]) * (45.0f * SERVO_SPEED_SCALE) * dt;                 // J2Y -> Ch3 Wrist Pitch (36.0 deg/s)
    } else {
      // Bank B: Joy 2 switches to Wrist Roll (Ch4) + Gripper (Ch5) (80% speed)
      servos[4].target_deg += applyStick(hhPkt.axis[2]) * (60.0f * SERVO_SPEED_SCALE) * dt; // J2X -> Ch4 Wrist Roll (48.0 deg/s)
      servos[5].target_deg += applyStick(hhPkt.axis[3]) * (28.0f * SERVO_SPEED_SCALE) * dt; // J2Y -> Ch5 Gripper linear (22.4 deg/s)
    }
  } else if (activeMode == MODE_FAULT || estopActive) {
    for (int i = 0; i < NUM_SERVOS; i++) {
      servos[i].target_deg = servos[i].current_deg;
    }
  }

  // Clamp targets cleanly to physical joint constraints
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].target_deg = constrain(servos[i].target_deg,
                                     CONSTRAINTS[i].min_deg,
                                     CONSTRAINTS[i].max_deg);
  }

  // 5. Periodic PCA9685 Health Check & Servo Actuation via Motion Profiling
  static uint32_t lastPcaCheckMs = 0;
  if (now - lastPcaCheckMs >= 1000) {
    lastPcaCheckMs = now;
    checkAndRecoverPca9685();
  }
  updateServos(dt);

  // 5b. Robot Serial Monitor Mapping & Servo Output Log (1 Hz to avoid UART stall)
  static uint32_t lastDiagMs = 0;
  if (now - lastDiagMs >= 1000) {
    lastDiagMs = now;
    const char *mStr = (activeMode == MODE_JOINT_A) ? "MAN_ELB/WP" :
                       (activeMode == MODE_JOINT_B) ? "MAN_ROL/GR" :
                       (activeMode == MODE_ROS)     ? "AUTO_ROS2"  :
                       (activeMode == MODE_DRIVE)   ? "DRIVE"      : "FAULT";
    if (joy2WristBank) {
      Serial.printf("[CTRL %s] Link:%s Fault:%u EStop:%d PCA:%d | J1X->Ch0:%+5d J1Y->Ch1:%+5d | J2X->Ch4:%+5d J2Y->Ch5:%+5d\n",
                    mStr, handheldAlive ? "OK" : "NO", (unsigned)activeFault,
                    estopActive ? 1 : 0, pcaDetected ? 1 : 0,
                    hhPkt.axis[0], hhPkt.axis[1],
                    hhPkt.axis[2], hhPkt.axis[3]);
    } else {
      Serial.printf("[CTRL %s] Link:%s Fault:%u EStop:%d PCA:%d | J1X->Ch0:%+5d J1Y->Ch1:%+5d | J2X->Ch2:%+5d J2Y->Ch3:%+5d\n",
                    mStr, handheldAlive ? "OK" : "NO", (unsigned)activeFault,
                    estopActive ? 1 : 0, pcaDetected ? 1 : 0,
                    hhPkt.axis[0], hhPkt.axis[1],
                    hhPkt.axis[2], hhPkt.axis[3]);
    }
    Serial.printf("[PCA] Ch0:%.0fd(%uus) Ch1:%.0fd(%uus) Ch2:%.0fd(%uus) Ch3:%.0fd(%uus) Ch4:%.0fd(%uus) Ch5:%.0fd(%uus)\n",
                  servos[0].current_deg, degToUs(0, servos[0].current_deg),
                  servos[1].current_deg, degToUs(1, servos[1].current_deg),
                  servos[2].current_deg, degToUs(2, servos[2].current_deg),
                  servos[3].current_deg, degToUs(3, servos[3].current_deg),
                  servos[4].current_deg, degToUs(4, servos[4].current_deg),
                  servos[5].current_deg, degToUs(5, servos[5].current_deg));
  }

  // Onboard WS2812 RGB LED (GPIO 48) Status Indication:
  //   Red Steady   = Hardware E-Stop or PCA9685 I2C Fault
  //   Green Blink  = Not Connected (waiting for Handheld ESP-NOW or UDP watchdog)
  //   Blue Blink   = Connected + ROS 2 Auto Mode
  //   Green Steady = Connected + Manual Control (Joint A or Joint B)
  if (estopActive || activeFault == FAULT_HARDWARE_ESTOP ||
      activeFault == FAULT_PCA9685_I2C_ERROR) {
    setRobotRgb(36, 0, 0);
    digitalWrite(PIN_FAULT_LED, HIGH);
  } else if (!handheldAlive || activeFault == FAULT_WATCHDOG_TIMEOUT) {
    bool blinkOn = (now % 1000 < 500);
    setRobotRgb(0, blinkOn ? 24 : 0, 0);
    digitalWrite(PIN_FAULT_LED, blinkOn ? HIGH : LOW);
  } else if (activeMode == MODE_ROS) {
    bool blinkOn = (now % 1000 < 500);
    setRobotRgb(0, 0, blinkOn ? 32 : 0);
    digitalWrite(PIN_FAULT_LED, blinkOn ? HIGH : LOW);
  } else {
    setRobotRgb(0, 24, 0);
    digitalWrite(PIN_FAULT_LED, LOW);
  }

  // 6. 10 Hz Telemetry Broadcast (every 100 ms)
  static uint32_t lastTelemTime = 0;
  if (now - lastTelemTime >= 100) {
    lastTelemTime = now;

    // (A) Send 22-byte ESP-NOW Telemetry to Handheld
    txHandheldTelem.magic = ESPNOW_MAGIC_TELEM;
    txHandheldTelem.active_mode = (uint8_t)activeMode;
    txHandheldTelem.fault_code = (uint8_t)activeFault;
    txHandheldTelem.reach_status = (uint8_t)fruitStatus;
    txHandheldTelem.robot_battery_mv = psuMv;
    for (int i = 0; i < 5; i++) {
      txHandheldTelem.joint_angles_deg[i] = (int16_t)servos[i].current_deg;
    }
    txHandheldTelem.gripper_pos =
        (int16_t)((servos[5].current_deg / 90.0f) * 1000.0f);
    txHandheldTelem.seq = hhPkt.seq;
    txHandheldTelem.crc =
        calculate_crc16((uint8_t *)&txHandheldTelem,
                        sizeof(EspNowTelemetryPacket) - sizeof(uint16_t));

    if (handheldMac[0] != 0xFF) {
      esp_now_send(handheldMac, (uint8_t *)&txHandheldTelem,
                   sizeof(EspNowTelemetryPacket));
    }

    // (B) Send 20-byte UDP Feedback to ROS 2 PC once a ROS node has contacted us
    if (lastUdpPacketTime > 0) {
      UdpJointFeedbackPacket pcTelem;
      pcTelem.magic[0] = UDP_MAGIC_0;
      pcTelem.magic[1] = UDP_MAGIC_1;
      pcTelem.version = UDP_PROTOCOL_VERSION;
      pcTelem.seq = hhPkt.seq;
      pcTelem.status_flags = 0;
      if (estopTriggered)
        pcTelem.status_flags |= 0x01; // Bit 0: E-Stop / Disable
      if (activeMode != MODE_ROS)
        pcTelem.status_flags |= 0x02; // Bit 1: Handheld Active
      for (int i = 0; i < 5; i++) {
        pcTelem.joint_positions[i] =
            (int16_t)((servos[i].current_deg * M_PI / 180.0f) * 1000.0f);
      }
      pcTelem.battery_mv = psuMv;
      pcTelem.crc = calculate_crc16(
          (uint8_t *)&pcTelem, sizeof(UdpJointFeedbackPacket) - sizeof(uint16_t));

      udpServer.beginPacket(lastPcIp, lastPcPort);
      udpServer.write((uint8_t *)&pcTelem, sizeof(UdpJointFeedbackPacket));
      udpServer.endPacket();
    }
  }

  delay(10); // 100 Hz scheduling tick
}

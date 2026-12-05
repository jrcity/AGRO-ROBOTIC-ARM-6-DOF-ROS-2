/**
 * @file bench_camera_mjpeg.ino
 * @brief Camera Calibration Tool: GOOUUU V1.5 ESP32-S3-CAM HTTP MJPEG Streamer
 * + OTA.
 *
 * Hardware Target: V1.5 GOOUUU ESP32-S3-CAM (ESP32-S3-N16R8: 16MB Flash, 8MB
 * OPI PSRAM) Network Mode: Connects to configured 2.4 GHz hotspot (see secrets.h)
 * required!) Endpoints (check Serial Monitor for assigned IP, or use mDNS):
 *   - Calibration Viewer + Diagnostics: http://robot-arm-s3cam.local/  (or
 * http://<IP>/)
 *   - Live MJPEG Video Stream (Port 81): http://<IP>:81/stream
 *   - Single JPG Snapshot (Port 80):     http://<IP>/jpg
 *
 * Arduino IDE Tools Settings:
 *   - Board: "ESP32S3 Dev Module"
 *   - Flash Size: "16MB (128Mb)"
 *   - Partition Scheme: "16M Flash (3MB APP/9.9MB FATFS)"
 *   - PSRAM: "OPI PSRAM"
 */

#include "esp_camera.h"
#include "esp_http_server.h"
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <WiFi.h>

// ================= Hotspot Credentials (from gitignored secrets.h) =================
#if defined(__has_include) && __has_include("secrets.h")
#  include "secrets.h"
#else
#  define ROBOT_WIFI_SSID "YOUR_HOTSPOT_SSID"
#  define ROBOT_WIFI_PASS "YOUR_HOTSPOT_PASSWORD"
#endif
const char *WIFI_SSID = ROBOT_WIFI_SSID;
const char *WIFI_PASS = ROBOT_WIFI_PASS;

// ================= GOOUUU V1.5 ESP32-S3-CAM Pins =================
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5

#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

static httpd_handle_t web_httpd = NULL; // Port 80: / and /jpg
static httpd_handle_t stream_httpd =
    NULL; // Port 81: /stream (separate port prevents blocking)
volatile bool otaUpdating = false;
esp_err_t camInitErr = ESP_FAIL;
uint16_t camPid = 0;
size_t firstFrameBytes = 0;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t index_handler(httpd_req_t *req) {
  char html[1536];
  String ipStr = WiFi.localIP().toString();
  snprintf(html, sizeof(html),
           "<!DOCTYPE html><html><head><title>GOOUUU S3-CAM Calibration</title>"
           "<style>body{font-family:sans-serif;background:#111;color:#eee;text-"
           "align:center;margin:20px}"
           ".wrap{position:relative;display:inline-block;border:2px solid "
           "#555;min-width:320px;min-height:240px}"
           ".cross-h{position:absolute;top:50%%;left:0;right:0;height:1px;"
           "background:#0f0;pointer-events:none}"
           ".cross-v{position:absolute;left:50%%;top:0;bottom:0;width:1px;"
           "background:#0f0;pointer-events:none}"
           ".err{color:#f55;font-weight:bold}</style></head>"
           "<body><h2>GOOUUU V1.5 ESP32-S3-CAM Calibration</h2>"
           "<p>Camera: <span class='%s'>%s (0x%X)</span> | PID: 0x%04X | "
           "First Frame: %u B | OPI PSRAM: <span class='%s'>%s</span></p>"
           "<div class='wrap'><img src='http://%s:81/stream' "
           "style='max-width:95vw;width:640px'>"
           "<div class='cross-h'></div><div class='cross-v'></div></div>"
           "<p><a href='/jpg' target='_blank' style='color:#4af'>Capture "
           "Single JPG</a> | Stream: <code>http://%s:81/stream</code></p>"
           "</body></html>",
           (camInitErr == ESP_OK) ? "" : "err",
           (camInitErr == ESP_OK) ? "OK" : "FAILED", (unsigned int)camInitErr,
           camPid, (unsigned int)firstFrameBytes,
           psramFound() ? "" : "err",
           psramFound() ? "DETECTED" : "NOT FOUND (Enable OPI PSRAM!)",
           ipStr.c_str(), ipStr.c_str());
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, strlen(html));
}

static esp_err_t jpg_handler(httpd_req_t *req) {
  if (camInitErr != ESP_OK) {
    char msg[96];
    snprintf(msg, sizeof(msg),
             "Camera init failed (0x%X). Check ribbon & OPI PSRAM.",
             (unsigned int)camInitErr);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, msg);
    return ESP_FAIL;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        "esp_camera_fb_get() returned NULL");
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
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
  char part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
    return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (!otaUpdating) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("[CAM] Frame capture failed!");
      res = ESP_FAIL;
      break;
    }

    res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY,
                                strlen(_STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, fb->len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }

    esp_camera_fb_return(fb);
    fb = NULL;

    if (res != ESP_OK)
      break;
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  return res;
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;

  httpd_uri_t index_uri = {.uri = "/",
                           .method = HTTP_GET,
                           .handler = index_handler,
                           .user_ctx = NULL};
  httpd_uri_t jpg_uri = {.uri = "/jpg",
                         .method = HTTP_GET,
                         .handler = jpg_handler,
                         .user_ctx = NULL};

  if (httpd_start(&web_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(web_httpd, &index_uri);
    httpd_register_uri_handler(web_httpd, &jpg_uri);
  }

  httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
  stream_cfg.server_port = 81;
  stream_cfg.ctrl_port = 32769;

  httpd_uri_t stream_uri = {.uri = "/stream",
                            .method = HTTP_GET,
                            .handler = stream_handler,
                            .user_ctx = NULL};
  if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }

  Serial.printf("[HTTP] Viewer: http://%s/  | Stream: http://%s:81/stream\n",
                WiFi.localIP().toString().c_str(),
                WiFi.localIP().toString().c_str());
}

void initCamera() {
  camera_config_t config = {}; // Zero-init all fields (prevents Core 3.x sccb_i2c_port/DMA garbage)
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz =
      10000000; // 10 MHz prevents OV3660 LCD_CAM DMA -> OPI PSRAM FB-OVF on S3
  config.frame_size = FRAMESIZE_UXGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  // Reserve UXGA buffers up front, then drop to QVGA after init.
  // Use CAMERA_GRAB_LATEST with 2 buffers when OPI PSRAM is active.
  if (psramFound()) {
    config.jpeg_quality = 12;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
    Serial.println("[CAM] OPI PSRAM detected -> 10 MHz XCLK, double-buffered GRAB_LATEST.");
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
    Serial.println(
        "[WARN] PSRAM NOT detected! Check Tools -> PSRAM -> OPI PSRAM.");
  }

  camInitErr = esp_camera_init(&config);
  if (camInitErr != ESP_OK) {
    Serial.printf("[ERROR] Camera init failed with error 0x%x\n", camInitErr);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    camPid = s->id.PID;
    Serial.printf("[CAM] Sensor detected! PID: 0x%04X\n", camPid);
    if (camPid == OV3660_PID) {
      s->set_vflip(s, 1);       // OV3660 defaults upside-down on S3-CAM
      s->set_brightness(s, 1);  // Slightly brighter image
      s->set_saturation(s, -2); // Natural color saturation
    }
    // Drop down frame size after init for fast, clean JPEG DMA
    s->set_framesize(s, FRAMESIZE_QVGA);
  }

  // Allow OV3660 PLL & AEC to settle after sensor register changes
  delay(300);

  // Verify initial frame capture
  firstFrameBytes = 0;
  for (int attempt = 0; attempt < 3; attempt++) {
    camera_fb_t *testFb = esp_camera_fb_get();
    if (testFb) {
      firstFrameBytes = testFb->len;
      Serial.printf("[CAM] First frame captured OK (%u bytes)\n", testFb->len);
      esp_camera_fb_return(testFb);
      break;
    }
    delay(150);
  }
  if (firstFrameBytes == 0) {
    Serial.println("[WARN] 10 MHz GRAB_LATEST returned NULL; falling back to single-buffer QVGA...");
    esp_camera_deinit();
    delay(100);
    config.frame_size = FRAMESIZE_QVGA;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    camInitErr = esp_camera_init(&config);
    if (camInitErr == ESP_OK) {
      sensor_t *s2 = esp_camera_sensor_get();
      if (s2 && s2->id.PID == OV3660_PID) {
        s2->set_vflip(s2, 1);
        s2->set_brightness(s2, 1);
        s2->set_saturation(s2, -2);
      }
      delay(300);
      camera_fb_t *testFb = esp_camera_fb_get();
      if (testFb) {
        firstFrameBytes = testFb->len;
        Serial.printf("[CAM] Single-buffer fallback OK (%u bytes)\n", testFb->len);
        esp_camera_fb_return(testFb);
      } else {
        Serial.println("[WARN] Fallback frame probe returned NULL; check OV3660 ribbon ZIF pins.");
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("=================================================");
  Serial.println("  CAMERA CALIBRATION: GOOUUU V1.5 (Hotspot STA)  ");
  Serial.println("=================================================");

  initCamera();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WIFI] Connecting to hotspot '%s'", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0 < 20000)) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] Connected! Open browser to: http://");
    Serial.println(WiFi.localIP());
    Serial.println("       Or mDNS: http://robot-arm-s3cam.local/");
  } else {
    Serial.println(
        "[ERROR] Failed to connect to hotspot. Ensure 2.4 GHz band & secrets.h!");
  }

  MDNS.begin("robot-arm-s3cam");
  ArduinoOTA.setHostname("robot-arm-s3cam");
  ArduinoOTA.onStart([]() {
    otaUpdating = true;
    Serial.println("[OTA] Start...");
  });
  ArduinoOTA.onEnd([]() { Serial.println("[OTA] Complete!"); });
  ArduinoOTA.begin();

  startCameraServer();
}

void loop() {
  ArduinoOTA.handle();
  static uint32_t lastHeartbeat = 0;
  if (millis() - lastHeartbeat >= 3000) {
    lastHeartbeat = millis();
    Serial.printf("[STATUS] WiFi:%s IP:%s CamErr:0x%X Heap:%u PSRAM:%u\n",
                  (WiFi.status() == WL_CONNECTED) ? "OK" : "DOWN",
                  WiFi.localIP().toString().c_str(), (unsigned int)camInitErr,
                  ESP.getFreeHeap(), ESP.getFreePsram());
  }
  delay(20);
}

#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cstring>

namespace CameraSettings {
enum class Board {
  Unconfirmed,
  AiThinkerClassic,
};

// Verify the exact PCB and ribbon sensor before selecting AiThinkerClassic.
#ifndef AURORA_CAMERA_AI_THINKER
#define AURORA_CAMERA_AI_THINKER 0
#endif
static_assert(AURORA_CAMERA_AI_THINKER == 0 || AURORA_CAMERA_AI_THINKER == 1,
              "AURORA_CAMERA_AI_THINKER must be 0 or 1.");
constexpr Board board = AURORA_CAMERA_AI_THINKER ? Board::AiThinkerClassic : Board::Unconfirmed;
// Start with one camera-driver buffer. Test the optional second buffer only with PSRAM.
#ifndef AURORA_CAMERA_DUAL_BUFFER
#define AURORA_CAMERA_DUAL_BUFFER 0
#endif
static_assert(AURORA_CAMERA_DUAL_BUFFER == 0 || AURORA_CAMERA_DUAL_BUFFER == 1,
              "AURORA_CAMERA_DUAL_BUFFER must be 0 or 1.");
constexpr bool mirrorHorizontally = false;
constexpr bool flipVertically = false;

// These match the Aurora X rover SoftAP. Change the password in all three sketches before use.
constexpr char ssid[] = "Aurora-Rover";
constexpr char password[] = "AuroraX-CHANGE-ME";
constexpr uint8_t roverHost = 1;
constexpr uint8_t cameraHost = 30;
}

#if !defined(CONFIG_IDF_TARGET_ESP32)
static_assert(CameraSettings::board != CameraSettings::Board::AiThinkerClassic,
              "Select a classic ESP32 camera target for AiThinkerClassic.");
#endif

namespace {
constexpr uint32_t kStartupRetryMs = 3000;
constexpr uint32_t kWifiRetryMs = 2000;
constexpr uint32_t kHttpRetryMs = 1000;
constexpr uint32_t kFirstFrameWaitMs = 100;
constexpr int64_t kMaxFrameAgeUs = 300000;
constexpr uint32_t kMinCaptureIntervalMs = 120;
constexpr size_t kMinJpegBytes = 128;
constexpr size_t kMaxJpegBytes = 64 * 1024;
constexpr size_t kDramJpegBytes = 24 * 1024;
constexpr uint16_t kHttpPort = 80;

httpd_handle_t http = nullptr;
bool cameraReady = false;
bool stationConfigured = false;
uint32_t startupRetryAt = 0;
uint32_t wifiRetryAt = 0;
uint32_t httpRetryAt = 0;
uint32_t lastCaptureRequest = 0;
bool captureRequested = false;
bool stationWasConnected = false;

TaskHandle_t captureTask = nullptr;
SemaphoreHandle_t jpegMutex = nullptr;
uint8_t *jpegCache = nullptr;
size_t jpegCapacity = 0;
size_t jpegBytes = 0;
int64_t jpegCapturedUs = 0;
uint32_t jpegSequence = 0;

bool due(uint32_t now, uint32_t deadline) {
  return static_cast<int32_t>(now - deadline) >= 0;
}

bool startCamera() {
  using namespace CameraSettings;
  camera_config_t cfg{};
  // Espressif's Arduino camera_pins.h AI-Thinker profile.
  cfg.pin_pwdn = 32;
  cfg.pin_reset = -1;
  cfg.pin_xclk = 0;
  cfg.pin_sccb_sda = 26;
  cfg.pin_sccb_scl = 27;
  cfg.pin_d0 = 5;
  cfg.pin_d1 = 18;
  cfg.pin_d2 = 19;
  cfg.pin_d3 = 21;
  cfg.pin_d4 = 36;
  cfg.pin_d5 = 39;
  cfg.pin_d6 = 34;
  cfg.pin_d7 = 35;
  cfg.pin_vsync = 25;
  cfg.pin_href = 23;
  cfg.pin_pclk = 22;
  cfg.ledc_timer = LEDC_TIMER_0;
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = FRAMESIZE_QVGA;
  const bool psram = psramFound();
  const bool dualBuffer = psram && AURORA_CAMERA_DUAL_BUFFER;
  cfg.jpeg_quality = psram ? 18 : 22;
  cfg.fb_count = dualBuffer ? 2 : 1;
  cfg.fb_location = psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  cfg.grab_mode = dualBuffer ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

  const esp_err_t result = esp_camera_init(&cfg);
  if (result != ESP_OK) {
    Serial.printf("Camera init failed: %s\n", esp_err_to_name(result));
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor == nullptr) {
    esp_camera_deinit();
    Serial.println("Camera sensor did not respond.");
    return false;
  }
  sensor->set_hmirror(sensor, mirrorHorizontally);
  sensor->set_vflip(sensor, flipVertically);
  Serial.printf("Camera sensor 0x%02x ready, PSRAM %s, frame buffers %u\n",
                sensor->id.PID, psram ? "ready" : "unavailable",
                static_cast<unsigned>(cfg.fb_count));
  return true;
}

esp_err_t finishResponse(httpd_req_t *req, esp_err_t result) {
  // Each request stands alone so slow or abandoned clients release their slot.
  const int socket = httpd_req_to_sockfd(req);
  if (result == ESP_OK && socket >= 0) {
    httpd_sess_trigger_close(req->handle, socket);
  }
  return result;
}

esp_err_t sendText(httpd_req_t *req, const char *status, const char *message) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Connection", "close");
  return finishResponse(req, httpd_resp_sendstr(req, message));
}

bool fresh(int64_t ageUs) {
  return ageUs >= 0 && ageUs <= kMaxFrameAgeUs;
}

bool validFrame(const camera_fb_t &frame) {
  return frame.buf != nullptr && frame.format == PIXFORMAT_JPEG &&
         frame.width == 320 && frame.height == 240 &&
         frame.len >= kMinJpegBytes && frame.len <= jpegCapacity &&
         frame.buf[0] == 0xFF && frame.buf[1] == 0xD8 &&
         frame.buf[frame.len - 2] == 0xFF && frame.buf[frame.len - 1] == 0xD9;
}

void captureWorker(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    for (uint8_t attempt = 0; attempt < 2; ++attempt) {
      // The driver can wait for seconds if the sensor stalls. Only this task waits.
      camera_fb_t *frame = esp_camera_fb_get();
      if (frame == nullptr) break;
      const int64_t capturedUs = static_cast<int64_t>(frame->timestamp.tv_sec) * 1000000 +
                                 frame->timestamp.tv_usec;
      const bool usable = capturedUs > 0 && fresh(esp_timer_get_time() - capturedUs) &&
                          validFrame(*frame);
      if (usable && xSemaphoreTake(jpegMutex, 0) == pdTRUE) {
        std::memcpy(jpegCache, frame->buf, frame->len);
        jpegBytes = frame->len;
        jpegCapturedUs = capturedUs;
        ++jpegSequence;
        xSemaphoreGive(jpegMutex);
      }
      esp_camera_fb_return(frame);
      // A one-buffer driver may have queued an old frame while the viewer was idle.
      // Returning it lets the next grab use a full fresh exposure.
      if (usable) break;
    }
  }
}

bool startCaptureWorker() {
  const bool psram = psramFound();
  jpegCapacity = psram ? kMaxJpegBytes : kDramJpegBytes;
  jpegCache = static_cast<uint8_t *>(heap_caps_malloc(
      jpegCapacity, MALLOC_CAP_8BIT | (psram ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL)));
  if (jpegCache == nullptr) return false;
  jpegMutex = xSemaphoreCreateMutex();
  if (jpegMutex != nullptr &&
      xTaskCreate(captureWorker, "AX_CAMERA", 4096, nullptr, 1, &captureTask) == pdPASS) {
    return true;
  }
  if (jpegMutex != nullptr) vSemaphoreDelete(jpegMutex);
  heap_caps_free(jpegCache);
  jpegMutex = nullptr;
  jpegCache = nullptr;
  captureTask = nullptr;
  return false;
}

bool sendCachedFrame(httpd_req_t *req, esp_err_t &result) {
  if (xSemaphoreTake(jpegMutex, 0) != pdTRUE) return false;
  const int64_t ageUs = esp_timer_get_time() - jpegCapturedUs;
  if (jpegBytes == 0 || !fresh(ageUs)) {
    xSemaphoreGive(jpegMutex);
    return false;
  }
  char ageHeader[12];
  char sequenceHeader[12];
  snprintf(ageHeader, sizeof(ageHeader), "%lu", static_cast<unsigned long>(ageUs / 1000));
  snprintf(sequenceHeader, sizeof(sequenceHeader), "%lu", static_cast<unsigned long>(jpegSequence));
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Connection", "close");
  httpd_resp_set_hdr(req, "X-Aurora-Frame-Age-Ms", ageHeader);
  httpd_resp_set_hdr(req, "X-Aurora-Frame-Sequence", sequenceHeader);
  result = httpd_resp_send(req, reinterpret_cast<const char *>(jpegCache), jpegBytes);
  xSemaphoreGive(jpegMutex);
  return true;
}

esp_err_t capture(httpd_req_t *req) {
  if (req->content_len != 0) {
    return sendText(req, "400 Bad Request", "GET /capture does not accept a body.\n");
  }

  const uint32_t now = millis();
  if (captureRequested && now - lastCaptureRequest < kMinCaptureIntervalMs) {
    return sendText(req, "429 Too Many Requests", "Wait before the next frame.\n");
  }
  captureRequested = true;
  lastCaptureRequest = now;
  esp_err_t result;
  if (sendCachedFrame(req, result)) {
    // Prepare the next snapshot without keeping a camera DMA buffer leased to HTTP.
    xTaskNotifyGive(captureTask);
    return finishResponse(req, result);
  }

  xTaskNotifyGive(captureTask);
  do {
    vTaskDelay(pdMS_TO_TICKS(10));
    if (sendCachedFrame(req, result)) return finishResponse(req, result);
  } while (millis() - now < kFirstFrameWaitMs);
  return sendText(req, "503 Service Unavailable", "Waiting for a fresh JPEG frame.\n");
}

esp_err_t health(httpd_req_t *req) {
  return sendText(req, "200 OK", "Aurora X camera ready\n");
}

bool startHttp() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = kHttpPort;
  cfg.max_uri_handlers = 2;
  cfg.max_open_sockets = 3;
  cfg.recv_wait_timeout = 1;
  cfg.send_wait_timeout = 1;
  cfg.lru_purge_enable = true;
  if (httpd_start(&http, &cfg) != ESP_OK) {
    http = nullptr;
    return false;
  }

  httpd_uri_t captureUri{};
  captureUri.uri = "/capture";
  captureUri.method = HTTP_GET;
  captureUri.handler = capture;
  httpd_uri_t healthUri{};
  healthUri.uri = "/health";
  healthUri.method = HTTP_GET;
  healthUri.handler = health;

  if (httpd_register_uri_handler(http, &captureUri) != ESP_OK ||
      httpd_register_uri_handler(http, &healthUri) != ESP_OK) {
    httpd_stop(http);
    http = nullptr;
    return false;
  }
  Serial.print("Camera endpoint: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/capture");
  return true;
}

bool configureStation() {
  using namespace CameraSettings;
  WiFi.persistent(false);
  if (!WiFi.mode(WIFI_STA)) {
    return false;
  }
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  if (!WiFi.config(IPAddress(192, 168, 4, cameraHost), IPAddress(192, 168, 4, roverHost),
                   IPAddress(255, 255, 255, 0))) {
    Serial.println("Static camera IP setup failed.");
    return false;
  }
  WiFi.begin(ssid, password);
  return true;
}
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  const uint32_t now = millis();
  if (CameraSettings::board == CameraSettings::Board::Unconfirmed) {
    if (due(now, startupRetryAt)) {
      startupRetryAt = now + kStartupRetryMs;
      Serial.println("Camera disabled. Set AURORA_CAMERA_AI_THINKER to 1 after verifying the board.");
    }
  } else if (!stationConfigured) {
    if (due(now, startupRetryAt)) {
      startupRetryAt = now + kStartupRetryMs;
      if (!cameraReady) cameraReady = startCamera();
      if (cameraReady && captureTask == nullptr && !startCaptureWorker()) {
        Serial.println("Capture cache or task unavailable. Retrying.");
      }
      if (captureTask != nullptr) {
        stationConfigured = configureStation();
        wifiRetryAt = now + kWifiRetryMs;
      }
    }
  } else if (WiFi.status() != WL_CONNECTED) {
    stationWasConnected = false;
    if (http != nullptr && httpd_stop(http) == ESP_OK) http = nullptr;
    if (due(now, wifiRetryAt)) {
      wifiRetryAt = now + kWifiRetryMs;
      WiFi.reconnect();
    }
  } else {
    if (!stationWasConnected) {
      stationWasConnected = true;
      httpRetryAt = now;
    }
    if (http == nullptr && due(now, httpRetryAt)) {
      httpRetryAt = now + kHttpRetryMs;
      if (!startHttp()) Serial.println("Camera HTTP server could not start. Retrying.");
    }
  }
  delay(20);
}

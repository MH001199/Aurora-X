#pragma once

#include "ControllerExtension.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#if AURORA_BIG_SCREEN == 1
#include <Adafruit_ST7796S.h>
#elif AURORA_BIG_SCREEN == 2
#include <Adafruit_ILI9341.h>
#elif AURORA_BIG_SCREEN != 0
#error "AURORA_BIG_SCREEN must be 0, 1 (SPI ST7796S), or 2 (SPI ILI9341)."
#endif

#ifndef AURORA_CAMERA_CLIENT
#define AURORA_CAMERA_CLIENT 1
#endif
#if AURORA_BIG_SCREEN && AURORA_CAMERA_CLIENT
#include <HTTPClient.h>
#include <JPEGDEC.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <atomic>
#endif

namespace ax24ctrl {

#if AURORA_BIG_SCREEN && AURORA_CAMERA_CLIENT
class CameraFrames {
 public:
  static constexpr size_t limit = 65536;

  void begin() {
    lock_ = xSemaphoreCreateMutex();
    shown_ = static_cast<uint8_t *>(heap_caps_malloc(limit, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    incoming_ = static_cast<uint8_t *>(heap_caps_malloc(limit, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (lock_ && shown_ && incoming_ &&
        xTaskCreate(run, "AX_CAPTURE", 6144, this, 1, nullptr) == pdPASS) return;
    if (lock_) vSemaphoreDelete(lock_);
    free(shown_);
    free(incoming_);
    lock_ = nullptr;
    shown_ = incoming_ = nullptr;
  }
  void demand(bool enabled) { enabled_.store(enabled, std::memory_order_relaxed); }

  bool take(uint32_t previous, uint8_t *&bytes, size_t &size, uint32_t &sequence, uint32_t &capturedAt) {
    if (!lock_ || xSemaphoreTake(lock_, 0) != pdTRUE) return false;
    if (sequence_ == previous || size_ == 0 || millis() - at_ > 1500) {
      release();
      return false;
    }
    bytes = shown_;
    size = size_;
    sequence = sequence_;
    capturedAt = at_;
    return true;
  }
  void release() { xSemaphoreGive(lock_); }

 private:
  static void run(void *data) { static_cast<CameraFrames *>(data)->worker(); }
  [[noreturn]] void worker() {
    for (;;) {
      bool active = enabled_.load(std::memory_order_relaxed);
      if (active && WiFi.status() == WL_CONNECTED) {
        uint32_t capturedAt = 0;
        size_t size = request(capturedAt);
        if (size && xSemaphoreTake(lock_, 0) == pdTRUE) {
          uint8_t *old = shown_;
          shown_ = incoming_;
          incoming_ = old;
          size_ = size;
          at_ = capturedAt;
          ++sequence_;
          release();
        }
      }
      vTaskDelay(pdMS_TO_TICKS(active ? 200 : 500));
    }
  }
  static bool readCounter(const String &header, uint32_t &value) {
    if (header.isEmpty()) return false;
    value = 0;
    for (unsigned i = 0; i < header.length(); ++i) {
      char digit = header.charAt(i);
      if (digit < '0' || digit > '9') return false;
      uint32_t next = static_cast<uint32_t>(digit - '0');
      if (value > (UINT32_MAX - next) / 10u) return false;
      value = value * 10u + next;
    }
    return true;
  }

  size_t request(uint32_t &capturedAt) {
    WiFiClient socket;
    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(400);
    http.setTimeout(400);
    if (!http.begin(socket, "http://192.168.4.30/capture")) return 0;
    static const char *keys[] = {"Content-Type", "X-Aurora-Frame-Sequence", "X-Aurora-Frame-Age-Ms"};
    http.collectHeaders(keys, sizeof(keys) / sizeof(keys[0]));
    uint32_t requestedAt = millis();
    int status = http.GET();
    int length = http.getSize();
    if (status != 200 || length < 4 || length > static_cast<int>(limit) ||
        !http.header("Content-Type").startsWith("image/jpeg")) {
      http.end();
      return 0;
    }
    const String ageHeader = http.header("X-Aurora-Frame-Age-Ms");
    const String sequenceHeader = http.header("X-Aurora-Frame-Sequence");
    uint32_t serverAge = 0, serverSequence = 0;
    const bool hasSequence = readCounter(sequenceHeader, serverSequence);
    if ((!ageHeader.isEmpty() && !readCounter(ageHeader, serverAge)) || serverAge > 1000 ||
        (!sequenceHeader.isEmpty() && !hasSequence) ||
        (hasSequence && producerSeen_ && serverSequence == producerSequence_ &&
         requestedAt - producerAt_ < 1500)) {
      http.end();
      return 0;
    }
    auto *stream = http.getStreamPtr();
    int got = 0;
    uint32_t start = millis();
    while (stream && got < length && millis() - start < 900 &&
           enabled_.load(std::memory_order_relaxed)) {
      int available = stream->available();
      if (available <= 0) {
        if (!stream->connected()) break;
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
      }
      int size = stream->read(incoming_ + got, min(length - got, available));
      if (size > 0) got += size;
    }
    http.end();
    if (got != length || incoming_[0] != 0xFF || incoming_[1] != 0xD8 ||
        incoming_[length - 2] != 0xFF || incoming_[length - 1] != 0xD9) return 0;
    if (millis() - requestedAt + serverAge >= 1500) return 0;
    capturedAt = requestedAt - serverAge;
    producerSeen_ = hasSequence;
    producerSequence_ = serverSequence;
    producerAt_ = requestedAt;
    return static_cast<size_t>(got);
  }
  std::atomic<bool> enabled_{false};
  SemaphoreHandle_t lock_ = nullptr;
  uint8_t *shown_ = nullptr, *incoming_ = nullptr;
  size_t size_ = 0;
  uint32_t sequence_ = 0, at_ = 0;
  bool producerSeen_ = false;
  uint32_t producerSequence_ = 0, producerAt_ = 0;
};
#endif

class ExtraDisplays {
 public:
  void deselect() {
#if AURORA_ENV_SCREEN
    digitalWrite(EnvCs, HIGH);
    pinMode(EnvCs, OUTPUT);
#endif
#if AURORA_BIG_SCREEN
    digitalWrite(BigCs, HIGH);
    pinMode(BigCs, OUTPUT);
#endif
  }

  void begin(uint32_t spiSpeed) {
    (void)spiSpeed;
#if AURORA_ENV_SCREEN
    env_.init(240, 280, SPI_MODE0);
    env_.setSPISpeed(spiSpeed);
    env_.setRotation(0);
    env_.invertDisplay(true);
    drawEnvironmentShell();
#endif
#if AURORA_BIG_SCREEN == 1
    big_.init();
    big_.setSPISpeed(spiSpeed);
#elif AURORA_BIG_SCREEN == 2
    big_.begin(spiSpeed);
#endif
#if AURORA_BIG_SCREEN

    big_.setRotation(1);
    big_.fillScreen(background);
#if AURORA_CAMERA_CLIENT
    frames_.begin();
#endif
#endif
  }

  // All display transfers run on the same SPI/UI task as the two original screens.
  void step(uint32_t now, const Snapshot &data) {
    (void)now;
    (void)data;
#if AURORA_ENV_SCREEN
    if (now - envAt_ >= 1000) {
      envAt_ = now;
      drawEnvironment(now, data);
      return;
    }
#endif
#if AURORA_BIG_SCREEN
    if (thermal_ != data.thermalView) {
      thermal_ = data.thermalView;
      initialized_ = false;
    }
    if (!initialized_) {
      big_.fillScreen(background);
      drawViewShell();
      statusAt_ = now - 500;
      imageAt_ = now - 200;
      lastJpegAt_ = now - 1500;
      thermalPainted_ = false;
      thermalUnavailable_ = false;
      videoState_ = 0;
      videoAge_ = UINT32_MAX - 1;
      initialized_ = true;
#if AURORA_CAMERA_CLIENT
      frames_.demand(!thermal_);
#endif
    }
    if (now - statusAt_ >= 500) {
      statusAt_ = now;
      drawCoordinates(now, data);
    }
    if (now - imageAt_ >= 200) {
      imageAt_ = now;
      if (thermal_) drawThermal(now, data);
      else drawVideo(now);
    }
#endif
  }

 private:
  static constexpr uint16_t background = 0x0842, panel = 0x1083, gray = 0x8C71;
  static constexpr uint16_t white = 0xEF7D, cyan = 0x05DF, amber = 0xFD00;
  static constexpr uint16_t green = 0x6F8D, red = 0xF9A9;

  static void line(Adafruit_GFX &tft, int x, int y, const char *label,
                   uint16_t color = white, int size = 1) {
    tft.setCursor(x, y);
    tft.setTextWrap(false);
    tft.setTextColor(color);
    tft.setTextSize(size);
    tft.print(label);
  }

#if AURORA_ENV_SCREEN
  struct Metric {
    char last[24]{};
    uint16_t color = 0;
  };

  void drawEnvironmentShell() {
    env_.fillScreen(background);
    env_.fillRect(0, 0, env_.width(), 27, panel);
    line(env_, 11, 6, "ENVIRONMENT", cyan, 2);
    env_.fillRect(12, 34, 104, 51, panel);
    env_.fillRect(124, 34, 104, 51, panel);
    env_.fillRect(12, 91, 216, 40, panel);
    line(env_, 18, 41, "Temperature", gray);
    line(env_, 130, 41, "Humidity", gray);
    line(env_, 18, 99, "Pressure", gray);
    line(env_, 12, 141, "BME688 gas resistance", gray);
  }

  void metric(unsigned index, int x, int y, int width, const char *value,
              uint16_t color, uint8_t size) {
    auto &cache = metrics_[index];
    if (cache.color == color && strcmp(cache.last, value) == 0) return;
    env_.fillRect(x, y - 1, width, size * 8 + 1, panel);
    line(env_, x, y, value, color, size);
    snprintf(cache.last, sizeof(cache.last), "%s", value);
    cache.color = color;
  }

  struct GasTrend {
    static constexpr int capacity = 26;
    static constexpr uint32_t warmupMs = 120000, learnMs = 30000, maxGapMs = 5000;
    float filtered = 0, baseline = 0, sum = 0, history[capacity]{};
    uint32_t startedAt = 0, lastValidAt = 0, learnAt = 0;
    int samples = 0, learned = 0, next = 0;
    bool valid = false;

    void add(uint32_t now, uint32_t ohms) {
      if (valid && now - lastValidAt > maxGapMs) *this = GasTrend{};
      if (!ohms) return;
      if (!valid) {
        startedAt = now;
        filtered = float(ohms);
        valid = true;
      } else {
        filtered += 0.45f * (float(ohms) - filtered);
      }
      lastValidAt = now;
      history[next] = filtered;
      next = (next + 1) % capacity;
      samples = min(samples + 1, capacity);
      if (baseline > 0 || now - startedAt < warmupMs) return;
      if (!learned) learnAt = now;
      sum += filtered;
      ++learned;
      if (now - learnAt >= learnMs && learned >= 15) baseline = sum / learned;
    }

    float change(float ohms) const { return (ohms / baseline - 1.0f) * 100.0f; }

    float historyChange(int index) const {
      return change(history[(next + capacity - samples + index) % capacity]);
    }
  };

  void drawFace(int expression, uint16_t color, const char *label) {
    constexpr int x = 192, y = 167;
    env_.fillCircle(x, y, 15, color);
    env_.drawCircle(x, y, 15, white);
    env_.fillCircle(x - 7, y - 5, 2, background);
    env_.fillCircle(x + 7, y - 5, 2, background);
    for (int dx = -8; dx <= 8; ++dx) {
      const int curve = expression * (64 - dx * dx) / 16;
      env_.drawFastVLine(x + dx, y + 8 + curve, 2, background);
    }
    line(env_, x - int(strlen(label)) * 3, 184, label, color);
  }

  void drawGasGraph() {
    constexpr int x = 48, y = 216, w = 180, h = 51;
    float limit = 10.0f;
    for (int i = 0; i < gas_.samples; ++i) limit = max(limit, fabsf(gas_.historyChange(i)));
    limit = min(ceilf(limit / 10.0f) * 10.0f, 999.0f);
    char tick[17];
    snprintf(tick, sizeof(tick), "+%.0f%%", limit);
    line(env_, 12, y, tick, gray);
    line(env_, 12, y + h / 2 - 3, "0%", gray);
    snprintf(tick, sizeof(tick), "-%.0f%%", limit);
    line(env_, 12, y + h - 8, tick, gray);
    env_.drawRect(x, y, w, h, panel);
    for (int column = 1; column < w - 1; column += 5)
      env_.drawFastHLine(x + column, y + h / 2, 2, gray);
    for (int i = 1; i < gas_.samples; ++i) {
      const int px = x + 1 + (GasTrend::capacity - gas_.samples + i) * (w - 3) / (GasTrend::capacity - 1);
      const int previousX = x + 1 + (GasTrend::capacity - gas_.samples + i - 1) * (w - 3) / (GasTrend::capacity - 1);
      const int py = y + h / 2 - lroundf(constrain(gas_.historyChange(i) / limit, -1.0f, 1.0f) * (h / 2 - 2));
      const int previousY = y + h / 2 - lroundf(constrain(gas_.historyChange(i - 1) / limit, -1.0f, 1.0f) * (h / 2 - 2));
      env_.drawLine(previousX, previousY, px, py, cyan);
    }
  }

  void drawEnvironment(uint32_t now, const Snapshot &s) {
    const auto &t = s.telemetry;
    const bool fresh = s.received && now - s.receivedAt <= 500 && (t.status & ax24::Environment);
    const bool pressure = s.diagnosticsReceived && now - s.diagnosticsAt <= 1500 &&
                          (s.diagnostics.status & ax25::Pressure);
    gas_.add(now, fresh ? t.gasOhm : 0);
    char text[36];
    metric(0, 184, 9, 53, fresh ? "LIVE" : "NO DATA", fresh ? green : amber, 1);
    if (fresh) snprintf(text, sizeof(text), "%.1f C", t.tempC100 / 100.0f);
    metric(1, 18, 59, 94, fresh ? text : "--", fresh ? white : gray, 2);
    if (fresh) snprintf(text, sizeof(text), "%.1f %%", t.humidity100 / 100.0f);
    metric(2, 130, 59, 94, fresh ? text : "--", fresh ? white : gray, 2);
    if (pressure) snprintf(text, sizeof(text), "%.1f hPa", s.diagnostics.pressurePa / 100.0f);
    metric(3, 94, 104, 130, pressure ? text : "--", pressure ? white : gray, 2);

    if (!fresh) {
      if (!gasUnavailable_) {
        env_.fillRect(0, 152, env_.width(), env_.height() - 152, background);
        line(env_, 12, 162, "Waiting for fresh BME688 data", amber);
      }
      gasUnavailable_ = true;
      return;
    }
    gasUnavailable_ = false;
    env_.fillRect(0, 152, env_.width(), env_.height() - 152, background);
    if (!t.gasOhm) {
      line(env_, 12, 162, "Awaiting gas data", amber);
      drawFace(0, gray, "NO DATA");
      return;
    }
    snprintf(text, sizeof(text), "%.1f", gas_.filtered / 1000.0f);
    line(env_, 12, 157, text, white, 2);
    line(env_, 12, 179, "kOhm  |  filtered", gray);
    if (gas_.baseline <= 0) {
      const uint32_t age = now - gas_.startedAt;
      drawFace(0, gray, age < GasTrend::warmupMs ? "WARMING" : "LEARNING");
      if (age < GasTrend::warmupMs) {
        snprintf(text, sizeof(text), "Sensor warm-up  %lu / 120 s", (unsigned long)(age / 1000));
      } else {
        snprintf(text, sizeof(text), "Reference sample  %lu / 30 s",
                 (unsigned long)min((now - gas_.learnAt) / 1000, uint32_t(30)));
      }
      line(env_, 12, 209, text, gray);
      line(env_, 12, 226, "Keep the rover in stable air", gray);
      return;
    }
    snprintf(text, sizeof(text), "Baseline %.1f kOhm", gas_.baseline / 1000.0f);
    line(env_, 12, 194, text, gray);
    const float change = gas_.change(gas_.filtered);
    if (change >= -12.5f && change <= 12.5f) drawFace(1, green, "NEAR BASE");
    else if (change > 12.5f) drawFace(0, cyan, "GAS RISE");
    else if (change > -30.0f) drawFace(0, amber, "GAS DROP");
    else drawFace(-1, red, "LARGE DROP");
    line(env_, 12, 205, "Relative gas change", gray);
    if (change > 999.0f) snprintf(text, sizeof(text), ">999%%");
    else snprintf(text, sizeof(text), "%+.0f%%", change);
    line(env_, 177, 205, text, cyan);
    drawGasGraph();
  }
  Adafruit_ST7789 env_{&SPI, EnvCs, ExtraDc, -1};
  GasTrend gas_;
  Metric metrics_[4];
  uint32_t envAt_ = 0;
  bool gasUnavailable_ = false;
#endif

#if AURORA_BIG_SCREEN
  int imageWidth() const { return big_.width() >= 450 ? 320 : big_.width() - 86; }
  int imageHeight() const { return big_.height() - 36; }

  void drawViewShell() {
    const int x = imageWidth();
    big_.fillRect(x, 0, big_.width() - x, big_.height(), panel);
    big_.drawFastVLine(x, 0, big_.height(), gray);
    line(big_, x + 7, 10, thermal_ ? "THERMAL" : "CAMERA", cyan, big_.width() - x >= 100 ? 2 : 1);
    line(big_, x + 7, 36, "GPS POSITION", white);
    line(big_, x + 7, 76, "LATITUDE", gray);
    line(big_, x + 7, 116, "LONGITUDE", gray);
    big_.drawFastHLine(x + 7, 151, big_.width() - x - 14, gray);
    for (auto &cache : viewFields_) cache[0] = 0;
    thermalFooter_[0] = 0;
  }

  void viewField(unsigned index, int y, const char *text, uint16_t color = white) {
    auto &cache = viewFields_[index];
    if (strcmp(cache, text) == 0) return;
    int x = imageWidth() + 7;
    big_.fillRect(x, y - 1, big_.width() - x - 2, 9, panel);
    line(big_, x, y, text, color);
    snprintf(cache, sizeof(cache), "%s", text);
  }

  void drawCoordinates(uint32_t now, const Snapshot &s) {
    const auto &t = s.telemetry;
    const auto &d = s.diagnostics;
    bool fresh = s.received && now - s.receivedAt <= 500;
    bool hasPosition = (t.status & ax24::Gps) && t.latE7 >= -900000000 &&
                       t.latE7 <= 900000000 && t.lonE7 >= -1800000000 && t.lonE7 <= 1800000000;
    uint32_t age = fresh ? t.gpsAgeMs + (now - s.receivedAt) : UINT32_MAX;
    bool valid = fresh && hasPosition && age <= 3000;
    bool diagFix = valid && s.diagnosticsReceived && now - s.diagnosticsAt <= 1500 &&
                   (d.status & ax25::GpsFix) && d.gpsAgeMs + (now - s.diagnosticsAt) <= 3000;
    viewField(0, 52, valid ? "VALID FIX" : fresh ? "NO FRESH FIX" : "DATA OFFLINE",
              valid ? green : amber);
    char text[24];
    if (valid) snprintf(text, sizeof(text), "%+.5f", t.latE7 / 10000000.0);
    viewField(1, 89, valid ? text : "--");
    if (valid) snprintf(text, sizeof(text), "%+.5f", t.lonE7 / 10000000.0);
    viewField(2, 129, valid ? text : "--");
    if (valid) snprintf(text, sizeof(text), "AGE %.1fs", age / 1000.0f);
    viewField(3, 161, valid ? text : "AGE --", gray);
    if (diagFix) snprintf(text, sizeof(text), "SATS %u", unsigned(d.gpsSatellites));
    viewField(4, 176, diagFix ? text : "SATS --", gray);
    bool hdop = diagFix && (d.status & ax25::GpsHdop);
    if (hdop) snprintf(text, sizeof(text), "HDOP %.2f", d.gpsHdop100 / 100.0f);
    viewField(5, 191, hdop ? text : "HDOP --", gray);
    bool altitude = diagFix && (d.status & ax25::GpsAltitude);
    if (altitude) snprintf(text, sizeof(text), "ALT %.1fm", d.gpsAltitudeCm / 100.0f);
    viewField(6, 206, altitude ? text : "ALT --", gray);
    bool speed = diagFix && (d.status & ax25::GpsSpeed);
    if (speed) snprintf(text, sizeof(text), "GPS %.1fm/s", d.gpsSpeedCms / 100.0f);
    viewField(7, 221, speed ? text : "GPS -- m/s", gray);
    if (big_.height() >= 260) {
      bool course = diagFix && (d.status & ax25::GpsCourse);
      if (course) snprintf(text, sizeof(text), "COURSE %.0f deg", d.gpsCourseCd / 100.0f);
      viewField(8, 236, course ? text : "COURSE --", gray);
    }
  }

  static uint16_t heatColor(float value, float lower, float upper) {
    float color = 4.0f * constrain((value - lower) / (upper - lower), 0.0f, 1.0f);
    int r = lroundf(255 * constrain(color - 2, 0.0f, 1.0f));
    int g = lroundf(255 * constrain(min(color, 4.0f - color), 0.0f, 1.0f));
    int b = lroundf(255 * constrain(2.0f - color, 0.0f, 1.0f));
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
  }
  void drawThermal(uint32_t now, const Snapshot &s) {
    int width = imageWidth();
    const auto &t = s.telemetry;
    if (!s.received || now - s.receivedAt > 500 || !(t.status & ax24::Thermal)) {
      if (!thermalUnavailable_) {
        big_.fillRect(0, 0, width, big_.height(), background);
        line(big_, 8, 12, "Waiting for thermal data", amber);
      }
      thermalUnavailable_ = true;
      thermalPainted_ = false;
      return;
    }
    if (thermalUnavailable_) {
      big_.fillRect(0, 0, width, big_.height(), background);
      thermalFooter_[0] = 0;
      thermalUnavailable_ = false;
    }
    int square = min(width - 12, imageHeight() - 8) / 8;
    int startX = (width - 8 * square) / 2;
    int startY = (imageHeight() - 8 * square) / 2;
    float minimum = t.thermalC100[0] / 100.0f, maximum = minimum;
    for (int i = 1; i < 64; ++i) {
      float value = t.thermalC100[i] / 100.0f;
      minimum = min(minimum, value);
      maximum = max(maximum, value);
    }
    float scaleEnd = max(maximum, minimum + 5.0f);
    for (int row = 0; row < 8; ++row) {
      for (int col = 0; col < 8; ++col) {
        const int index = row * 8 + col;
        const uint16_t color = heatColor(t.thermalC100[index] / 100.0f, minimum, scaleEnd);
        if (!thermalPainted_ || thermalCells_[index] != color) {
          big_.fillRect(startX + col * square, startY + row * square, square - 1, square - 1, color);
          thermalCells_[index] = color;
        }
      }
    }
    thermalPainted_ = true;
    char text[40];
    snprintf(text, sizeof(text), "Min %.1f C  Max %.1f C", minimum, maximum);
    if (strcmp(thermalFooter_, text) != 0) {
      big_.fillRect(0, imageHeight(), width, 36, panel);
      line(big_, 8, imageHeight() + 7, text);
      line(big_, 8, imageHeight() + 22, "AMG88xx  8x8  |  AUTO SCALE", gray);
      snprintf(thermalFooter_, sizeof(thermalFooter_), "%s", text);
    }
  }

  void drawVideo(uint32_t now) {
    (void)now;
#if AURORA_CAMERA_CLIENT
    uint8_t *bytes = nullptr;
    size_t size = 0;
    uint32_t sequence = 0, capturedAt = 0;
    if (frames_.take(jpegSequence_, bytes, size, sequence, capturedAt)) {
      jpegSequence_ = sequence;
      bool decoded = false;
      if (jpeg_.openRAM(bytes, static_cast<int>(size), jpegDraw)) {
        if (jpeg_.getWidth() == 320 && jpeg_.getHeight() == 240) {
          const bool scaled = imageWidth() < 320;
          jpegX_ = (imageWidth() - (scaled ? 160 : 320)) / 2;
          jpegY_ = (imageHeight() - (scaled ? 120 : 240)) / 2;
          decoderTarget_ = this;
          jpeg_.setPixelType(RGB565_LITTLE_ENDIAN);
          decoded = jpeg_.decode(0, 0, scaled ? JPEG_SCALE_HALF : 0);
          decoderTarget_ = nullptr;
        }
        jpeg_.close();
      }
      frames_.release();
      lastJpegAt_ = decoded ? capturedAt : now - 1500;
      if (!decoded) videoState_ = 0;
    }
#endif
    const uint32_t age = millis() - lastJpegAt_;
    const uint8_t state = age < 1500 ? 1 : 2;
    if (state != videoState_) {
      videoState_ = state;
      if (state != 1) big_.fillRect(0, 0, imageWidth(), imageHeight(), background);
    }
    const uint32_t shownAge = state == 1 ? age / 100 : UINT32_MAX;
    if (shownAge == videoAge_) return;
    videoAge_ = shownAge;
    big_.fillRect(0, imageHeight(), imageWidth(), 36, panel);
    char text[32];
    if (state == 1) {
      snprintf(text, sizeof(text), "Live camera  %.1fs old", float(shownAge) / 10.0f);
      line(big_, 8, imageHeight() + 8, text, white);
    } else {
      line(big_, 8, imageHeight() + 8,
           AURORA_CAMERA_CLIENT ? "No fresh camera frame" : "Camera client disabled", amber);
    }
    line(big_, 8, imageHeight() + 22, "ESP32-CAM  |  WI-FI", gray);
  }
#if AURORA_CAMERA_CLIENT
  static int jpegDraw(JPEGDRAW *block) {
    auto *target = decoderTarget_;
    if (!target) return 0;
    int x = block->x + target->jpegX_, y = block->y + target->jpegY_;
    int maxWidth = target->imageWidth(), maxHeight = target->imageHeight();
    if (x < 0 || y < 0 || x >= maxWidth || y >= maxHeight) return 1;
    int cols = min(static_cast<int>(block->iWidthUsed), maxWidth - x);
    int rows = min(static_cast<int>(block->iHeight), maxHeight - y);
    if (cols <= 0 || rows <= 0) return 1;
    auto &tft = target->big_;
    tft.startWrite();
    if (cols == block->iWidth) {
      tft.setAddrWindow(x, y, cols, rows);
      tft.writePixels(block->pPixels, cols * rows, true, false);
    } else {
      for (int row = 0; row < rows; ++row) {
        tft.setAddrWindow(x, y + row, cols, 1);
        tft.writePixels(block->pPixels + row * block->iWidth, cols, true, false);
      }
    }
    tft.endWrite();
    return 1;
  }
  CameraFrames frames_;
  JPEGDEC jpeg_;
  uint32_t jpegSequence_ = 0;
  int jpegX_ = 0, jpegY_ = 0;
  inline static ExtraDisplays *decoderTarget_ = nullptr;
#endif
#if AURORA_BIG_SCREEN == 1
  Adafruit_ST7796S big_{&SPI, BigCs, ExtraDc, -1};
#elif AURORA_BIG_SCREEN == 2
  Adafruit_ILI9341 big_{&SPI, ExtraDc, BigCs, -1};
#endif
  bool initialized_ = false, thermal_ = true;
  bool thermalPainted_ = false, thermalUnavailable_ = false;
  uint16_t thermalCells_[64]{};
  char thermalFooter_[40]{};
  char viewFields_[9][24]{};
  uint8_t videoState_ = 0;
  uint32_t videoAge_ = 0;
  uint32_t statusAt_ = 0, imageAt_ = 0, lastJpegAt_ = 0;
#endif
};

}  // namespace ax24ctrl

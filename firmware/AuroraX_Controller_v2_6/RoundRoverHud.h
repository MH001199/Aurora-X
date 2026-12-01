#pragma once

#include <Adafruit_GFX.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "AuroraRetreat.h"

namespace ax24ctrl {

struct RoundRoverReadings {
  float handX = 0;
  float handY = 0;
  float roverRoll = 0;
  float roverPitch = 0;
  float leftRpm = 0;
  float rightRpm = 0;
  int leftCps = 0;
  int rightCps = 0;
  float driveSpeedMps = 0;
  bool handTiltValid = false;
  bool roverTiltValid = false;
  bool encodersValid = false;
  bool controlLinked = false;
  bool ready = false;
  bool calibrating = false;
  bool stopLocked = false;
  bool voiceMoving = false;
  bool retreatRequested = false;
  uint16_t retreatStatus = 0;
  bool voiceAllowed = false;
  bool voiceAwake = false;
  bool radioControl = false;
  bool rpmValid = false;
  bool speedValid = false;
  bool trackDirectionValid = false;
  bool invertLeftTrack = false;
  bool invertRightTrack = false;
  uint32_t feedbackAgeMs = UINT32_MAX;
  const char *driveCommand = nullptr;
};

class RoundRoverHud {
 public:
  void begin(Adafruit_GFX &panel) {
    panel.fillScreen(background);
    panel.drawCircle(120, 120, 116, border);
    panel.drawCircle(120, 120, 112, grid);
    center(panel, "DRIVE", 120, 18, white, 2);
    center(panel, "HAND TILT", 74, 42, cyan, 1);
    center(panel, "ROVER TILT", 165, 42, green, 1);
    center(panel, "deg", 74, 66, gray, 1);
    center(panel, "deg", 165, 66, gray, 1);
    panel.drawFastVLine(120, 40, 30, border);
    panel.drawFastHLine(50, 75, 140, border);
    panel.drawFastHLine(47, 173, 146, border);
    panel.drawFastHLine(64, 192, 112, border);
    for (Row &r : rows_) r = Row{};
    previousMotion_ = invalidMotion;
    arrowPainted_ = false;
    drawn_ = false;
  }

  void step(Adafruit_GFX &panel, const RoundRoverReadings &data, uint32_t now) {
    if (drawn_ && now - lastDraw_ < 100) return;
    drawn_ = true;
    lastDraw_ = now;
    char label[32];

    const bool handValid = data.handTiltValid && std::isfinite(data.handX) && std::isfinite(data.handY);
    const bool roverValid = data.roverTiltValid && std::isfinite(data.roverRoll) && std::isfinite(data.roverPitch);
    if (handValid) {
      angles(label, sizeof(label), 'X', data.handX, 'Y', data.handY);
    } else {
      std::snprintf(label, sizeof(label), "%s", data.calibrating ? "CALIBRATING" : "NO READING");
    }
    row(panel, 0, label, 74, 55, 80, handValid ? white : amber, 1);

    if (roverValid) {
      angles(label, sizeof(label), 'R', data.roverRoll, 'P', data.roverPitch);
    } else {
      std::snprintf(label, sizeof(label), "NO READING");
    }
    row(panel, 1, label, 165, 55, 84, roverValid ? white : gray, 1);

    Motion motion = measuredMotion(data);
    const bool centreCalibrated = data.controlLinked && data.speedValid && std::isfinite(data.driveSpeedMps);
    const bool rpm = data.rpmValid && std::isfinite(data.leftRpm) && std::isfinite(data.rightRpm);
    const char *units = centreCalibrated ? "EST. CENTRE m/s" :
                        rpm ? "TRACK RPM" : "ENCODER COUNTS/S";
    if (centreCalibrated) {
      std::snprintf(label, sizeof(label), "%.2f", std::fabs(data.driveSpeedMps));
      row(panel, 2, label, 120, 85, 146, cyan, 4);
    } else if (motion == invalidMotion) {
      row(panel, 2, "--", 120, 85, 146, gray, 4);
    } else if (rpm) {
      const float trackSpeed = 0.5f * (std::fabs(data.leftRpm) + std::fabs(data.rightRpm));
      std::snprintf(label, sizeof(label), "%.1f", trackSpeed);
      row(panel, 2, label, 120, 85, 146, cyan, 4);
    } else {
      const int rawRate = (std::abs(data.leftCps) + std::abs(data.rightCps) + 1) / 2;
      std::snprintf(label, sizeof(label), "%d", rawRate);
      row(panel, 2, label, 120, 85, 146, cyan, 4);
    }
    row(panel, 3, units, 120, 120, 146, gray, 1);

    uint16_t motionColor = motion == invalidMotion ? gray : motion == stopped ? white :
                           (motion == lowSpeed || motion == directionUnknown) ? amber : green;
    if (motion != previousMotion_ || !arrowPainted_) {
      arrow(panel, motion, motionColor);
      previousMotion_ = motion;
      arrowPainted_ = true;
    }
    row(panel, 4, motionName(motion), 120, 155, 176, motionColor, 2);

    if (motion != invalidMotion) {
      std::snprintf(label, sizeof(label), "L%+d R%+d cps", data.leftCps, data.rightCps);
    } else {
      std::snprintf(label, sizeof(label), "%s", data.controlLinked ? "WAITING FOR ENCODERS" : "ENCODERS OFFLINE");
    }
    row(panel, 5, label, 120, 178, 172, motion != invalidMotion ? gray : amber, 1);

    if (data.stopLocked) std::snprintf(label, sizeof(label), "STOP LOCK");
    else if (!data.controlLinked) std::snprintf(label, sizeof(label), "NO CONTROL LINK");
    else if (data.retreatStatus & ax26::RetreatMoving) std::snprintf(label, sizeof(label), "RETREATING");
    else if (data.retreatStatus & ax26::RetreatFailed) std::snprintf(label, sizeof(label), "RETREAT STOPPED");
    else if (data.retreatStatus & ax26::RetreatDone) std::snprintf(label, sizeof(label), "RETREAT COMPLETE");
    else if (data.retreatStatus & ax26::RetreatAlert) std::snprintf(label, sizeof(label), "HEAT + GAS ALERT");
    else if (data.retreatStatus & ax26::RetreatArmed) std::snprintf(label, sizeof(label), "RETREAT ARMED");
    else if (data.retreatRequested) std::snprintf(label, sizeof(label), "ARM REQUEST");
    else if (data.retreatStatus & ax26::RetreatReady) std::snprintf(label, sizeof(label), "REFLEX READY");
    else if (data.voiceMoving) std::snprintf(label, sizeof(label), "VOICE MOVE");
    else if (!data.ready) std::snprintf(label, sizeof(label), "DRIVE INHIBITED");
    else if (data.driveCommand) std::snprintf(label, sizeof(label), "REQ: %.15s", requestName(data.driveCommand));
    else std::snprintf(label, sizeof(label), "TILT DRIVE");
    row(panel, 6, label, 120, 199, 132, data.stopLocked ? red :
        (!data.controlLinked || !data.ready ||
        (data.retreatStatus & (ax26::RetreatAlert | ax26::RetreatMoving | ax26::RetreatFailed))) ? amber : white, 1);
    const char *link = data.radioControl ? "RF24" : "WiFi";
    const char *voice = data.voiceAllowed ? "ARMED" : data.voiceAwake ? "AWAKE" : "IDLE";
    if (data.controlLinked && data.feedbackAgeMs <= 999)
      std::snprintf(label, sizeof(label), "%s %lums %s", link,
                    static_cast<unsigned long>(data.feedbackAgeMs), voice);
    else std::snprintf(label, sizeof(label), "%s | %s", link, voice);
    row(panel, 7, label, 120, 215, 110, data.controlLinked ? gray : red, 1);
  }

 private:
  enum Motion : uint8_t {
    invalidMotion, stopped, lowSpeed, directionUnknown, forward, backward, leftTurn, rightTurn,
    forwardLeft, forwardRight, backwardLeft, backwardRight
  };

  static constexpr uint16_t background = 0x0842, grid = 0x18E4, border = 0x4A69;
  static constexpr uint16_t white = 0xF79E, gray = 0xAD55, cyan = 0x47DF;
  static constexpr uint16_t green = 0x7794, amber = 0xFD25, red = 0xF9C9;

  struct Row {
    char label[32]{};
    uint16_t color = 0;
  };

  static void angles(char *text, size_t size, char firstName, float first,
                     char secondName, float second) {
    if (std::fabs(first) < 99.9f && std::fabs(second) < 99.9f) {
      std::snprintf(text, size, "%c%+.1f %c%+.1f", firstName, first, secondName, second);
    } else {
      std::snprintf(text, size, "%c%+.0f %c%+.0f", firstName, first, secondName, second);
    }
  }

  static int quiet(int cps) { return std::abs(cps) < 12 ? 0 : cps; }

  static const char *requestName(const char *code) {
    static const char *const zones[] = {"S", "F", "B", "R", "L", "FR", "FL", "BR", "BL"};
    static const char *const names[] = {"STOP", "FORWARD", "BACKWARD", "RIGHT", "LEFT",
                                      "FWD RIGHT", "FWD LEFT", "REV RIGHT", "REV LEFT"};
    for (unsigned i = 0; i < sizeof(zones) / sizeof(zones[0]); ++i)
      if (std::strcmp(code, zones[i]) == 0) return names[i];
    return code;
  }

  static Motion measuredMotion(const RoundRoverReadings &data) {
    if (!data.controlLinked || !data.encodersValid)
      return invalidMotion;
    const float left = (data.invertLeftTrack ? -1 : 1) * quiet(data.leftCps);
    const float right = (data.invertRightTrack ? -1 : 1) * quiet(data.rightCps);
    const float peak = std::fmax(std::fabs(left), std::fabs(right));
    if (peak == 0) return data.leftCps == 0 && data.rightCps == 0 ? stopped : lowSpeed;
    if (!data.trackDirectionValid) return directionUnknown;
    const float average = 0.5f * (left + right);
    const float difference = right - left;
    const bool turningLeft = difference > 0;
    if (std::fabs(average) < 0.18f * peak)
      return turningLeft ? leftTurn : rightTurn;
    if (std::fabs(difference) > std::fmax(16.0f, 0.32f * peak)) {
      if (average > 0) return turningLeft ? forwardLeft : forwardRight;
      return turningLeft ? backwardLeft : backwardRight;
    }
    return average > 0 ? forward : backward;
  }

  static const char *motionName(Motion motion) {
    switch (motion) {
      case stopped: return "STOPPED";
      case lowSpeed: return "LOW SPEED";
      case directionUnknown: return "VERIFY DIR";
      case forward: return "FORWARD";
      case backward: return "BACKWARD";
      case leftTurn: return "TURN LEFT";
      case rightTurn: return "TURN RIGHT";
      case forwardLeft: return "FWD LEFT";
      case forwardRight: return "FWD RIGHT";
      case backwardLeft: return "REV LEFT";
      case backwardRight: return "REV RIGHT";
      default: return "NO MOTION DATA";
    }
  }

  static void center(Adafruit_GFX &panel, const char *label, int cx,
                     int top, uint16_t color, uint8_t size) {
    panel.setFont(nullptr);
    panel.setTextWrap(false);
    panel.setTextSize(size);
    panel.setTextColor(color);
    panel.setCursor(cx - int(std::strlen(label)) * 3 * size, top);
    panel.print(label);
  }

  void row(Adafruit_GFX &panel, unsigned index, const char *label, int cx,
           int top, int width, uint16_t color, uint8_t size) {
    Row &cache = rows_[index];
    if (cache.color == color && std::strcmp(cache.label, label) == 0) return;
    panel.fillRect(cx - width / 2, top - 1, width, size * 8 + 1, background);
    center(panel, label, cx, top, color, size);
    std::snprintf(cache.label, sizeof(cache.label), "%s", label);
    cache.color = color;
  }

  static void arrow(Adafruit_GFX &panel, Motion motion, uint16_t color) {
    constexpr int cx = 120, cy = 143;
    panel.fillRect(cx - 10, cy - 8, 21, 16, background);
    if (motion == invalidMotion) {
      panel.drawFastHLine(cx - 5, cy, 11, gray);
      return;
    }
    if (motion == stopped || motion == lowSpeed || motion == directionUnknown) {
      panel.fillCircle(cx, cy, 3, color);
      return;
    }
    int dx = 0, dy = 0;
    switch (motion) {
      case forward: dy = -1; break;
      case backward: dy = 1; break;
      case leftTurn: dx = -1; break;
      case rightTurn: dx = 1; break;
      case forwardLeft: dx = -1; dy = -1; break;
      case forwardRight: dx = 1; dy = -1; break;
      case backwardLeft: dx = -1; dy = 1; break;
      case backwardRight: dx = 1; dy = 1; break;
      default: break;
    }
    panel.drawLine(cx - dx * 6, cy - dy * 6, cx + dx * 6, cy + dy * 6, color);
    panel.fillTriangle(cx + dx * 7, cy + dy * 7,
        cx + dx * 2 - dy * 4, cy + dy * 2 + dx * 4,
        cx + dx * 2 + dy * 4, cy + dy * 2 - dx * 4, color);
  }

  Row rows_[8];
  Motion previousMotion_ = invalidMotion;
  uint32_t lastDraw_ = 0;
  bool drawn_ = false;
  bool arrowPainted_ = false;
};

}  // namespace ax24ctrl

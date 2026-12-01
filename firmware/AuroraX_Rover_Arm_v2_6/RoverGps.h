#pragma once

#include <Arduino.h>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace rover24 {

struct GpsReading {
  int32_t latitudeE7 = 0, longitudeE7 = 0, altitudeCm = 0;
  uint32_t fixAt = 0, rmcAt = 0;
  uint16_t hdop100 = 0, speedCms = 0, courseCd = 0;
  uint8_t satellites = 0, quality = 0;
  bool fix = false, hdopValid = false, altitudeValid = false;
  bool speedValid = false, courseValid = false;
  uint32_t ggaSecond = 0, rmcSecond = 0;

  bool fresh(uint32_t now) const { return fix && now - fixAt <= 3000; }
  bool courseSpeedFresh(uint32_t now) const {
    const uint32_t difference = ggaSecond > rmcSecond ? ggaSecond - rmcSecond : rmcSecond - ggaSecond;
    return fresh(now) && now - rmcAt <= 3000 && (difference <= 1 || difference >= 86399);
  }
};

class GpsNmea {
 public:
  void update(uint32_t now, Stream &uart, GpsReading &out) {
    for (int i = 0; i < 160 && uart.available(); ++i) {
      const int value = uart.read();
      if (value < 0) break;
      const char ch = char(value);
      if (ch == '$') {
        used_ = 0;
        collecting_ = true;
      } else if (collecting_ && (ch == '\r' || ch == '\n')) {
        line_[used_] = '\0';
        parse(now, out);
        collecting_ = false;
      } else if (collecting_) {
        if (used_ < sizeof(line_) - 1 && ch >= ' ' && ch <= '~') line_[used_++] = ch;
        else collecting_ = false;
      }
    }
  }

 private:
  static int hex(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return 10 + ch - 'A';
    if (ch >= 'a' && ch <= 'f') return 10 + ch - 'a';
    return -1;
  }

  static bool number(const char *text, double minimum, double maximum, double &out) {
    if (!text[0]) return false;
    char *end;
    const double value = strtod(text, &end);
    if (end == text || *end || !isfinite(value) || value < minimum || value > maximum) return false;
    out = value;
    return true;
  }

  static bool utcSecond(const char *text, uint32_t &out) {
    if (strlen(text) < 6) return false;
    for (int i = 0; i < 6; ++i)
      if (text[i] < '0' || text[i] > '9') return false;
    if (text[6] && text[6] != '.') return false;
    const int h = 10 * (text[0] - '0') + text[1] - '0';
    const int m = 10 * (text[2] - '0') + text[3] - '0';
    const int s = 10 * (text[4] - '0') + text[5] - '0';
    if (h > 23 || m > 59 || s > 59) return false;
    out = uint32_t(h * 3600 + m * 60 + s);
    return true;
  }

  static bool coordinate(const char *text, const char *hemisphere, bool latitude, int32_t &out) {
    const int leading = latitude ? 4 : 5;
    if (strlen(text) < size_t(leading) || !hemisphere[0] || hemisphere[1]) return false;
    for (int i = 0; i < leading; ++i)
      if (text[i] < '0' || text[i] > '9') return false;
    if (text[leading] && text[leading] != '.') return false;
    const double limit = latitude ? 90.0 : 180.0;
    double value;
    if (!number(text, 0, (limit + 1.0) * 100.0, value)) return false;
    const double degrees = floor(value / 100.0), minutes = value - 100.0 * degrees;
    if (minutes >= 60.0 || degrees + minutes / 60.0 > limit) return false;
    double result = degrees + minutes / 60.0;
    if (hemisphere[0] == (latitude ? 'S' : 'W')) result = -result;
    else if (hemisphere[0] != (latitude ? 'N' : 'E')) return false;
    out = int32_t(llround(result * 10000000.0));
    return true;
  }

  static void gga(const char *const *field, size_t count, uint32_t now, GpsReading &out) {
    const bool hadFix = out.fix;
    const uint32_t previousSecond = out.ggaSecond;
    out.fix = false;
    if (count < 7 || field[6][0] < '1' || field[6][0] > '5' || field[6][1] ||
        !utcSecond(field[1], out.ggaSecond) ||
        !coordinate(field[2], field[3], true, out.latitudeE7) ||
        !coordinate(field[4], field[5], false, out.longitudeE7)) return;
    out.quality = uint8_t(field[6][0] - '0');
    double value;
    out.satellites = count >= 8 && number(field[7], 0, 99, value) ? uint8_t(value) : 0;
    out.hdopValid = count >= 9 && number(field[8], 0.01, 99.99, value);
    if (out.hdopValid) out.hdop100 = uint16_t(lround(value * 100.0));
    out.altitudeValid = count >= 11 && !strcmp(field[10], "M") && number(field[9], -1000, 60000, value);
    if (out.altitudeValid) out.altitudeCm = int32_t(lround(value * 100.0));
    out.fix = true;
    if (!hadFix || out.ggaSecond != previousSecond) out.fixAt = now;
  }

  static void rmc(const char *const *field, size_t count, uint32_t now, GpsReading &out) {
    const bool hadSpeed = out.speedValid;
    const uint32_t previousSecond = out.rmcSecond;
    out.speedValid = out.courseValid = false;
    if (count < 9 || strcmp(field[2], "A") || !utcSecond(field[1], out.rmcSecond)) return;
    double value;
    out.speedValid = number(field[7], 0, 1000, value);
    if (out.speedValid) out.speedCms = uint16_t(lround(value * 51.4444444));
    // Course over ground is too noisy to present as a heading at near-zero speed.
    out.courseValid = out.speedValid && out.speedCms >= 50 && number(field[8], 0, 360, value);
    if (out.courseValid) out.courseCd = uint16_t(lround(value * 100.0) % 36000);
    if (!hadSpeed || out.rmcSecond != previousSecond) out.rmcAt = now;
  }

  void parse(uint32_t now, GpsReading &out) {
    char *suffix = strchr(line_, '*');
    if (!suffix || line_ + used_ - suffix != 3) return;
    const int upper = hex(suffix[1]), lower = hex(suffix[2]);
    if (upper < 0 || lower < 0) return;
    uint8_t checksum = 0;
    for (const char *p = line_; p < suffix; ++p) checksum ^= uint8_t(*p);
    if (checksum != (upper << 4 | lower)) return;
    *suffix = '\0';

    const char *field[16] = {line_};
    size_t count = 1;
    for (char *p = line_; p < suffix; ++p) {
      if (*p != ',') continue;
      *p = '\0';
      if (count == 16) break;
      field[count++] = p + 1;
    }
    if (strlen(field[0]) != 5) return;
    if (!strcmp(field[0] + 2, "GGA")) gga(field, count, now, out);
    else if (!strcmp(field[0] + 2, "RMC")) rmc(field, count, now, out);
  }

  bool collecting_ = false;
  size_t used_ = 0;
  char line_[112]{};
};

} // namespace rover24

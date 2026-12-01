#pragma once

#include <Arduino.h>
#include <cmath>
#include "RoverOptions.h"

namespace rover24 {

struct ImuReading {
  float roll = 0, pitch = 0, yaw = 0, yawRate = 0;
  uint32_t sampledAt = 0;
  bool valid = false;

  bool fresh(uint32_t now) const { return valid && now - sampledAt <= 120; }
};

// Six-axis attitude. The accelerometer corrects tilt while yaw remains a
// relative gyro estimate, independent of GPS course and the magnetometer.
class ImuFilter {
 public:
  void loseLock(ImuReading &out) {
    out.valid = false;
    samples_ = 0;
    bias_[0] = bias_[1] = bias_[2] = 0;
  }

  void update(const uint8_t *frame, uint32_t sampleUs, uint32_t sampleMs,
              bool stationary, ImuReading &out) {
    constexpr int bodyAxis[3] = {imuBodyX, imuBodyY, imuBodyZ};
    float a[3], g[3];
    for (int i = 0; i < 3; ++i) {
      const int index = axisIndex(bodyAxis[i]) - 1;
      const int sign = axisSign(bodyAxis[i]);
      a[i] = signedWord(frame + index * 2) * sign / 16384.0f;
      g[i] = signedWord(frame + 8 + index * 2) * sign / 131.0f;
    }
    const float gravity = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    const uint32_t gap = sampleUs - lastUs_;
    lastUs_ = sampleUs;
    if (!out.valid) {
      if (!stationary || fabsf(gravity - 1.0f) > 0.08f ||
          (samples_ && gap > 80000) || largest(g) > 5.0f) {
        loseLock(out);
        return;
      }
      if (!samples_) {
        for (int i = 0; i < 3; ++i) minimum_[i] = maximum_[i] = g[i];
      }
      for (int i = 0; i < 3; ++i) {
        minimum_[i] = min(minimum_[i], g[i]);
        maximum_[i] = max(maximum_[i], g[i]);
        if (maximum_[i] - minimum_[i] > 1.5f) {
          loseLock(out);
          return;
        }
        bias_[i] += g[i];
      }
      if (++samples_ < 100) return;
      for (float &bias : bias_) bias /= samples_;
      const float roll = atan2f(a[1], a[2]);
      const float pitch = atan2f(-a[0], hypotf(a[1], a[2]));
      const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
      const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
      q_[0] = cr * cp;
      q_[1] = sr * cp;
      q_[2] = cr * sp;
      q_[3] = -sr * sp;
      previousYaw_ = 0;
      out = {roll * float(RAD_TO_DEG), pitch * float(RAD_TO_DEG), 0, 0, sampleMs, true};
      return;
    }

    if (!gap || gap > 100000) {
      loseLock(out);
      return;
    }
    const float dt = gap * 0.000001f;
    float rate[3];
    for (int i = 0; i < 3; ++i) rate[i] = g[i] - bias_[i];
    if (stationary && fabsf(gravity - 1.0f) < 0.04f && largest(rate) < 0.4f) {
      const float alpha = dt / (dt + 30.0f);
      for (int i = 0; i < 3; ++i) bias_[i] += alpha * rate[i];
    }
    for (float &axis : rate) axis *= DEG_TO_RAD;

    const float w = q_[0], x = q_[1], y = q_[2], z = q_[3];
    const float accelGain = 2.5f * constrain(1.0f - fabsf(gravity - 1.0f) / 0.14f, 0.0f, 1.0f);
    if (accelGain > 0) {
      for (float &axis : a) axis /= gravity;
      const float vx = 2.0f * (x * z - w * y);
      const float vy = 2.0f * (w * x + y * z);
      const float vz = 1.0f - 2.0f * (x * x + y * y);
      rate[0] += accelGain * (a[1] * vz - a[2] * vy);
      rate[1] += accelGain * (a[2] * vx - a[0] * vz);
      rate[2] += accelGain * (a[0] * vy - a[1] * vx);
    }
    const float halfDt = 0.5f * dt;
    q_[0] += halfDt * (-x * rate[0] - y * rate[1] - z * rate[2]);
    q_[1] += halfDt * (w * rate[0] + y * rate[2] - z * rate[1]);
    q_[2] += halfDt * (w * rate[1] - x * rate[2] + z * rate[0]);
    q_[3] += halfDt * (w * rate[2] + x * rate[1] - y * rate[0]);
    const float length = sqrtf(q_[0] * q_[0] + q_[1] * q_[1] + q_[2] * q_[2] + q_[3] * q_[3]);
    if (!isfinite(length) || length < 0.5f) {
      loseLock(out);
      return;
    }
    for (float &q : q_) q /= length;

    const float qw = q_[0], qx = q_[1], qy = q_[2], qz = q_[3];
    out.roll = atan2f(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy)) * RAD_TO_DEG;
    out.pitch = asinf(constrain(2.0f * (qw * qy - qz * qx), -1.0f, 1.0f)) * RAD_TO_DEG;
    const float yaw = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * RAD_TO_DEG;
    const int clockwiseSign = clockwiseGyroSign == 0 ? -1 : clockwiseGyroSign;
    const float change = remainderf(yaw - previousYaw_, 360.0f) * clockwiseSign * gyroScale;
    previousYaw_ = yaw;
    out.yaw = remainderf(out.yaw + change, 360.0f);
    out.yawRate += dt / (dt + 0.07f) * (change / dt - out.yawRate);
    out.sampledAt = sampleMs;
  }

 private:
  static float largest(const float (&rate)[3]) {
    return max(fabsf(rate[0]), max(fabsf(rate[1]), fabsf(rate[2])));
  }

  static int16_t signedWord(const uint8_t *bytes) {
    return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
  }

  float bias_[3]{}, minimum_[3]{}, maximum_[3]{}, q_[4]{1, 0, 0, 0};
  float previousYaw_ = 0;
  uint32_t lastUs_ = 0;
  uint16_t samples_ = 0;
};

} // namespace rover24

#pragma once

#include <stdint.h>

namespace rover24 {

// Consumes sensor frames by timestamp. Call at a fixed, short interval from
// the controller loop. One stale or heater-invalid sensor cannot start a move.
class RetreatDetector {
 public:
  static constexpr uint32_t WarmupMs = 120000;
  static constexpr uint8_t BaselineSamples = 12;
  static constexpr uint32_t GasStaleMs = 2600;
  static constexpr int16_t HeatMinCenti = 5000;
  static constexpr float HeatAboveAmbientC = 12.0f;
  static constexpr unsigned GasTripPercent = 70;
  static constexpr unsigned GasRecoverPercent = 85;

  constexpr void update(uint32_t now, bool thermalValid, uint32_t thermalAt,
              const int16_t *thermal, bool gasValid, uint32_t gasAt,
              uint32_t gasOhms, float ambientC, bool parked) {
    usable_ = thermalValid && gasValid && gasOhms > 0;
    if (!thermalValid) heatFrames_ = 0;
    else if (thermalAt != thermalAt_) {
      thermalAt_ = thermalAt;
      hot_ = clusterHot(thermal, ambientC);
      heatFrames_ = hot_ ? increment(heatFrames_, 3) : 0;
    }
    if (!gasValid || !gasOhms) {
      drops_ = recovery_ = 0;
      // A full sensor restart needs a new stable baseline.
      if (haveGas_ && now - lastGoodGasAt_ > 10000) {
        haveGas_ = false;
        baseline_ = 0;
        collected_ = 0;
        learnSum_ = 0;
      }
    } else if (!haveGas_ || gasAt != lastGoodGasAt_) {
      if (!haveGas_) { firstGasAt_ = gasAt; haveGas_ = true; }
      lastGoodGasAt_ = gasAt;
      if (!baseline_) {
        if (gasAt - firstGasAt_ >= WarmupMs && thermalValid && !hot_ && parked) {
          learnSum_ += gasOhms;
          if (++collected_ >= BaselineSamples) baseline_ = learnSum_ / collected_;
        } else {
          collected_ = 0;
          learnSum_ = 0;
        }
      } else {
        const bool dropped = uint64_t(gasOhms) * 100 <= uint64_t(baseline_) * GasTripPercent;
        const bool recovered = uint64_t(gasOhms) * 100 >= uint64_t(baseline_) * GasRecoverPercent;
        drops_ = dropped ? increment(drops_, 2) : 0;
        recovery_ = recovered && thermalValid && !hot_ ? increment(recovery_, 3) : 0;
        if (recovery_ == 3) alert_ = false;
        // Follow gradual drift only while observing a recovered, cool scene.
        if (!alert_ && parked && recovered && thermalValid && !hot_)
          baseline_ = (uint64_t(baseline_) * 127 + gasOhms) / 128;
      }
    }
    if (usable_ && heatFrames_ >= 3 && drops_ >= 2) alert_ = true;
  }

  constexpr bool ready() const { return usable_ && baseline_ != 0 && !alert_ && heatFrames_ == 0 && drops_ == 0; }
  constexpr bool usable() const { return usable_; }
  constexpr bool alert() const { return alert_; }

 private:
  static constexpr uint8_t increment(uint8_t value, uint8_t maximum) {
    return value < maximum ? value + 1 : maximum;
  }

  static constexpr bool clusterHot(const int16_t *pixels, float ambientC) {
    // A hot object should affect a small patch, not just one defective pixel.
    const float relativeCenti = (ambientC + HeatAboveAmbientC) * 100.0f;
    for (int y = 1; y < 6; ++y) {
      for (int x = 1; x < 6; ++x) {
        unsigned hot = 0;
        for (int row = 0; row < 2; ++row) {
          for (int col = 0; col < 2; ++col) {
            const int16_t value = pixels[(y + row) * 8 + x + col];
            if (value >= HeatMinCenti && value >= relativeCenti) ++hot;
          }
        }
        if (hot >= 3) return true;
      }
    }
    return false;
  }

  uint64_t learnSum_ = 0;
  uint32_t thermalAt_ = 0, firstGasAt_ = 0, lastGoodGasAt_ = 0;
  uint32_t baseline_ = 0;
  uint8_t collected_ = 0, heatFrames_ = 0, drops_ = 0, recovery_ = 0;
  bool haveGas_ = false, hot_ = false, usable_ = false, alert_ = false;
};

} // namespace rover24

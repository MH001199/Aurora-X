#pragma once

#include <cstdint>

namespace ax {

constexpr int AdcMaximum = 4095;
constexpr int MinimumAxisTravel = 300;

struct JoystickTravel {
  uint16_t low[4] = {};
  uint16_t high[4] = {AdcMaximum, AdcMaximum, AdcMaximum, AdcMaximum};

  constexpr bool accepts(int axis, int center) const {
    return high[axis] <= AdcMaximum &&
           center - low[axis] >= MinimumAxisTravel &&
           high[axis] - center >= MinimumAxisTravel;
  }
};

// Require three observations at each extreme so an isolated ADC spike
// cannot expand the learned range.
struct JoystickSweep {
  uint16_t bottom[4][3] = {{AdcMaximum, AdcMaximum, AdcMaximum},
                            {AdcMaximum, AdcMaximum, AdcMaximum},
                            {AdcMaximum, AdcMaximum, AdcMaximum},
                            {AdcMaximum, AdcMaximum, AdcMaximum}};
  uint16_t top[4][3] = {};
  uint32_t samples = 0;

  constexpr void record(int axis, uint16_t value) {
    uint16_t lower = value;
    uint16_t upper = value;
    for (int slot = 0; slot < 3; ++slot) {
      if (lower < bottom[axis][slot]) {
        uint16_t previous = bottom[axis][slot];
        bottom[axis][slot] = lower;
        lower = previous;
      }
      if (upper > top[axis][slot]) {
        uint16_t previous = top[axis][slot];
        top[axis][slot] = upper;
        upper = previous;
      }
    }
    if (axis == 3) ++samples;
  }

  constexpr bool finish(const int (&centers)[4], JoystickTravel &result) const {
    if (samples < 150) return false;
    JoystickTravel candidate;
    for (int axis = 0; axis < 4; ++axis) {
      candidate.low[axis] = bottom[axis][2];
      candidate.high[axis] = top[axis][2];
      if (!candidate.accepts(axis, centers[axis])) return false;
    }
    result = candidate;
    return true;
  }
};

}  // namespace ax

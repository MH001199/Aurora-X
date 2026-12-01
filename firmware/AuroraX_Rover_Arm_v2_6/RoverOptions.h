#pragma once

#include <Arduino.h>

namespace rover24 {
// New hardware is gated until the board pins, pull-ups and voltages are verified.
constexpr bool imuEnabled = false;
constexpr bool bmeEnabled = false;
constexpr bool amgEnabled = false;
constexpr bool gpsEnabled = false;
constexpr bool headlightsEnabled = false;
constexpr bool voiceDistancesCalibrated = false;
// Local detection can report alerts as soon as BME688 and Grid-EYE are
// configured. Motion is separately commissioned with rear-path supervision.
constexpr bool thermalGasRetreatEnabled = false;
constexpr float retreatSpeedLimitMps = 0.18f;

// Independent optional sensor bus. The v2.3 PCA9685 stays on Wire, GPIO17/18.
constexpr int sensorSda = 1;
constexpr int sensorScl = 2;
constexpr int gpsRx = 16;
constexpr uint32_t gpsBaud = 9600; // Confirm the fitted module's NMEA rate.
constexpr int headlightGate = 21;  // Active-high external driver, shared by three LEDs.

constexpr uint8_t imuAddress = 0x68;
constexpr uint8_t amgAddress = 0x69;
constexpr uint8_t bmeAddress = 0x77;
constexpr bool thermalTranspose = false;
constexpr bool thermalFlipX = false;
constexpr bool thermalFlipY = false;
static_assert(imuAddress != amgAddress && imuAddress != bmeAddress && amgAddress != bmeAddress,
              "Verify different addresses for all devices on the optional sensor bus");

// Select the physical body axes from the chip axes: ±1 = X, ±2 = Y, ±3 = Z.
// Body axes are X forward, Y left, Z up. Verify the mapping on the installed board.
constexpr int imuBodyX = 1;
constexpr int imuBodyY = 2;
constexpr int imuBodyZ = 3;
constexpr int axisIndex(int axis) { return axis < 0 ? -axis : axis; }
constexpr int axisSign(int axis) { return axis < 0 ? -1 : 1; }
constexpr int axisOrder =
    ((axisIndex(imuBodyX) == 1 && axisIndex(imuBodyY) == 2) ||
     (axisIndex(imuBodyX) == 2 && axisIndex(imuBodyY) == 3) ||
     (axisIndex(imuBodyX) == 3 && axisIndex(imuBodyY) == 1)) ? 1 : -1;
static_assert(axisIndex(imuBodyX) >= 1 && axisIndex(imuBodyX) <= 3 &&
              axisIndex(imuBodyY) >= 1 && axisIndex(imuBodyY) <= 3 &&
              axisIndex(imuBodyZ) >= 1 && axisIndex(imuBodyZ) <= 3 &&
              axisIndex(imuBodyX) != axisIndex(imuBodyY) &&
              axisIndex(imuBodyY) != axisIndex(imuBodyZ) &&
              axisIndex(imuBodyX) != axisIndex(imuBodyZ) &&
              axisOrder * axisSign(imuBodyX) * axisSign(imuBodyY) * axisSign(imuBodyZ) == 1,
              "IMU mounting must be a right-handed signed axis permutation");

// Calibrate the original x4 decoder on the fitted motors. The case labels do not give CPR.
// Enter counts per physical output revolution for RPM, and per loaded metre for travel.
constexpr float leftCountsPerOutputRev = 0.0f;
constexpr float rightCountsPerOutputRev = 0.0f;
constexpr bool leftRpmCalibrated = leftCountsPerOutputRev >= 4;
constexpr bool rightRpmCalibrated = rightCountsPerOutputRev >= 4;
constexpr float leftCountsPerMetre = 0.0f;
constexpr float rightCountsPerMetre = 0.0f;
constexpr int autoLeftForwardSign = 0;  // -1 or +1 after observing physical forward travel.
constexpr int autoRightForwardSign = 0;
constexpr int clockwiseGyroSign = 0;    // Verify; body Z up normally yields -1.
constexpr float gyroScale = 1.0f;       // Measured physical turn / integrated IMU turn.
constexpr bool encoderDirectionsCalibrated =
    (autoLeftForwardSign == -1 || autoLeftForwardSign == 1) &&
    (autoRightForwardSign == -1 || autoRightForwardSign == 1);
constexpr bool distanceCalibrationValid = leftCountsPerMetre >= 100 && rightCountsPerMetre >= 100 &&
    encoderDirectionsCalibrated;
static_assert(!voiceDistancesCalibrated || (imuEnabled && distanceCalibrationValid &&
              (clockwiseGyroSign == -1 || clockwiseGyroSign == 1) &&
              gyroScale >= 0.5f && gyroScale <= 2.0f), "Automatic-drive calibration is incomplete");
static_assert(!thermalGasRetreatEnabled ||
              (voiceDistancesCalibrated && bmeEnabled && amgEnabled &&
               retreatSpeedLimitMps > 0.02f && retreatSpeedLimitMps <= 0.30f),
              "Retreat needs a commissioned closed-loop drive and both sensors");

// Builder's reported track geometry, for bench planning only. A full 450 mm
// belt and 55 pitches give an inferred pitch, not a loaded distance calibration.
constexpr float measuredBeltLengthMm = 450.0f;
constexpr int beltTeeth = 55;
constexpr int driveSprocketTeeth = 20;
constexpr float driveSprocketOutsideDiameterMm = 55.0f;
constexpr float estimatedBeltAdvanceMm = measuredBeltLengthMm * driveSprocketTeeth / beltTeeth;
// Seller PH2.0 Hall board: 11 PPR at the motor shaft. If this is the
// period count of either channel, each motor-shaft revolution gives 44 x4
// transitions. Output counts also depend on the unverified gearbox ratio.
constexpr unsigned reportedMotorShaftPpr = 11;
constexpr unsigned nominalMotorShaftX4 = 4 * reportedMotorShaftPpr;

// Optional per-surface pivot check using signed, calibrated track travel.
// Use repeated externally measured turns to set these independently.
constexpr float clockwiseEffectiveWidthM = 0.0f;
constexpr float counterclockwiseEffectiveWidthM = 0.0f;
constexpr float turnAgreementToleranceDeg = 18.0f;
constexpr uint32_t turnDisagreementMs = 300;
static_assert(clockwiseEffectiveWidthM >= 0 && counterclockwiseEffectiveWidthM >= 0,
              "Turn effective widths must be positive measured values or zero");

constexpr float distanceToleranceM = 0.025f; // Software target band, verify on the floor.
constexpr float turnToleranceDeg = 3.0f;     // Software target band, verify on the floor.
constexpr float autoMinCommand = 10.0f;      // v2.3's logical threshold, 128 raw PWM.
constexpr float autoMaxCommand = 22.0f;
constexpr float autoRampCommandPerSecond = 30.0f;
constexpr float autoCoastLookaheadS = 0.15f;
constexpr uint32_t autoTimeoutMs = 14000;
constexpr uint32_t autoStallMs = 650;
} // namespace rover24

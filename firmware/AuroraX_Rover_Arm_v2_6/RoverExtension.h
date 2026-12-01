#pragma once

#include "AuroraExtension.h"
#include "AuroraDiagnostics.h"
#include "AuroraRetreat.h"
#include "RoverSensors.h"
#include "RetreatDetector.h"

namespace rover24 {

enum Fault : uint8_t {
  NoFault = 0, CalibrationRequired, ControlUnavailable, SensorUnavailable = 4,
  EncoderStall, MotionTimeout, ManualOverride, UnsafeAngle, Overshoot, LightDisabled,
  TurnDisagreement, RetreatOverspeed
};

class Extension {
public:
  void begin() {
    if (headlightsEnabled) {
      pinMode(headlightGate, OUTPUT);
      digitalWrite(headlightGate, LOW);
    }
    ready_ = udp_.begin(ax24::RoverPort) != 0;
    sensors_.begin();
  }

  void serviceBeforeDrive(uint32_t now) {
    if (!legacyFresh(now)) {
      if (active()) abort(ax24::Fault, ControlUnavailable, now);
      retreatArmed_ = false;
    } else if (controllerIP != peer_) {
      if (active()) abort(ax24::Fault, ControlUnavailable, now);
      peer_ = controllerIP;
      session_ = lastId_ = 0;
      operatorEnabled_ = false;
      resetRetreatLease();
    }
    if (thermalGasRetreatEnabled) {
      // Read every accepted control frame, before any motion or sensor tick.
      if (!retreatParked(now)) {
        retreatArmed_ = false;
        restObserved_ = false;
      } else if (!restObserved_) {
        restObserved_ = true;
        restSince_ = now;
      }
    }
    if (ready_) poll(now);
    monitorRetreat(now);
    if (active()) step(now);
    sensors_.stationary(!active() &&
                        fabsf(lastMotorLeft) < 0.1f && fabsf(lastMotorRight) < 0.1f &&
                        wheelsNearlyStill());
  }

  bool permitManual(const ControlPacket &packet, uint32_t now) {
    if (active()) {
      if (!packet.imuOK || !packet.driveReady)
        abort(ax24::Fault, ControlUnavailable, now);
      else if (!neutral(packet))
        abort(ax24::Fault, ManualOverride, now);
      return false;
    }
    if (!neutralRequired_) return true;
    releaseOnNeutral(packet, now);
    stopMotors();
    return false;
  }

  void serviceTelemetry(uint32_t now) {
    if (!ready_ || !legacyFresh(now) || now - publishedAt_ < 100) return;
    publishedAt_ = now;
    SensorData reading;
    sensors_.snapshot(reading);
    now = millis();

    ax24::TelemetryPacket packet{};
    packet.sequence = ++sequence_;
    packet.session = session_;
    packet.id = lastId_;
    packet.motion = state_;
    packet.fault = fault_;
    if (reading.imu.fresh(now)) {
      packet.status |= ax24::Imu;
      packet.rollCd = centi(reading.imu.roll);
      packet.pitchCd = centi(reading.imu.pitch);
      packet.yawCd = centi(reading.imu.yaw);
      if (voiceDistancesCalibrated && motorPwmReady && leftEncoderSeen &&
          rightEncoderSeen && lastCommand.imuOK && lastCommand.driveReady &&
          !neutralRequired_ && fabsf(reading.imu.roll) <= 20.0f && fabsf(reading.imu.pitch) <= 20.0f)
        packet.status |= ax24::AutoReady;
    }
    if (reading.environmentFresh(now)) {
      packet.status |= ax24::Environment;
      packet.tempC100 = centi(reading.temperature);
      packet.humidity100 = uint16_t(lroundf(reading.humidity * 100.0f));
      packet.gasOhm = reading.gasValid ? reading.resistance : 0;
    }
    if (reading.thermalFresh(now)) {
      packet.status |= ax24::Thermal;
      for (size_t i = 0; i < 64; ++i) packet.thermalC100[i] = reading.thermalCenti[i];
    }
    packet.gpsAgeMs = UINT16_MAX;
    if (reading.gps.fresh(now)) {
      packet.status |= ax24::Gps;
      packet.latE7 = reading.gps.latitudeE7;
      packet.lonE7 = reading.gps.longitudeE7;
      packet.gpsAgeMs = uint16_t(now - reading.gps.fixAt);
    }
    if (lights_) packet.status |= ax24::Lights;
    if (thermalGasRetreatEnabled) packet.status |= ax26::RetreatHardware;
    if (retreatCanStart(now) && detector_.ready() && !active())
      packet.status |= ax26::RetreatReady;
    if (retreatArmed_) packet.status |= ax26::RetreatArmed;
    if (detector_.alert()) packet.status |= ax26::RetreatAlert;
    if (reflexMove_) packet.status |= ax26::RetreatMoving;
    packet.status |= retreatResult_;
    ax24::seal(packet);
    if (udp_.beginPacket(controllerIP, ax24::ControllerPort)) {
      udp_.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
      udp_.endPacket();
    }
    if (session_ && now - diagnosticsAt_ >= 300) {
      diagnosticsAt_ = now;
      sendDiagnostics(reading, now);
    }
  }

  void serialStop(uint32_t now) {
    abort(ax24::Stopped, NoFault, now);
    retreatArmed_ = false;
    state_ = ax24::Stopped;
    fault_ = NoFault;
  }

  bool automationEngaged() const { return active() || retreatArmed_; }

private:
  bool retreatParked(uint32_t now) const {
    return !active() && legacyFresh(now) && motorPwmReady &&
      lastCommand.imuOK && lastCommand.driveReady && !neutralRequired_ &&
      neutral(lastCommand) && leftEncoderSeen && rightEncoderSeen && wheelsNearlyStill() &&
      fabsf(lastMotorLeft) < 0.1f && fabsf(lastMotorRight) < 0.1f;
  }

  bool retreatCanStart(uint32_t now) {
    if (!restObserved_ || now - restSince_ < 250 || !retreatParked(now)) return false;
    const ImuReading imu = sensors_.attitude();
    return imu.fresh(millis()) && fabsf(imu.roll) <= 20.0f &&
           fabsf(imu.pitch) <= 20.0f && fabsf(imu.yawRate) <= 5.0f;
  }

  void resetRetreatLease() {
    retreatArmed_ = leaseSeen_ = restObserved_ = false;
    retreatLease_ = leaseSequence_ = 0;
  }

  void acceptRetreat(const ax26::LeasePacket &packet, uint32_t now) {
    if (!thermalGasRetreatEnabled || session_ != packet.session) return;
    if (leaseSeen_ && !ax24::newer(packet.sequence, leaseSequence_)) return;
    leaseSeen_ = true;
    leaseSequence_ = packet.sequence;
    if (retreatLease_ && packet.lease != retreatLease_ &&
        !ax24::newer(packet.lease, retreatLease_)) return;
    if (!packet.enabled) {
      retreatLease_ = packet.lease;
      retreatArmed_ = false;
      if (reflexMove_) abort(ax24::Stopped, NoFault, now);
      return;
    }
    if (packet.lease == retreatLease_) {
      if ((reflexMove_ || retreatArmed_) && now - leaseAt_ > ax26::LeaseTimeoutMs) {
        retreatArmed_ = false;
        if (reflexMove_) abort(ax24::Fault, ControlUnavailable, now);
        return;
      }
      leaseAt_ = now;
      return; // Refresh only. An expired, consumed or cancelled lease cannot restart.
    }

    retreatLease_ = packet.lease;
    if (active() || !detector_.ready() || !retreatCanStart(now)) {
      retreatArmed_ = false;
      if (reflexMove_) abort(ax24::Fault, ControlUnavailable, now);
      return;
    }
    retreatArmed_ = true;
    retreatResult_ = 0;
    armedAt_ = leaseAt_ = now;
  }

  void monitorRetreat(uint32_t now) {
    if (!amgEnabled || !bmeEnabled || now - detectorAt_ < 50) return;
    detectorAt_ = now;
    SensorData reading;
    sensors_.snapshot(reading);
    const uint32_t sampledNow = millis();
    detector_.update(sampledNow, reading.thermalFresh(sampledNow), reading.thermalAt,
      reading.thermalCenti, reading.environmentValid && reading.gasValid &&
      sampledNow - reading.environmentAt <= RetreatDetector::GasStaleMs,
      reading.environmentAt, reading.resistance, reading.temperature,
      !active() && fabsf(lastMotorLeft) < 0.1f && fabsf(lastMotorRight) < 0.1f && wheelsNearlyStill());
    if (retreatResult_ && detector_.ready() && now - retreatResultAt_ >= 3000)
      retreatResult_ = 0;
    if (!retreatArmed_) return;
    if (now - leaseAt_ > ax26::LeaseTimeoutMs || now - armedAt_ >= ax26::ArmWindowMs ||
        active() || !detector_.usable() || !retreatCanStart(now)) {
      retreatArmed_ = false;
      return;
    }
    if (!detector_.alert()) return;
    retreatArmed_ = false;
    beginMotion(ax24::Reverse, sensors_.attitude(), now);
    reflexMove_ = true;
    if (consoleReady()) AX_LOG.println("REFLEX START -> REVERSE TARGET 1.00 M");
  }

  void sendDiagnostics(const SensorData &reading, uint32_t now) {
    ax25::DiagnosticsPacket packet{};
    packet.sequence = ++diagnosticSequence_;
    packet.session = session_;
    if (reading.pressureFresh(now)) {
      packet.status |= ax25::Pressure;
      packet.pressurePa = reading.pressurePa;
    }
    const GpsReading &gps = reading.gps;
    if (gps.fresh(now)) {
      packet.status |= ax25::GpsFix;
      packet.gpsAgeMs = uint16_t(now - gps.fixAt);
      packet.gpsSatellites = gps.satellites;
      packet.gpsQuality = gps.quality;
      if (gps.hdopValid) {
        packet.status |= ax25::GpsHdop;
        packet.gpsHdop100 = gps.hdop100;
      }
      if (gps.altitudeValid) {
        packet.status |= ax25::GpsAltitude;
        packet.gpsAltitudeCm = gps.altitudeCm;
      }
      if (gps.courseSpeedFresh(now)) {
        if (gps.speedValid) {
          packet.status |= ax25::GpsSpeed;
          packet.gpsSpeedCms = gps.speedCms;
        }
        if (gps.courseValid) {
          packet.status |= ax25::GpsCourse;
          packet.gpsCourseCd = gps.courseCd;
        }
      }
    }
    if (leftEncoderSeen && rightEncoderSeen) {
      packet.status |= ax25::EncodersSeen;
      if (encoderDirectionsCalibrated) {
        packet.status |= ax25::EncoderDirection;
        if (autoLeftForwardSign < 0) packet.status |= ax25::LeftEncoderReversed;
        if (autoRightForwardSign < 0) packet.status |= ax25::RightEncoderReversed;
      }
      if (distanceCalibrationValid) {
        packet.status |= ax25::DriveSpeed;
        packet.driveSpeedCms = centi(driveSpeed());
      }
    }
    if (leftRpmCalibrated && leftEncoderSeen) packet.status |= ax25::LeftRpmCalibrated;
    if (rightRpmCalibrated && rightEncoderSeen) packet.status |= ax25::RightRpmCalibrated;
    if ((packet.status & ax25::LeftRpmCalibrated) && (packet.status & ax25::RightRpmCalibrated))
      packet.status |= ax25::EncoderRpm;
    ax25::seal(packet);
    if (udp_.beginPacket(controllerIP, ax24::ControllerPort)) {
      udp_.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
      udp_.endPacket();
    }
  }

  static int16_t centi(float value) {
    return int16_t(lroundf(constrain(value * 100.0f, -32768.0f, 32767.0f)));
  }

  static bool legacyFresh(uint32_t now) {
    return controllerConnected && now - lastValidPacket <= FAILSAFE_MS;
  }

  static bool neutral(const ControlPacket &p) {
    const int32_t roll = p.roll10, pitch = p.pitch10;
    return p.forward1000 <= 25 && p.backward1000 <= 25 &&
           p.left1000 <= 25 && p.right1000 <= 25 &&
           abs(roll) <= 80 && abs(pitch) <= 80 && roll * roll + pitch * pitch <= 6400;
  }

  static float deltaCounts(int32_t now, int32_t before) {
    return float(int32_t(uint32_t(now) - uint32_t(before)));
  }

  static float driveSpeed() {
    if (!distanceCalibrationValid) return 0;
    return 0.5f * (leftEncoderCPS * autoLeftForwardSign / leftCountsPerMetre +
                   rightEncoderCPS * autoRightForwardSign / rightCountsPerMetre);
  }

  static bool wheelsNearlyStill() {
    if (!distanceCalibrationValid)
      return fabsf(leftEncoderCPS) < 15.0f && fabsf(rightEncoderCPS) < 15.0f;
    return fabsf(leftEncoderCPS) / leftCountsPerMetre < 0.02f &&
           fabsf(rightEncoderCPS) / rightCountsPerMetre < 0.02f;
  }

  bool active() const { return automaticCommand_ != ax24::None; }

  void poll(uint32_t now) {
    for (int i = 0; i < 6; ++i) {
      const int length = udp_.parsePacket();
      if (length <= 0) return;
      if (!legacyFresh(now) || udp_.remoteIP() != controllerIP ||
          udp_.remotePort() != ax24::ControllerPort) {
        udp_.clear();
        continue;
      }
      if (length == int(sizeof(ax26::LeasePacket))) {
        ax26::LeasePacket lease{};
        if (udp_.read(reinterpret_cast<uint8_t *>(&lease), sizeof(lease)) == length &&
            ax26::valid(lease)) acceptRetreat(lease, now);
        continue;
      }
      if (length != int(sizeof(ax24::CommandPacket))) {
        udp_.clear();
        continue;
      }
      ax24::CommandPacket command{};
      if (udp_.read(reinterpret_cast<uint8_t *>(&command), sizeof(command)) == int(sizeof(command)) &&
          ax24::valid(command))
        accept(command, now);
    }
  }

  void accept(const ax24::CommandPacket &packet, uint32_t now) {
    if (session_ != packet.session) {
      if (active()) abort(ax24::Stopped, ControlUnavailable, now);
      session_ = packet.session;
      lastId_ = 0;
      resetRetreatLease();
    }
    lastAuxAt_ = now;
    operatorEnabled_ = (packet.flags & ax24::EnableAuto) != 0;
    if (packet.command == ax24::None) return;
    if (lastId_ && !ax24::newer(packet.id, lastId_)) return;
    if (active() && packet.command != ax24::Stop) return;
    lastId_ = packet.id;

    switch (packet.command) {
      case ax24::Stop:
        serialStop(now);
        return;
      case ax24::LightsOn:
      case ax24::LightsOff:
        if (!headlightsEnabled) {
          state_ = ax24::Rejected;
          fault_ = LightDisabled;
        } else {
          lights_ = packet.command == ax24::LightsOn;
          digitalWrite(headlightGate, lights_ ? HIGH : LOW);
          state_ = ax24::Complete;
          fault_ = NoFault;
        }
        return;
      default:
        start(packet, now);
        return;
    }
  }

  void start(const ax24::CommandPacket &packet, uint32_t now) {
    state_ = ax24::Rejected;
    if (!voiceDistancesCalibrated) { fault_ = CalibrationRequired; return; }
    if (!(packet.flags & ax24::EnableAuto) || !motorPwmReady ||
        !lastCommand.imuOK || !lastCommand.driveReady || neutralRequired_ ||
        !leftEncoderSeen || !rightEncoderSeen || !neutral(lastCommand) || !wheelsNearlyStill()) {
      fault_ = ControlUnavailable;
      return;
    }

    const ImuReading imu = sensors_.attitude();
    if (!imu.fresh(millis()) || fabsf(imu.yawRate) > 5.0f) {
      fault_ = SensorUnavailable;
      return;
    }
    if (fabsf(imu.roll) > 20.0f || fabsf(imu.pitch) > 20.0f) { fault_ = UnsafeAngle; return; }

    retreatArmed_ = false;
    beginMotion(packet.command, imu, now);
    fault_ = NoFault;
    state_ = ax24::Running;
  }

  void beginMotion(uint8_t command, const ImuReading &imu, uint32_t now) {
    stopMotors();
    readEncoderCounts(originLeft_, originRight_);
    previousLeft_ = originLeft_;
    previousRight_ = originRight_;
    originYaw_ = imu.yaw;
    leftMovedAt_ = rightMovedAt_ = startedAt_ = now;
    stepAt_ = now;
    settledSince_ = 0;
    turnMismatchSince_ = 0;
    automaticCommand_ = command;
  }

  void abort(uint8_t motion, Fault why, uint32_t now) {
    stopMotors();
    automaticCommand_ = ax24::None;
    if (reflexMove_) {
      retreatResult_ = motion == ax24::Complete ? ax26::RetreatDone : ax26::RetreatFailed;
      retreatResultAt_ = now;
      reflexMove_ = false;
      if (consoleReady()) AX_LOG.printf("REFLEX status=%u reason=%u\n", unsigned(motion), unsigned(why));
    } else {
      state_ = motion;
      fault_ = why;
    }
    neutralRequired_ = true;
    neutralTiming_ = false;
    neutralAt_ = now;
  }

  void releaseOnNeutral(const ControlPacket &p, uint32_t now) {
    if (!p.imuOK || !p.driveReady || !neutral(p)) {
      neutralTiming_ = false;
      return;
    }
    if (!neutralTiming_) {
      neutralAt_ = now;
      neutralTiming_ = true;
    }
    if (now - neutralAt_ >= 250) neutralRequired_ = false;
  }

  static void writeAutomatic(float left, float right) {
    writeMotorPair(AN1, AN2, left, LEFT_MOTOR_SIGN, LEFT_MIN_PWM, lastLeftPWM);
    writeMotorPair(BN1, BN2, right, RIGHT_MOTOR_SIGN, RIGHT_MIN_PWM, lastRightPWM);
    lastMotorLeft = left;
    lastMotorRight = right;
    lastThrottle = (left + right) * 0.5f;
    lastSteering = (right - left) * 0.5f;
    lastBalanceTrim = 0;
  }

  void step(uint32_t now) {
    const bool authorized = reflexMove_ ? now - leaseAt_ <= ax26::LeaseTimeoutMs
      : operatorEnabled_ && now - lastAuxAt_ <= 350;
    if (!legacyFresh(now) || !authorized || !neutral(lastCommand) ||
        !lastCommand.imuOK || !lastCommand.driveReady || !motorPwmReady) {
      abort(ax24::Fault, ControlUnavailable, now);
      return;
    }
    if (reflexMove_ && !detector_.usable()) {
      abort(ax24::Fault, SensorUnavailable, now);
      return;
    }
    if (now - startedAt_ > autoTimeoutMs || now - stepAt_ > 150) {
      abort(ax24::Fault, MotionTimeout, now);
      return;
    }
    const uint32_t elapsed = now - stepAt_;
    if (elapsed < 25) return;
    stepAt_ = now;
    const float dt = min(elapsed, uint32_t(50)) * 0.001f;

    const ImuReading imu = sensors_.attitude();
    if (!imu.fresh(millis())) { abort(ax24::Fault, SensorUnavailable, now); return; }
    if (fabsf(imu.roll) > 27.0f || fabsf(imu.pitch) > 27.0f) {
      abort(ax24::Fault, UnsafeAngle, now);
      return;
    }

    int32_t leftCount, rightCount;
    readEncoderCounts(leftCount, rightCount);
    if (leftCount != previousLeft_) leftMovedAt_ = now;
    if (rightCount != previousRight_) rightMovedAt_ = now;
    previousLeft_ = leftCount;
    previousRight_ = rightCount;
    const float yawTravel = remainderf(imu.yaw - originYaw_, 360.0f);
    const float left = deltaCounts(leftCount, originLeft_) * autoLeftForwardSign / leftCountsPerMetre;
    const float right = deltaCounts(rightCount, originRight_) * autoRightForwardSign / rightCountsPerMetre;
    if (reflexMove_ &&
        (fabsf(leftEncoderCPS) / leftCountsPerMetre > retreatSpeedLimitMps ||
         fabsf(rightEncoderCPS) / rightCountsPerMetre > retreatSpeedLimitMps)) {
      abort(ax24::Fault, RetreatOverspeed, now);
      return;
    }
    if (automaticCommand_ == ax24::Right || automaticCommand_ == ax24::Left) {
      const float direction = automaticCommand_ == ax24::Right ? 1.0f : -1.0f;
      const float remaining = 90.0f - direction * yawTravel;
      const float closingRate = direction * imu.yawRate;
      const float effectiveWidth = direction > 0 ? clockwiseEffectiveWidthM
                                                : counterclockwiseEffectiveWidthM;
      const float encoderYaw = effectiveWidth > 0 ? (left - right) / effectiveWidth * RAD_TO_DEG : 0;
      const bool inconsistent = effectiveWidth > 0 &&
          fmaxf(fabsf(yawTravel), fabsf(encoderYaw)) >= 20.0f &&
          fabsf(yawTravel - encoderYaw) > turnAgreementToleranceDeg;
      if (inconsistent) {
        if (!turnMismatchSince_) turnMismatchSince_ = now;
        if (remaining <= turnToleranceDeg || now - turnMismatchSince_ >= turnDisagreementMs) {
          abort(ax24::Fault, TurnDisagreement, now);
          return;
        }
      } else turnMismatchSince_ = 0;
      if (remaining > 105.0f || remaining < -turnToleranceDeg ||
          direction * left < -0.06f || -direction * right < -0.06f) {
        abort(ax24::Fault, Overshoot, now);
      } else if (remaining <= turnToleranceDeg) {
        settle(now, imu.yawRate);
      } else if (closingRate > 5.0f && remaining <= turnToleranceDeg + min(closingRate * autoCoastLookaheadS, 5.0f)) {
        coast(now);
      } else {
        const float effort = constrain(remaining * 0.25f - max(closingRate, 0.0f) * 0.08f,
                                       autoMinCommand, autoMaxCommand);
        runWheels(now, direction * effort, -direction * effort, dt);
      }
      return;
    }

    // Both counts/metre values come from the original v2.3 x4 decoder.
    const float direction = automaticCommand_ == ax24::Forward ? 1.0f : -1.0f;
    const float remaining = 1.0f - direction * (left + right) * 0.5f;
    const float closingSpeed = direction * driveSpeed();
    if (direction * left < -0.08f || direction * right < -0.08f ||
        remaining > 1.10f || remaining < -distanceToleranceM || fabsf(yawTravel) > 30.0f) {
      abort(ax24::Fault, Overshoot, now);
    } else if (remaining <= distanceToleranceM) {
      settle(now, imu.yawRate);
    } else if (closingSpeed > 0.025f && remaining <= distanceToleranceM + min(closingSpeed * autoCoastLookaheadS, 0.05f)) {
      coast(now);
    } else {
      const float upper = reflexMove_ ? 14.0f : autoMaxCommand;
      const float effort = constrain(remaining * 26.0f, autoMinCommand, upper);
      const float trim = constrain(-yawTravel * 0.26f + (right - left) * 18.0f, -4.0f, 4.0f);
      const float l = constrain(effort + direction * trim, autoMinCommand, upper);
      const float r = constrain(effort - direction * trim, autoMinCommand, upper);
      runWheels(now, direction * l, direction * r, dt);
    }
  }

  static float ramp(float target, float previous, float dt) {
    const float signedMinimum = target > 0 ? autoMinCommand : -autoMinCommand;
    if (fabsf(previous) < autoMinCommand) return signedMinimum;
    return stepToward(previous, target, autoRampCommandPerSecond * dt);
  }

  void runWheels(uint32_t now, float left, float right, float dt) {
    settledSince_ = 0;
    if (now - leftMovedAt_ > autoStallMs || now - rightMovedAt_ > autoStallMs) {
      abort(ax24::Fault, EncoderStall, now);
      return;
    }
    writeAutomatic(ramp(left, lastMotorLeft, dt), ramp(right, lastMotorRight, dt));
  }

  void coast(uint32_t now) {
    settledSince_ = 0;
    stopMotors();
    leftMovedAt_ = rightMovedAt_ = now;
  }

  void settle(uint32_t now, float yawRate) {
    stopMotors();
    leftMovedAt_ = rightMovedAt_ = now;
    if (fabsf(yawRate) > 5.0f || !wheelsNearlyStill()) {
      settledSince_ = 0;
      return;
    }
    if (!settledSince_) settledSince_ = now;
    if (now - settledSince_ >= 150) {
      if (reflexMove_) {
        abort(ax24::Complete, NoFault, now);
        return;
      }
      automaticCommand_ = ax24::None;
      state_ = ax24::Complete;
      fault_ = NoFault;
    }
  }

  SensorTask sensors_;
  RetreatDetector detector_;
  WiFiUDP udp_;
  IPAddress peer_;
  uint32_t session_ = 0, lastId_ = 0, sequence_ = 0, publishedAt_ = 0, lastAuxAt_ = 0;
  uint32_t diagnosticSequence_ = 0, diagnosticsAt_ = 0;
  uint32_t startedAt_ = 0, stepAt_ = 0, leftMovedAt_ = 0, rightMovedAt_ = 0;
  uint32_t settledSince_ = 0, neutralAt_ = 0, turnMismatchSince_ = 0;
  int32_t originLeft_ = 0, originRight_ = 0, previousLeft_ = 0, previousRight_ = 0;
  float originYaw_ = 0;
  uint32_t retreatLease_ = 0, leaseSequence_ = 0, leaseAt_ = 0, armedAt_ = 0, detectorAt_ = 0;
  uint32_t retreatResultAt_ = 0, restSince_ = 0;
  uint16_t retreatResult_ = 0;
  uint8_t state_ = ax24::Idle, automaticCommand_ = ax24::None;
  Fault fault_ = NoFault;
  bool ready_ = false, lights_ = false, neutralRequired_ = false, neutralTiming_ = false;
  bool operatorEnabled_ = false;
  bool retreatArmed_ = false, reflexMove_ = false, leaseSeen_ = false, restObserved_ = false;
};

} // namespace rover24

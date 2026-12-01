#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include "AuroraExtension.h"
#include "AuroraDiagnostics.h"
#include "AuroraRetreat.h"

namespace ax24ctrl {

#ifndef AURORA_ENV_SCREEN
#define AURORA_ENV_SCREEN 1
#endif
#ifndef AURORA_BIG_SCREEN
#define AURORA_BIG_SCREEN 1
#endif
#ifndef AURORA_CI1302
#define AURORA_CI1302 1
#endif

// Momentary: short release switches view, long release requests a retreat lease.
// Latching: switches view on either edge, use H for retreat instead.
#ifndef AURORA_VIEW_LATCHING
#define AURORA_VIEW_LATCHING 0
#endif

constexpr int EnvCs = 38, BigCs = 40, ExtraDc = 39, ViewPin = 1, VoiceRx = 47;
constexpr uint32_t ExtensionTimeoutMs = 500, VoiceWindowMs = 15000;
constexpr uint32_t DiagnosticsTimeoutMs = 1100;
constexpr uint32_t VoiceHeartbeatMs = 70, VoiceAckTimeoutMs = 900;
const IPAddress RoverIp(192, 168, 4, 1);

struct Snapshot {
  ax24::TelemetryPacket telemetry{};
  ax25::DiagnosticsPacket diagnostics{};
  uint32_t receivedAt = 0;
  uint32_t diagnosticsAt = 0;
  bool received = false;
  bool diagnosticsReceived = false;
  bool awake = false;
  bool permission = false;
  bool voiceMotion = false;
  bool retreatRequested = false;
  bool manualStop = false;
  bool thermalView = true;
};

class VoiceParser {
 public:
  enum Event : uint8_t { NoEvent = 0, Wake = 1, Close = 2 };
  uint8_t add(uint8_t value, uint32_t now) {
    if (count_ && now - lastByte_ > 100) count_ = 0;
    lastByte_ = now;
    if (count_ == 0) {
      if (value == 0xAA) frame_[count_++] = value;
      return NoEvent;
    }
    if (count_ == 1 && value != 0x55) {
      count_ = value == 0xAA ? 1 : 0;
      return NoEvent;
    }
    frame_[count_++] = value;
    if (count_ < sizeof(frame_)) return NoEvent;
    count_ = value == 0xAA ? 1 : 0;
    if (value != 0xFB) return NoEvent;
    const uint8_t type = frame_[2], command = frame_[3];
    if (type == 0x03 && command == 0) return Wake;
    if ((type == 0x02 && command == 0) || (type == 0 && command == 0x87)) return Close;
    if (type == 0 && command >= ax24::Forward && command <= ax24::LightsOff) return command;
    return NoEvent;
  }
 private:
  uint8_t frame_[5]{};
  uint8_t count_ = 0;
  uint32_t lastByte_ = 0;
};

class ExtensionLink {
 public:
  void begin() {
    session_ = esp_random();
    if (session_ == 0) session_ = 1;
#if AURORA_BIG_SCREEN
    pinMode(ViewPin, INPUT_PULLUP);
    viewCandidate_ = viewDown_ = digitalRead(ViewPin) == LOW;
    viewChangedAt_ = millis();
#endif
#if AURORA_CI1302
    Serial1.begin(115200, SERIAL_8N1, VoiceRx, -1);
#endif
  }

  void operatorAction(char request, uint32_t now, bool neutral) {
    if (request == 's') stop(now);
    if (request == 'r' && neutral && !state_.voiceMotion) state_.manualStop = false;
    if (request == 'a' && neutral && state_.awake && state_.received &&
        (state_.telemetry.status & ax24::AutoReady)) {
      state_.permission = true;
      state_.manualStop = false;
    }
  }

  void stop(uint32_t now) {
    cancelRetreat(now);
    state_.permission = false;
    state_.voiceMotion = false;
    state_.manualStop = true;
    queue(ax24::Stop, now);
  }

  void step(uint32_t now, bool wifi, bool legacy, bool neutral,
            bool bothButtons, char request) {
#if AURORA_BIG_SCREEN
    const bool pressed = digitalRead(ViewPin) == LOW;
    if (pressed != viewCandidate_) {
      viewCandidate_ = pressed;
      viewChangedAt_ = now;
    }
    if (viewCandidate_ != viewDown_ && now - viewChangedAt_ >= 35) {
      viewDown_ = viewCandidate_;
      if (AURORA_VIEW_LATCHING) state_.thermalView = !state_.thermalView;
      else if (viewDown_) { viewPressedAt_ = now; viewSawPress_ = true; }
      else if (viewSawPress_) {
        viewSawPress_ = false;
        if (now - viewPressedAt_ >= 2000) {
          if (!request) request = 'h';
        } else state_.thermalView = !state_.thermalView;
      }
    }
#endif
    if (wifi) {
      if (!bound_ && (lastBind_ == 0 || now - lastBind_ >= 500)) {
        lastBind_ = now;
        bound_ = udp_.begin(ax24::ControllerPort) == 1;
      }
      if (bound_) receive(now);
    } else {
      if (bound_) udp_.stop();
      bound_ = false;
    }
    if (state_.received && (!wifi || now - state_.receivedAt > ExtensionTimeoutMs))
      state_.received = false;
    if (state_.diagnosticsReceived && (!wifi ||
        now - state_.diagnosticsAt > DiagnosticsTimeoutMs)) state_.diagnosticsReceived = false;
    if (state_.voiceMotion && (!legacy || !neutral || !state_.received ||
          !(state_.telemetry.status & ax24::AutoReady))) stop(now);
    if (state_.awake && now - wakeAt_ >= VoiceWindowMs) close(now);
    if (state_.permission && (!legacy || !state_.received)) state_.permission = false;

    const uint16_t retreatStatus = state_.received ? state_.telemetry.status : 0;
    const bool retreatRunning = (retreatStatus & ax26::RetreatMoving) != 0;
    if (state_.retreatRequested) {
      const bool accepted = (retreatStatus & (ax26::RetreatArmed | ax26::RetreatMoving)) != 0;
      if (accepted) retreatAcknowledged_ = true;
      if (!wifi || !legacy || !neutral || !state_.received || state_.manualStop ||
          state_.voiceMotion || now - retreatAt_ > ax26::OperatorWindowMs ||
          (!accepted && (retreatAcknowledged_ || now - retreatAt_ > 1000)))
        cancelRetreat(now);
    }
    if (request == 'h') {
      if (retreatRunning) stop(now);
      else if (state_.retreatRequested) cancelRetreat(now);
      else if (wifi && legacy && neutral && state_.received && !state_.manualStop &&
               !state_.voiceMotion && pending_ == ax24::None && (retreatStatus & ax26::RetreatReady)) {
        if (++retreatLease_ == 0) ++retreatLease_;
        state_.retreatRequested = true;
        retreatAcknowledged_ = false;
        retreatAt_ = now;
        lastTx_ = now - VoiceHeartbeatMs;
      }
    }
    if (request == 'a' && !legacy) request = 0;
    operatorAction(request, now, neutral);
    if (bothButtons && !chord_) {
      chordSince_ = now;
      chordUsed_ = false;
      if (state_.voiceMotion || retreatRunning || state_.retreatRequested) {
        stop(now);
        chordUsed_ = true;
      }
    }
    if (bothButtons && !chordUsed_ && now - chordSince_ >= 1000) {
      chordUsed_ = true;
      if (legacy) operatorAction('a', now, neutral);
    }
    chord_ = bothButtons;

#if AURORA_CI1302
    for (int i = 0; i < 32 && Serial1.available(); ++i) {
      uint8_t event = voice_.add(static_cast<uint8_t>(Serial1.read()), now);
      if (event == VoiceParser::Wake) {
        state_.awake = true;
        wakeAt_ = now;
      } else if (event == VoiceParser::Close) close(now);
      else if (event == ax24::Stop) {
        stop(now);
      } else if (state_.awake && legacy && state_.received && pending_ == ax24::None) {
        if (event == ax24::LightsOn || event == ax24::LightsOff) queue(event, now);
        if (event >= ax24::Forward && event <= ax24::Right &&
              !retreatRunning && !state_.retreatRequested &&
              state_.permission && neutral && (state_.telemetry.status & ax24::AutoReady)) {
          queue(event, now);
          state_.voiceMotion = true;
          motionAt_ = now;
        }
      }
    }
#endif
    if (pending_ != ax24::None && pending_ != ax24::Stop &&
        now - pendingAt_ > VoiceAckTimeoutMs) {
      if (state_.voiceMotion) stop(now);
      else pending_ = ax24::None;
    }
    if (state_.voiceMotion && now - motionAt_ > 12000) stop(now);
    if (bound_ && now - lastTx_ >= VoiceHeartbeatMs) transmit(now, legacy && neutral);
  }

  const Snapshot &state() const { return state_; }

 private:
  void queue(uint8_t command, uint32_t now) {
    if (pending_ == ax24::Stop && command == ax24::Stop) return;
    if (++id_ == 0) ++id_;
    pending_ = command;
    pendingAt_ = now;
    lastTx_ = now - VoiceHeartbeatMs;
  }

  void cancelRetreat(uint32_t now) {
    if (!state_.retreatRequested) return;
    state_.retreatRequested = false;
    retreatRevokedAt_ = now;
    lastTx_ = now - VoiceHeartbeatMs;
  }

  void close(uint32_t now) {
    if (state_.voiceMotion) stop(now);
    state_.awake = false;
    state_.permission = false;
  }

  void receive(uint32_t now) {
    for (uint8_t i = 0; i < 4; ++i) {
      int size = udp_.parsePacket();
      if (size <= 0) break;
      if (udp_.remoteIP() != RoverIp) {
        udp_.clear();
        continue;
      }
      if (size == sizeof(ax25::DiagnosticsPacket)) {
        ax25::DiagnosticsPacket diagnostics{};
        int received = udp_.read(reinterpret_cast<uint8_t *>(&diagnostics), sizeof(diagnostics));
        if (received != sizeof(diagnostics) || !ax25::valid(diagnostics) ||
            diagnostics.session != session_) continue;
        if (state_.diagnosticsReceived && now - state_.diagnosticsAt <= DiagnosticsTimeoutMs &&
            !ax24::newer(diagnostics.sequence, state_.diagnostics.sequence)) continue;
        state_.diagnostics = diagnostics;
        state_.diagnosticsReceived = true;
        state_.diagnosticsAt = now;
        continue;
      }
      ax24::TelemetryPacket packet{};
      if (size != sizeof(packet)) {
        udp_.clear();
        continue;
      }
      int received = udp_.read(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
      if (received != sizeof(packet) || !ax24::valid(packet) || packet.session != session_)
        continue;
      if (state_.received && now - state_.receivedAt <= ExtensionTimeoutMs &&
          !ax24::newer(packet.sequence, state_.telemetry.sequence)) continue;
      state_.telemetry = packet;
      state_.received = true;
      state_.receivedAt = now;
      if (id_ != 0 && packet.id == id_) {
        bool terminal = packet.motion == ax24::Complete || packet.motion == ax24::Rejected ||
                        packet.motion == ax24::Fault || packet.motion == ax24::Stopped;
        if (!state_.voiceMotion || terminal || packet.motion == ax24::Running)
          pending_ = ax24::None;
        if (state_.voiceMotion && terminal) {
          state_.voiceMotion = false;
          if (packet.motion == ax24::Fault || packet.motion == ax24::Stopped)
            state_.manualStop = true;
        }
      }
    }
  }

  void transmit(uint32_t now, bool permissive) {
    lastTx_ = now;
    ax24::CommandPacket packet{};
    packet.session = session_;
    packet.id = pending_ == ax24::None ? 0 : id_;
    packet.command = pending_;
    packet.flags = state_.permission && state_.awake && permissive ? ax24::EnableAuto : 0;
    ax24::seal(packet);
    if (udp_.beginPacket(RoverIp, ax24::RoverPort)) {
      udp_.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
      udp_.endPacket();
    }
    if (retreatLease_ && (state_.retreatRequested || now - retreatRevokedAt_ <= 700)) {
      ax26::LeasePacket lease{};
      lease.session = session_;
      lease.lease = retreatLease_;
      lease.sequence = ++retreatSequence_;
      lease.enabled = state_.retreatRequested && permissive && !state_.manualStop ? 1 : 0;
      ax26::seal(lease);
      if (udp_.beginPacket(RoverIp, ax24::RoverPort)) {
        udp_.write(reinterpret_cast<const uint8_t *>(&lease), sizeof(lease));
        udp_.endPacket();
      }
    }
  }

  WiFiUDP udp_;
  VoiceParser voice_;
  Snapshot state_;
  uint8_t pending_ = ax24::None;
  uint32_t session_ = 0, id_ = 0, wakeAt_ = 0, motionAt_ = 0;
  uint32_t lastBind_ = 0, lastTx_ = 0, pendingAt_ = 0, chordSince_ = 0;
  uint32_t retreatLease_ = 0, retreatSequence_ = 0, retreatAt_ = 0, retreatRevokedAt_ = 0;
  bool retreatAcknowledged_ = false;
  bool bound_ = false, chord_ = false, chordUsed_ = false;
#if AURORA_BIG_SCREEN
  bool viewCandidate_ = false, viewDown_ = false;
  bool viewSawPress_ = false;
  uint32_t viewChangedAt_ = 0, viewPressedAt_ = 0;
#endif
};

}  // namespace ax24ctrl

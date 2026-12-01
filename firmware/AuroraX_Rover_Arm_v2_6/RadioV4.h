#pragma once

#ifndef AX_USE_RF24
#define AX_USE_RF24 0
#endif

#if AX_USE_RF24

#include <Arduino.h>
#include <RF24.h>
#include <SPI.h>

#include <cstddef>
#include <cstring>
#include <type_traits>

namespace ax24radio {

class RadioV4 {
 public:
  RadioV4(int cePin, int csnPin, uint8_t channel = 76)
      : cePin_(cePin), csnPin_(csnPin), channel_(channel),
        radio_(cePin, csnPin, 4000000) {}

  // Initialize the caller's SPI bus with its reviewed pins before calling begin().
  // A failed radio leaves this transport unavailable for the entire boot.
  bool begin(SPIClass &spi, bool rover) {
    ready_ = false;
    rover_ = rover;
    txInFlight_ = false;
    feedbackPending_ = false;
    haveFeedbackSequence_ = false;
    if (cePin_ < 0 || csnPin_ < 0 || cePin_ == csnPin_ || channel_ > 83) {
      return false;
    }
    if (!radio_.begin(&spi) || !radio_.setDataRate(RF24_250KBPS)) {
      return false;
    }
    radio_.setAddressWidth(5);
    radio_.setChannel(channel_);
    radio_.setPALevel(RF24_PA_LOW);
    radio_.setAutoAck(true);
    radio_.setCRCLength(RF24_CRC_16);
    radio_.enableDynamicPayloads();
    radio_.enableAckPayload();
    // Each retry leaves 1.75 ms for a full ACK payload at 250 kbps.
    radio_.setRetries(6, 2);
    radio_.flush_tx();
    radio_.flush_rx();
    clearInterrupts();
    if (rover_) {
      radio_.openReadingPipe(kRoverPipe, kAddress);
      radio_.startListening();
    } else {
      radio_.openWritingPipe(kAddress);
      radio_.stopListening();
    }
    ready_ = true;
    return true;
  }

  bool ready() const { return ready_; }

  // True means transmission has started. Check takeFeedback() for application ACK.
  template <typename Packet>
  bool sendControl(const Packet &packet) {
    checkControlLayout<Packet>();
    if (!ready_ || rover_ || packet.version != kProtocolVersion || packet.bytes != sizeof(Packet)) {
      return false;
    }
    serviceTx();
    if (txInFlight_) {
      return false;
    }
    uint8_t frame[kFrameBytes]{};
    std::memcpy(frame, &kControlTag, sizeof(kControlTag));
    std::memcpy(frame + sizeof(kControlTag), raw(packet) + kHeaderBytes, sizeof(Packet) - kHeaderBytes);
    clearInterrupts();
    txSequence_ = packet.sequence;
    txStartedMs_ = millis();
    txInFlight_ = radio_.startWrite(frame, sizeof(frame), false);
    if (!txInFlight_) {
      radio_.flush_tx();
    }
    return txInFlight_;
  }

  template <typename Packet>
  bool receiveControl(Packet &packet, uint32_t expectedMagic, uint16_t expectedVersion) {
    checkControlLayout<Packet>();
    if (!ready_ || !rover_ || expectedVersion != kProtocolVersion) {
      return false;
    }
    for (uint8_t i = 0; i < kFifoDepth && radio_.available(); ++i) {
      uint8_t frame[kFrameBytes];
      uint32_t tag = 0;
      if (!readFrame(frame)) {
        continue;
      }
      std::memcpy(&tag, frame, sizeof(tag));
      if (tag != kControlTag) {
        continue;
      }
      packet = {};
      packet.magic = expectedMagic;
      packet.version = expectedVersion;
      packet.bytes = sizeof(Packet);
      std::memcpy(raw(packet) + kHeaderBytes, frame + sizeof(tag), sizeof(Packet) - kHeaderBytes);
      return true;
    }
    return false;
  }

  // Queue after accepting a control packet. The radio transmits this payload
  // with the hardware ACK for a subsequent control packet.
  template <typename Packet>
  bool publishFeedback(const Packet &packet) {
    checkFeedbackLayout<Packet>();
    if (!ready_ || !rover_ || packet.version != kProtocolVersion || packet.bytes != sizeof(Packet)) {
      return false;
    }
    uint8_t frame[kFrameBytes]{};
    std::memcpy(frame, &kFeedbackTag, sizeof(kFeedbackTag));
    std::memcpy(frame + kAckFirstOffset, raw(packet) + kHeaderBytes, kAckFirstBytes);
    std::memcpy(frame + kAckSecondOffset, raw(packet) + kNormalSecondOffset, kAckSecondBytes);
    // Leave the hardware's in-flight ACK alone when its FIFO is full.
    return radio_.writeAckPayload(kRoverPipe, frame, sizeof(frame));
  }

  // The Wi-Fi-only encoder totals and rover clock have no RF representation.
  // Their reconstructed fields are zero and must be shown as unavailable in RF mode.
  template <typename Packet>
  bool takeFeedback(Packet &packet, uint32_t expectedMagic, uint16_t expectedVersion) {
    checkFeedbackLayout<Packet>();
    if (!ready_ || rover_ || expectedVersion != kProtocolVersion) {
      return false;
    }
    serviceTx();
    if (!feedbackPending_) {
      return false;
    }
    feedbackPending_ = false;
    packet = {};
    packet.magic = expectedMagic;
    packet.version = expectedVersion;
    packet.bytes = sizeof(Packet);
    std::memcpy(raw(packet) + kHeaderBytes, feedback_ + kAckFirstOffset, kAckFirstBytes);
    std::memcpy(raw(packet) + kNormalSecondOffset, feedback_ + kAckSecondOffset, kAckSecondBytes);
    return true;
  }

 private:
  static constexpr uint8_t kRoverPipe = 1;
  static constexpr uint8_t kAddress[5] = {'A', 'X', 'V', '4', 'R'};
  static constexpr uint16_t kProtocolVersion = 4;
  static constexpr uint32_t kControlTag = 0x34435841;  // AXC4 on the wire.
  static constexpr uint16_t kFeedbackTag = 0x3446;     // F4 on the wire.
  static constexpr uint8_t kFrameBytes = 32;
  static constexpr uint8_t kFifoDepth = 3;
  static constexpr uint8_t kHeaderBytes = 8;
  static constexpr uint8_t kAckFirstOffset = sizeof(kFeedbackTag);
  static constexpr uint8_t kAckFirstBytes = 16;
  static constexpr uint8_t kAckSecondOffset = kAckFirstOffset + kAckFirstBytes;
  static constexpr uint8_t kAckSecondBytes = 14;
  static constexpr uint8_t kNormalSecondOffset = 32;
  static constexpr uint32_t kTxTimeoutMs = 15;
  static constexpr uint32_t kMaxAckSequenceLag = 6;
  static_assert(kAckSecondOffset + kAckSecondBytes == kFrameBytes,
                "RF feedback must fill one nRF24 payload.");

  template <typename Packet>
  static void checkControlLayout() {
    static_assert(std::is_trivially_copyable<Packet>::value &&
                  sizeof(Packet) == 36 &&
                  offsetof(Packet, magic) == 0 &&
                  offsetof(Packet, version) == 4 &&
                  offsetof(Packet, bytes) == 6 &&
                  offsetof(Packet, sequence) == kHeaderBytes &&
                  offsetof(Packet, driveReady) == 35,
                  "RadioV4 requires the stock packed v4 control format.");
    static_assert(sizeof(kControlTag) + sizeof(Packet) - kHeaderBytes == kFrameBytes,
                  "RF control must fill one nRF24 payload.");
  }

  template <typename Packet>
  static void checkFeedbackLayout() {
    static_assert(std::is_trivially_copyable<Packet>::value &&
                  sizeof(Packet) == 50 &&
                  offsetof(Packet, magic) == 0 &&
                  offsetof(Packet, version) == 4 &&
                  offsetof(Packet, bytes) == 6 &&
                  offsetof(Packet, ackSequence) == kHeaderBytes &&
                  offsetof(Packet, encoderLeftCPS) == 20 &&
                  offsetof(Packet, encoderLeftCount) == kHeaderBytes + kAckFirstBytes &&
                  offsetof(Packet, angle10) == kNormalSecondOffset &&
                  offsetof(Packet, roverMillis) == kNormalSecondOffset + kAckSecondBytes,
                  "RadioV4 requires the stock packed v4 feedback format.");
  }

  template <typename Packet>
  static uint8_t *raw(Packet &packet) {
    return reinterpret_cast<uint8_t *>(&packet);
  }

  template <typename Packet>
  static const uint8_t *raw(const Packet &packet) {
    return reinterpret_cast<const uint8_t *>(&packet);
  }

  bool readFrame(uint8_t (&frame)[kFrameBytes]) {
    const uint8_t bytes = radio_.getDynamicPayloadSize();
    if (bytes == 0 || bytes > kFrameBytes) {
      radio_.flush_rx();
      return false;
    }
    radio_.read(frame, bytes);
    return bytes == kFrameBytes;
  }

  void clearInterrupts() {
    bool sent, failed, received;
    radio_.whatHappened(sent, failed, received);
  }

  void serviceTx() {
    if (!txInFlight_) {
      return;
    }
    bool sent, failed, received;
    radio_.whatHappened(sent, failed, received);
    if (failed || (!sent && millis() - txStartedMs_ >= kTxTimeoutMs)) {
      txInFlight_ = false;
      radio_.flush_tx();
      radio_.flush_rx();
      return;
    }
    if (!sent) {
      return;
    }
    txInFlight_ = false;
    for (uint8_t i = 0; i < kFifoDepth && radio_.available(); ++i) {
      uint8_t frame[kFrameBytes];
      if (!readFrame(frame)) {
        continue;
      }
      uint16_t tag = 0;
      uint32_t ackSequence = 0;
      std::memcpy(&tag, frame, sizeof(tag));
      std::memcpy(&ackSequence, frame + kAckFirstOffset, sizeof(ackSequence));
      if (tag != kFeedbackTag || txSequence_ - ackSequence > kMaxAckSequenceLag) {
        continue;
      }
      const uint32_t delta = ackSequence - feedbackSequence_;
      if (haveFeedbackSequence_ && (delta == 0 || delta >= 0x80000000u)) {
        continue;
      }
      std::memcpy(feedback_, frame, sizeof(feedback_));
      feedbackSequence_ = ackSequence;
      haveFeedbackSequence_ = true;
      feedbackPending_ = true;
    }
  }

  int cePin_;
  int csnPin_;
  uint8_t channel_;
  RF24 radio_;
  bool ready_ = false;
  bool rover_ = false;
  bool txInFlight_ = false;
  bool feedbackPending_ = false;
  bool haveFeedbackSequence_ = false;
  uint32_t txStartedMs_ = 0;
  uint32_t txSequence_ = 0;
  uint32_t feedbackSequence_ = 0;
  uint8_t feedback_[kFrameBytes]{};
};

}  // namespace ax24radio

#endif  // AX_USE_RF24

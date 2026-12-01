#pragma once

#include "AuroraExtension.h"

namespace ax26 {

constexpr uint32_t LeaseMagic = 0x31525841u;
constexpr uint32_t ArmWindowMs = 25000;
constexpr uint32_t OperatorWindowMs = 42000;
constexpr uint32_t LeaseTimeoutMs = 350;

enum RetreatStatus : uint16_t {
  RetreatHardware = 1u << 6,
  RetreatReady = 1u << 7,
  RetreatArmed = 1u << 8,
  RetreatAlert = 1u << 9,
  RetreatMoving = 1u << 10,
  RetreatDone = 1u << 11,
  RetreatFailed = 1u << 12
};

#pragma pack(push, 1)
struct LeasePacket {
  uint32_t magic = LeaseMagic;
  uint32_t session = 0;
  uint32_t lease = 0;
  uint32_t sequence = 0;
  uint8_t enabled = 0;
  uint32_t crc = 0;
};
#pragma pack(pop)

static_assert(sizeof(LeasePacket) == 21 && offsetof(LeasePacket, crc) == 17,
              "Aurora X retreat lease layout");

inline void seal(LeasePacket &packet) {
  packet.crc = ax24::checksum(&packet, offsetof(LeasePacket, crc));
}

inline bool valid(const LeasePacket &packet) {
  return packet.magic == LeaseMagic && packet.session != 0 && packet.lease != 0 &&
    packet.enabled <= 1 && packet.crc == ax24::checksum(&packet, offsetof(LeasePacket, crc));
}

} // namespace ax26

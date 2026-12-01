#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ax24 {

constexpr uint16_t RoverPort = 4212;
constexpr uint16_t ControllerPort = 4213;

enum Command : uint8_t {
  None = 0, Forward = 0x80, Reverse = 0x81, Left = 0x82, Right = 0x83,
  Stop = 0x84, LightsOn = 0x85, LightsOff = 0x86
};

enum CommandFlag : uint8_t { EnableAuto = 1 };

enum Sensor : uint16_t {
  Imu = 1, Environment = 2, Thermal = 4, Gps = 8, Lights = 16, AutoReady = 32
};

enum Motion : uint8_t {
  Idle = 0, Running = 1, Complete = 2, Rejected = 3, Fault = 4, Stopped = 5
};

constexpr uint32_t CommandMagic = 0x31435841u;
constexpr uint32_t TelemetryMagic = 0x31545841u;

// Extension packets use little-endian ESP32 scalar layout. The existing v4
// control and feedback structures are unchanged on their own UDP sockets.
#pragma pack(push, 1)
struct CommandPacket {
  uint32_t magic = CommandMagic;
  uint32_t session = 0;
  uint32_t id = 0;
  uint8_t command = None;
  uint8_t flags = 0;
  uint32_t crc = 0;
};

struct TelemetryPacket {
  uint32_t magic = TelemetryMagic;
  uint32_t sequence = 0;
  uint32_t session = 0;
  uint32_t id = 0;
  uint16_t status = 0;
  uint8_t motion = Idle;
  uint8_t fault = 0;
  int16_t rollCd = 0;
  int16_t pitchCd = 0;
  int16_t yawCd = 0;
  int16_t tempC100 = 0;
  uint16_t humidity100 = 0;
  uint16_t gpsAgeMs = UINT16_MAX;
  uint32_t gasOhm = 0;
  int32_t latE7 = 0;
  int32_t lonE7 = 0;
  int16_t thermalC100[64]{};
  uint32_t crc = 0;
};
#pragma pack(pop)

static_assert(sizeof(CommandPacket) == 18, "Aurora X command packet size");
static_assert(sizeof(TelemetryPacket) == 176, "Aurora X telemetry packet size");
static_assert(offsetof(CommandPacket, crc) == 14, "Aurora X command checksum offset");
static_assert(offsetof(TelemetryPacket, crc) == 172, "Aurora X telemetry checksum offset");

inline uint32_t checksum(const void *data, size_t length) {
  const auto *bytes = static_cast<const uint8_t *>(data);
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < length; ++i) {
    crc ^= bytes[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint32_t mask = 0u - (crc & 1u);
      crc = (crc >> 1) ^ (0xedb88320u & mask);
    }
  }
  return ~crc;
}

inline void seal(CommandPacket &packet) {
  packet.crc = checksum(&packet, offsetof(CommandPacket, crc));
}

inline void seal(TelemetryPacket &packet) {
  packet.crc = checksum(&packet, offsetof(TelemetryPacket, crc));
}

inline bool valid(const CommandPacket &packet) {
  const bool known = packet.command == None ||
      (packet.command >= Forward && packet.command <= LightsOff && packet.id != 0);
  return packet.magic == CommandMagic && packet.session != 0 && known &&
      (packet.flags & ~EnableAuto) == 0 &&
      packet.crc == checksum(&packet, offsetof(CommandPacket, crc));
}

inline bool valid(const TelemetryPacket &packet) {
  return packet.magic == TelemetryMagic && packet.motion <= Stopped &&
      packet.crc == checksum(&packet, offsetof(TelemetryPacket, crc));
}

inline bool newer(uint32_t candidate, uint32_t previous) {
  const uint32_t difference = candidate - previous;
  return difference != 0 && difference < 0x80000000u;
}

}  // namespace ax24

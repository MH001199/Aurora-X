#pragma once

#include "AuroraExtension.h"

namespace ax25 {

// Separate diagnostic datagram on the extension socket. Both older packet
// layouts and the control / watchdog route remain unchanged.
constexpr uint32_t DiagnosticsMagic = 0x35445841u;
enum Status : uint16_t {
  Pressure = 1, GpsFix = 2, GpsCourse = 4, GpsSpeed = 8, GpsAltitude = 16,
  GpsHdop = 32, EncodersSeen = 64, LeftRpmCalibrated = 128, RightRpmCalibrated = 256,
  EncoderRpm = 512, DriveSpeed = 1024, EncoderDirection = 2048,
  LeftEncoderReversed = 4096, RightEncoderReversed = 8192
};
constexpr uint16_t KnownStatus = 0x3FFF;

#pragma pack(push, 1)
struct DiagnosticsPacket {
  uint32_t magic = DiagnosticsMagic;
  uint32_t sequence = 0;
  uint32_t session = 0;
  uint16_t status = 0;
  uint32_t pressurePa = 0;
  uint16_t gpsAgeMs = UINT16_MAX;
  uint8_t gpsSatellites = 0;
  uint8_t gpsQuality = 0;
  uint16_t gpsHdop100 = 0;
  int32_t gpsAltitudeCm = 0; // GPS-reported altitude above mean sea level.
  uint16_t gpsSpeedCms = 0;
  uint16_t gpsCourseCd = 0;  // GPS course over ground in centidegrees true.
  int16_t driveSpeedCms = 0; // Signed encoder-derived chassis speed estimate.
  uint32_t crc = 0;
};
#pragma pack(pop)

static_assert(sizeof(DiagnosticsPacket) == 38, "Aurora X diagnostics packet size");
static_assert(offsetof(DiagnosticsPacket, crc) == 34, "Aurora X diagnostics CRC offset");

inline void seal(DiagnosticsPacket &packet) {
  packet.crc = ax24::checksum(&packet, offsetof(DiagnosticsPacket, crc));
}

inline bool valid(const DiagnosticsPacket &packet) {
  if (packet.magic != DiagnosticsMagic || packet.session == 0 || (packet.status & ~KnownStatus)) return false;
  if ((packet.status & Pressure) && (packet.pressurePa < 30000 || packet.pressurePa > 110000)) return false;
  constexpr uint16_t gpsDetails = GpsHdop | GpsAltitude | GpsSpeed | GpsCourse;
  if ((packet.status & gpsDetails) && !(packet.status & GpsFix)) return false;
  if ((packet.status & GpsFix) && (packet.gpsAgeMs > 3000 || packet.gpsQuality < 1 || packet.gpsQuality > 5))
    return false;
  if ((packet.status & GpsCourse) && packet.gpsCourseCd >= 36000) return false;
  const bool bothRpm = (packet.status & (LeftRpmCalibrated | RightRpmCalibrated)) ==
                       (LeftRpmCalibrated | RightRpmCalibrated);
  if (bool(packet.status & EncoderRpm) != bothRpm) return false;
  if ((packet.status & (LeftEncoderReversed | RightEncoderReversed)) && !(packet.status & EncoderDirection))
    return false;
  if ((packet.status & EncoderDirection) && !(packet.status & EncodersSeen)) return false;
  if ((packet.status & DriveSpeed) && !(packet.status & EncoderDirection)) return false;
  return packet.crc == ax24::checksum(&packet, offsetof(DiagnosticsPacket, crc));
}

} // namespace ax25

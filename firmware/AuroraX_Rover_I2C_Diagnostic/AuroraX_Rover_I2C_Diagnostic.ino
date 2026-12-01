#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select ESP32S3 Dev Module for the Aurora X rover."
#endif

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define DIAG Serial
#else
#define DIAG Serial0
#endif

class RoverI2cDiagnostic {
public:
  void begin() {
    DIAG.begin(115200);
    delay(900);
    armReady_ = Wire.begin(17, 18, 100000);
    sensorReady_ = Wire1.begin(1, 2, 100000);
    if (armReady_) Wire.setTimeOut(30);
    if (sensorReady_) Wire1.setTimeOut(30);
    scanBoth();
  }

  void tick() {
    bool repeat = false, legacy = false;
    while (DIAG.available()) {
      const int c = DIAG.read();
      if (c == 'r' || c == 'R') repeat = true;
      if (c == 'l' || c == 'L') legacy = true;
    }
    if (legacy) scanLegacy();
    if (repeat || millis() - scannedAt_ >= 6000) scanBoth();
    delay(15);
  }

private:
  static constexpr uint8_t firstAddress = 0x08;
  static constexpr uint8_t lastAddress = 0x77;
  static constexpr uint8_t pcaAllCall = 0x70;

  static bool read(TwoWire &bus, uint8_t address, uint8_t reg,
                   uint8_t *out, size_t count) {
    // Select a register, then read it. No register values are written.
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    if (bus.requestFrom(address, count, true) != count) {
      while (bus.available()) bus.read();
      return false;
    }
    for (size_t i = 0; i < count; ++i) out[i] = uint8_t(bus.read());
    return true;
  }

  static bool byteAt(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t &value) {
    return read(bus, address, reg, &value, 1);
  }

  static const char *mpuName(uint8_t id) {
    switch (id) {
      case 0x68: return "MPU6050-compatible";
      case 0x70: return "MPU6500";
      case 0x71: return "MPU9250";
      case 0x73: return "MPU9255";
      default: return nullptr;
    }
  }

  static void printSensor(TwoWire &bus, uint8_t a) {
    if (a == 0x68 || a == 0x69) {
      uint8_t id = 0;
      if (byteAt(bus, a, 0x75, id)) {
        if (const char *name = mpuName(id)) {
          DIAG.printf("%s | WHO_AM_I=0x%02X\n", name, unsigned(id));
          return;
        }
      }
      uint8_t mode = 0, frameRate = 0, temp[2] = {};
      if (byteAt(bus, a, 0x00, mode) && byteAt(bus, a, 0x02, frameRate) &&
          read(bus, a, 0x0E, temp, sizeof(temp)) &&
          (mode == 0x00 || mode == 0x10 || mode == 0x20 || mode == 0x21) &&
          frameRate <= 1 && (temp[1] & 0xF0) == 0) {
        DIAG.printf("possible AMG88xx Grid-EYE (AMG8833 in project) | PCTL=0x%02X FPSC=0x%02X\n",
                    unsigned(mode), unsigned(frameRate));
      } else {
        DIAG.println("unidentified ACK | MPU or Grid-EYE address; isolate devices to verify");
      }
      return;
    }
    if (a == 0x76 || a == 0x77) {
      uint8_t id = 0, variant = 0;
      if (byteAt(bus, a, 0xD0, id)) {
        if (id == 0x61) {
          if (byteAt(bus, a, 0xF0, variant)) {
            const char *name = variant == 1 ? "BME688 / BME68x high-gas variant" :
                               variant == 0 ? "BME68x low-gas variant (e.g. BME680)" :
                                              "Bosch BME68x";
            DIAG.printf("%s | CHIP_ID=0x61 VARIANT=0x%02X\n", name, unsigned(variant));
          } else DIAG.println("Bosch BME68x | CHIP_ID=0x61; variant unavailable");
          return;
        }
        if (id == 0x60) { DIAG.println("BME280 | CHIP_ID=0x60"); return; }
        if (id == 0x58) { DIAG.println("BMP280 | CHIP_ID=0x58"); return; }
        DIAG.printf("unidentified ACK | register 0xD0=0x%02X\n", unsigned(id));
        return;
      }
    }
    DIAG.println("device responds | model unidentified");
  }

  static void scan(TwoWire &bus, bool ready, int sda, int scl, bool armBus) {
    const char *name = sda == 17 ? "Wire - arm bus" :
                       sda == 1 ? "Wire1 - sensor bus" : "Wire1 - historical bench pins";
    DIAG.printf("\n%s | SDA GPIO%d, SCL GPIO%d | 100 kHz\n", name, sda, scl);
    if (!ready) { DIAG.println("I2C begin failed."); return; }
    const bool sdaHigh = gpio_get_level(static_cast<gpio_num_t>(sda)) != 0;
    const bool sclHigh = gpio_get_level(static_cast<gpio_num_t>(scl)) != 0;
    DIAG.printf("Idle SDA=%s SCL=%s\n", sdaHigh ? "HIGH" : "LOW", sclHigh ? "HIGH" : "LOW");
    if (!sdaHigh || !sclHigh) {
      DIAG.println("Bus held LOW. Check wiring and isolate modules with power off.");
      return;
    }

    bool ack[lastAddress + 1] = {};
    bool group[lastAddress + 1] = {};
    uint8_t devices = 0, otherErrors = 0;
    for (uint8_t a = firstAddress; a <= lastAddress; ++a) {
      bus.beginTransmission(a);
      const uint8_t result = bus.endTransmission();
      if (result == 0) { ack[a] = true; ++devices; }
      else if (result != 2) ++otherErrors;
    }

    bool pcaAt40 = false;
    for (uint8_t a = 0x40; a <= lastAddress; ++a) {
      if (!ack[a] || a == pcaAllCall || group[a] ||
          (!armBus && a != 0x40)) continue;
      uint8_t m1, m2, scale, sub1, sub2, sub3, all;
      if (!byteAt(bus, a, 0x00, m1) || !byteAt(bus, a, 0x01, m2) ||
          !byteAt(bus, a, 0xFE, scale) || !byteAt(bus, a, 0x02, sub1) ||
          !byteAt(bus, a, 0x03, sub2) || !byteAt(bus, a, 0x04, sub3) ||
          !byteAt(bus, a, 0x05, all)) continue;
      if ((m2 & 0xE0) != 0 || scale < 3 ||
          sub1 != 0xE2 || sub2 != 0xE4 || sub3 != 0xE8) continue;

      DIAG.printf("  0x%02X  PCA9685-compatible register pattern", unsigned(a));
      DIAG.printf(" | MODE1=0x%02X MODE2=0x%02X PRE_SCALE=0x%02X SLEEP=%u\n",
                  unsigned(m1), unsigned(m2), unsigned(scale), unsigned((m1 >> 4) & 1));
      pcaAt40 |= a == 0x40;
      ack[a] = false;  // This address has already been printed.
      const uint8_t alias = all >> 1;
      if ((m1 & 1) && alias >= firstAddress && alias <= lastAddress &&
          alias != a && ack[alias]) group[alias] = true;
    }

    for (uint8_t a = firstAddress; a <= lastAddress; ++a) {
      if (!ack[a]) continue;
      DIAG.printf("  0x%02X  ", unsigned(a));
      if (group[a]) DIAG.println("PCA9685 All Call alias (same driver can answer twice)");
      else if (a == pcaAllCall)
        DIAG.println("unidentified ACK | PCA9685 All Call or another device (e.g. I2C mux)");
      else if (a == 0x40 && armBus)
        DIAG.println("ACK at firmware address | PCA9685 pattern not confirmed");
      else printSensor(bus, a);
    }
    DIAG.printf("%u responding address(es); %u other I2C errors.\n",
                unsigned(devices), unsigned(otherErrors));
    if (sda == 17) {
      if (pcaAt40) DIAG.println("Arm: PCA9685-compatible response at the firmware address 0x40.");
      else if (ack[0x40]) DIAG.println("Arm: 0x40 responds. Check the chip marking and I2C registers.");
      else DIAG.println("Arm: no ACK at 0x40. Check VCC/GND, GPIO17/18 and address straps.");
    } else if (sda == 1) {
      DIAG.println("v2.6 expects MPU 0x68, Grid-EYE 0x69, BME688 0x77.");
      DIAG.println("Two modules sharing one address produce a single ACK. Test each separately.");
    }
  }

  void scanBoth() {
    DIAG.println("\n=== AURORA X ROVER I2C DIAGNOSTIC ===");
    DIAG.println("All normal 7-bit addresses, 0x08-0x77. No motor or PWM commands.");
    scan(Wire, armReady_, 17, 18, true);
    scan(Wire1, sensorReady_, 1, 2, false);
    DIAG.println("Send r to re-scan, or wait 6 seconds. Send L to check old GPIO8/9.");
    scannedAt_ = millis();
  }

  void scanLegacy() {
    if (sensorReady_) Wire1.end();
    const bool ready = Wire1.begin(8, 9, 100000);
    if (ready) Wire1.setTimeOut(30);
    scan(Wire1, ready, 8, 9, true);
    if (ready) Wire1.end();
    sensorReady_ = Wire1.begin(1, 2, 100000);
    if (sensorReady_) Wire1.setTimeOut(30);
  }

  uint32_t scannedAt_ = 0;
  bool armReady_ = false;
  bool sensorReady_ = false;
};

RoverI2cDiagnostic diagnostic;

void setup() { diagnostic.begin(); }
void loop() { diagnostic.tick(); }

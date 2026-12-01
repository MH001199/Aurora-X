#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BME680.h> // Supplies the Bosch BME68x Sensor API.
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include <cmath>
#include "RoverOptions.h"
#include "RoverImu.h"
#include "RoverGps.h"

namespace rover24 {

struct SensorData {
  ImuReading imu;
  GpsReading gps;
  bool environmentValid = false, pressureValid = false, gasValid = false, thermalValid = false;
  uint32_t environmentAt = 0, pressureAt = 0, thermalAt = 0;
  float temperature = 0, humidity = 0;
  uint32_t resistance = 0, pressurePa = 0;
  int16_t thermalCenti[64]{};

  bool environmentFresh(uint32_t now) const { return environmentValid && now - environmentAt <= 4000; }
  bool pressureFresh(uint32_t now) const { return pressureValid && now - pressureAt <= 4000; }
  bool thermalFresh(uint32_t now) const { return thermalValid && now - thermalAt <= 600; }
};

class SensorTask {
 public:
  void begin() {
    if (!imuEnabled && !bmeEnabled && !amgEnabled && !gpsEnabled) return;
    if (xTaskCreatePinnedToCore(entry, "AuroraSensors", 6144, this, 1, nullptr, 0) != pdPASS)
      Serial.println("Aurora optional sensor task could not start");
  }

  void stationary(bool value) { stationary_.store(value, std::memory_order_relaxed); }

  void snapshot(SensorData &out) {
    portENTER_CRITICAL(&mux_);
    out = published_;
    portEXIT_CRITICAL(&mux_);
  }

  ImuReading attitude() {
    portENTER_CRITICAL(&mux_);
    const ImuReading result = published_.imu;
    portEXIT_CRITICAL(&mux_);
    return result;
  }

 private:
  static void entry(void *argument) { static_cast<SensorTask *>(argument)->run(); }

  void run() {
    if (gpsEnabled) {
      Serial1.setRxBufferSize(512);
      Serial1.begin(gpsBaud, SERIAL_8N1, gpsRx, -1);
    }
    if (imuEnabled || bmeEnabled || amgEnabled) {
      Wire1.setBufferSize(128);
      if (Wire1.begin(sensorSda, sensorScl, 100000)) {
        Wire1.setTimeOut(22);
        if (imuEnabled) imuPresent_ = beginImu();
        if (amgEnabled) amgPresent_ = beginAmg();
        if (bmeEnabled) bmePresent_ = beginBme();
      }
    }
    for (;;) {
      if (gpsEnabled) gps_.update(millis(), Serial1, data_.gps);
      if (imuPresent_) updateImu(millis());
      if (bmePresent_) updateEnvironment(millis());
      if (amgPresent_) updateThermal(millis());
      portENTER_CRITICAL(&mux_);
      published_ = data_;
      portEXIT_CRITICAL(&mux_);
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }

  static bool writeRegs(uint8_t address, uint8_t reg, const uint8_t *data, size_t bytes) {
    Wire1.beginTransmission(address);
    Wire1.write(reg);
    const bool complete = Wire1.write(data, bytes) == bytes;
    return Wire1.endTransmission() == 0 && complete;
  }

  static bool writeReg(uint8_t address, uint8_t reg, uint8_t value) {
    return writeRegs(address, reg, &value, 1);
  }

  static bool readRegs(uint8_t address, uint8_t reg, uint8_t *out, size_t bytes) {
    Wire1.beginTransmission(address);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom(address, bytes) != bytes) {
      while (Wire1.available()) Wire1.read();
      return false;
    }
    for (size_t i = 0; i < bytes; ++i) out[i] = uint8_t(Wire1.read());
    return true;
  }

  static bool beginImu() {
    uint8_t id = 0;
    if (!readRegs(imuAddress, 0x75, &id, 1) || (id != 0x70 && id != 0x71 && id != 0x73)) return false;
    if (!writeReg(imuAddress, 0x6B, 0x01)) return false;
    vTaskDelay(pdMS_TO_TICKS(50));
    return writeReg(imuAddress, 0x1A, 0x03) &&
           writeReg(imuAddress, 0x1B, 0x00) && writeReg(imuAddress, 0x1C, 0x00);
  }

  void updateImu(uint32_t now) {
    if (now - lastImuPoll_ < 20) return;
    lastImuPoll_ = now;
    uint8_t bytes[14];
    if (!readRegs(imuAddress, 0x3B, bytes, sizeof(bytes))) {
      filter_.loseLock(data_.imu);
      return;
    }
    filter_.update(bytes, micros(), millis(), stationary_.load(std::memory_order_relaxed), data_.imu);
  }

  static int8_t bmeRead(uint8_t reg, uint8_t *data, uint32_t bytes, void *) {
    return readRegs(bmeAddress, reg, data, bytes) ? 0 : -1;
  }

  static int8_t bmeWrite(uint8_t reg, const uint8_t *data, uint32_t bytes, void *) {
    return writeRegs(bmeAddress, reg, data, bytes) ? 0 : -1;
  }

  static void bmeDelay(uint32_t micros, void *) {
    if (micros >= 2000) delay((micros + 999) / 1000);
    else delayMicroseconds(micros);
  }

  bool beginBme() {
    bme_.intf = BME68X_I2C_INTF;
    bme_.read = bmeRead;
    bme_.write = bmeWrite;
    bme_.delay_us = bmeDelay;
    bme_.amb_temp = 25;
    if (bme68x_init(&bme_) != BME68X_OK) return false;

    bme68x_conf config{};
    config.os_temp = BME68X_OS_8X;
    config.os_hum = BME68X_OS_2X;
    config.os_pres = BME68X_OS_4X;
    config.filter = BME68X_FILTER_SIZE_3;
    config.odr = BME68X_ODR_NONE;
    bme68x_heatr_conf heater{};
    heater.enable = BME68X_ENABLE;
    heater.heatr_temp = 320;
    heater.heatr_dur = 150;
    if (bme68x_set_conf(&config, &bme_) != BME68X_OK ||
        bme68x_set_heatr_conf(BME68X_FORCED_MODE, &heater, &bme_) != BME68X_OK) return false;
    bmeWaitMs_ = (bme68x_get_meas_dur(BME68X_FORCED_MODE, &config, &bme_) + 999) / 1000
                 + heater.heatr_dur + 5;
    return true;
  }

  void updateEnvironment(uint32_t now) {
    if (bmePending_) {
      if (now - bmeStartAt_ < bmeWaitMs_) return;
      bmePending_ = false;
      bme68x_data reading{};
      uint8_t fields = 0;
      if (bme68x_get_data(BME68X_FORCED_MODE, &reading, &fields, &bme_) != BME68X_OK ||
          fields != 1 || !(reading.status & BME68X_NEW_DATA_MSK)) return;
      const uint32_t sampledAt = millis();
      if (isfinite(reading.temperature) && isfinite(reading.humidity) &&
          reading.temperature >= -40.0f && reading.temperature <= 85.0f &&
          reading.humidity >= 0.0f && reading.humidity <= 100.0f) {
        data_.temperature = reading.temperature;
        data_.humidity = reading.humidity;
        data_.environmentAt = sampledAt;
        data_.environmentValid = true;
        constexpr uint8_t gasFlags = BME68X_HEAT_STAB_MSK | BME68X_GASM_VALID_MSK;
        data_.gasValid = (reading.status & gasFlags) == gasFlags &&
                         isfinite(reading.gas_resistance) &&
                         reading.gas_resistance >= 1.0f && reading.gas_resistance <= 1.0e9f;
        data_.resistance = data_.gasValid ? uint32_t(lroundf(reading.gas_resistance)) : 0;
      }
      if (isfinite(reading.pressure) && reading.pressure >= 30000.0f && reading.pressure <= 110000.0f) {
        data_.pressurePa = uint32_t(lroundf(reading.pressure));
        data_.pressureAt = sampledAt;
        data_.pressureValid = true;
      }
    }
    if (now - bmeStartAt_ >= 1000) {
      bmeStartAt_ = now;
      bmePending_ = bme68x_set_op_mode(BME68X_FORCED_MODE, &bme_) == BME68X_OK;
    }
  }

  static bool beginAmg() {
    if (!writeReg(amgAddress, 0x00, 0x00)) return false; // normal power mode
    vTaskDelay(pdMS_TO_TICKS(50));
    if (!writeReg(amgAddress, 0x01, 0x3F)) return false; // initial reset
    vTaskDelay(pdMS_TO_TICKS(50));
    return writeReg(amgAddress, 0x03, 0x00) && writeReg(amgAddress, 0x02, 0x00);
  }

  void updateThermal(uint32_t now) {
    if (now - lastThermalPoll_ < 125) return;
    lastThermalPoll_ = now;
    uint8_t frame[128];
    if (!readRegs(amgAddress, 0x80, frame, sizeof(frame))) return;
    for (size_t i = 0; i < 64; ++i) {
      int32_t raw = (frame[2 * i] | (frame[2 * i + 1] << 8)) & 0x0FFF;
      if (raw & 0x0800) raw -= 4096;
      int x = i % 8, y = i / 8;
      if (thermalTranspose) { const int oldX = x; x = y; y = oldX; }
      if (thermalFlipX) x = 7 - x;
      if (thermalFlipY) y = 7 - y;
      data_.thermalCenti[y * 8 + x] = int16_t(constrain(raw * 25, int32_t(-32768), int32_t(32767)));
    }
    data_.thermalAt = millis();
    data_.thermalValid = true;
  }

  SensorData data_, published_;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  std::atomic<bool> stationary_{false};
  bool imuPresent_ = false, bmePresent_ = false, amgPresent_ = false, bmePending_ = false;
  uint32_t lastImuPoll_ = 0, lastThermalPoll_ = 0, bmeStartAt_ = 0, bmeWaitMs_ = 0;
  bme68x_dev bme_{};
  ImuFilter filter_;
  GpsNmea gps_;
};

} // namespace rover24

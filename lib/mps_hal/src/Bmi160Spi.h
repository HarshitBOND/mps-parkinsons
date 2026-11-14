// Minimal register-level BMI160 driver over SPI (GY-BMI160 board).
// GY-BMI160 wiring for SPI: VIN->3V3, GND, SCL->SCK, SDA->MOSI, SA0(SDO)->MISO, CS->CS.
// The chip boots in I2C mode; a dummy read with CS low switches it to SPI (done in begin()).
#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "Math3D.h"

class Bmi160Spi {
 public:
  Bmi160Spi(SPIClass& spi, int cs, uint32_t hz = 8000000) : spi_(spi), cs_(cs), settings_(hz, MSBFIRST, SPI_MODE3) {}
  bool begin();                       // true if chip id 0xD1 was read
  // false (and zeros) when the frame is all 0x00 / 0xFF, i.e. the chip is not answering.
  bool read(mps::Vec3& gyro_rad_s, mps::Vec3& accel_ms2);
  uint8_t chipId() { return readReg(0x00); }

 private:
  uint8_t readReg(uint8_t reg);
  void writeReg(uint8_t reg, uint8_t val);
  void readBurst(uint8_t reg, uint8_t* buf, size_t n);

  SPIClass& spi_;
  int cs_;
  SPISettings settings_;
  static constexpr float kGyroScale = (1.0f / 32.8f) * mps::kDeg;  // +/-1000 dps
  static constexpr float kAccScale = 9.81f / 8192.0f;              // +/-4 g
};

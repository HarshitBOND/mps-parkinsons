#include "Bmi160Spi.h"

namespace {
constexpr uint8_t REG_CHIP_ID = 0x00, REG_GYR_DATA = 0x0C, REG_ACC_CONF = 0x40, REG_ACC_RANGE = 0x41,
                  REG_GYR_CONF = 0x42, REG_GYR_RANGE = 0x43, REG_CMD = 0x7E, REG_SPI_SWITCH = 0x7F;
}

uint8_t Bmi160Spi::readReg(uint8_t reg) {
  uint8_t v;
  readBurst(reg, &v, 1);
  return v;
}

void Bmi160Spi::writeReg(uint8_t reg, uint8_t val) {
  spi_.beginTransaction(settings_);
  digitalWrite(cs_, LOW);
  spi_.transfer(reg & 0x7F);
  spi_.transfer(val);
  digitalWrite(cs_, HIGH);
  spi_.endTransaction();
  delayMicroseconds(5);  // BMI160 needs >2 us between writes in normal mode (450 us in suspend)
}

void Bmi160Spi::readBurst(uint8_t reg, uint8_t* buf, size_t n) {
  spi_.beginTransaction(settings_);
  digitalWrite(cs_, LOW);
  spi_.transfer(reg | 0x80);
  for (size_t i = 0; i < n; ++i) buf[i] = spi_.transfer(0);
  digitalWrite(cs_, HIGH);
  spi_.endTransaction();
}

bool Bmi160Spi::begin() {
  pinMode(cs_, OUTPUT);
  digitalWrite(cs_, HIGH);
  readReg(REG_SPI_SWITCH);          // switch to SPI
  writeReg(REG_CMD, 0xB6);          // soft reset
  delay(100);
  readReg(REG_SPI_SWITCH);          // reset puts it back in I2C mode
  if (readReg(REG_CHIP_ID) != 0xD1) return false;
  writeReg(REG_CMD, 0x11); delay(5);    // accel normal mode
  delayMicroseconds(500);
  writeReg(REG_CMD, 0x15); delay(90);   // gyro normal mode
  writeReg(REG_ACC_CONF, 0x2C);     // 1600 Hz ODR, normal filter
  writeReg(REG_ACC_RANGE, 0x05);    // +/-4 g
  writeReg(REG_GYR_CONF, 0x2C);     // 1600 Hz ODR, normal filter
  writeReg(REG_GYR_RANGE, 0x01);    // +/-1000 dps (fast voluntary moves must not clip)
  return true;
}

bool Bmi160Spi::read(mps::Vec3& g, mps::Vec3& a) {
  uint8_t b[12];
  readBurst(REG_GYR_DATA, b, 12);
  // A missing chip / broken MISO reads all 0x00 or all 0xFF. Real data always has noise.
  bool all00 = true, allFF = true;
  for (uint8_t v : b) { all00 &= (v == 0x00); allFF &= (v == 0xFF); }
  if (all00 || allFF) { g = mps::Vec3{}; a = mps::Vec3{}; return false; }
  for (int i = 0; i < 3; ++i) {
    int16_t gr = int16_t(b[2 * i] | (b[2 * i + 1] << 8));
    int16_t ar = int16_t(b[6 + 2 * i] | (b[6 + 2 * i + 1] << 8));
    g[i] = gr * kGyroScale;
    a[i] = ar * kAccScale;
  }
  return true;
}

#include "sensor_qmc5883p.h"
#include "config.h"
#include "i2c_helpers.h"
#include <math.h>

namespace {
constexpr uint8_t QMC5883P_CHIP_ID_VAL    = 0x80;

constexpr uint8_t REG_CHIP_ID             = 0x00;
constexpr uint8_t REG_XOUT_LSB            = 0x01;
constexpr uint8_t REG_STATUS              = 0x09;
constexpr uint8_t REG_CTRL1               = 0x0A;
constexpr uint8_t REG_CTRL2               = 0x0B;
constexpr uint8_t REG_AXIS_SIGN           = 0x29;

// CTRL2 = 0x08: +-8 Gauss (3750 LSB/G), Set & Reset ON
constexpr uint8_t CTRL2_VAL_8G_SETRST     = 0x08;
constexpr float   LSB_PER_GAUSS_8G        = 3750.0f;
constexpr float   UT_PER_GAUSS            = 100.0f;

// CTRL1 = 0xCD: OSR2=8, OSR1=8, ODR=200Hz, Normal mode
constexpr uint8_t CTRL1_VAL_NORMAL_200HZ  = 0xCD;
}  // namespace

void Qmc5883pSensor::resetState() {
  bus_ = nullptr;
  data_ = Qmc5883pData{};
}

bool Qmc5883pSensor::begin(TwoWire &bus, Stream &out) {
  resetState();
  bus_ = &bus;

  if (!i2cProbeAddress(bus, QMC5883P_I2C_ADDR)) {
    out.println("[QMC5883P] FAIL: Khong tim thay dia chi 0x2C.");
    if (i2cProbeAddress(bus, 0x0D)) {
      out.println("  -> Phat hien 0x0D (QMC5883L - khac thanh ghi QMC5883P!).");
    } else if (i2cProbeAddress(bus, 0x1E)) {
      out.println("  -> Phat hien 0x1E (HMC5883L - khac QMC5883P!).");
    }
    return false;
  }

  uint8_t chipId = 0;
  if (!i2cReadByte(bus, QMC5883P_I2C_ADDR, REG_CHIP_ID, chipId)) {
    out.println("[QMC5883P] FAIL: Doc Chip ID that bai.");
    return false;
  }

  data_.chipId = chipId;
  if (chipId != QMC5883P_CHIP_ID_VAL) {
    out.printf("[QMC5883P] FAIL: Chip ID = 0x%02X (mong doi 0x80).\n", chipId);
    return false;
  }

  if (!i2cWriteByte(bus, QMC5883P_I2C_ADDR, REG_CTRL2, 0x80)) {
    out.println("[QMC5883P] FAIL: Soft reset that bai.");
    return false;
  }
  delay(20);

  bool ok = true;
  ok &= i2cWriteByte(bus, QMC5883P_I2C_ADDR, REG_AXIS_SIGN, 0x06);
  ok &= i2cWriteByte(bus, QMC5883P_I2C_ADDR, REG_CTRL2,     CTRL2_VAL_8G_SETRST);
  ok &= i2cWriteByte(bus, QMC5883P_I2C_ADDR, REG_CTRL1,     CTRL1_VAL_NORMAL_200HZ);
  if (!ok) {
    out.println("[QMC5883P] FAIL: Loi ghi cau hinh.");
    return false;
  }

  delay(15);
  data_.initialized = true;
  out.printf("[QMC5883P] OK: 0x%02X | ChipID=0x%02X | +-8G | 200Hz\n",
             QMC5883P_I2C_ADDR, chipId);
  read();
  return true;
}

bool Qmc5883pSensor::read() {
  if (!data_.initialized || bus_ == nullptr) return false;

  uint8_t status = 0;
  if (!i2cReadByte(*bus_, QMC5883P_I2C_ADDR, REG_STATUS, status)) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  data_.overflow = (status & 0x02) != 0;
  if ((status & 0x01) == 0) {
    ++data_.notReadyCount;
    return data_.valid;
  }

  uint8_t buf[6];
  if (!i2cReadBytes(*bus_, QMC5883P_I2C_ADDR, REG_XOUT_LSB, buf, sizeof(buf))) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  data_.rawX = (int16_t)((buf[1] << 8) | buf[0]);
  data_.rawY = (int16_t)((buf[3] << 8) | buf[2]);
  data_.rawZ = (int16_t)((buf[5] << 8) | buf[4]);

  data_.utX = ((float)data_.rawX / LSB_PER_GAUSS_8G) * UT_PER_GAUSS;
  data_.utY = ((float)data_.rawY / LSB_PER_GAUSS_8G) * UT_PER_GAUSS;
  data_.utZ = ((float)data_.rawZ / LSB_PER_GAUSS_8G) * UT_PER_GAUSS;
  data_.normUt = sqrtf(data_.utX * data_.utX + data_.utY * data_.utY + data_.utZ * data_.utZ);

  data_.valid = true;
  ++data_.okCount;
  data_.lastReadMs = millis();
  return true;
}

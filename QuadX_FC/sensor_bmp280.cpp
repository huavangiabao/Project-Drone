#include "sensor_bmp280.h"
#include "config.h"
#include "i2c_helpers.h"
#include <math.h>

namespace {
constexpr uint8_t REG_CALIB_START = 0x88;
constexpr uint8_t REG_CHIP_ID     = 0xD0;
constexpr uint8_t REG_RESET       = 0xE0;
constexpr uint8_t REG_STATUS      = 0xF3;
constexpr uint8_t REG_CTRL_MEAS   = 0xF4;
constexpr uint8_t REG_CONFIG      = 0xF5;
constexpr uint8_t REG_PRESS_MSB   = 0xF7;

constexpr uint8_t CHIP_ID_BMP280  = 0x58;
constexpr uint8_t CHIP_ID_BME280  = 0x60;
constexpr uint8_t SOFT_RESET_CMD  = 0xB6;

inline uint16_t u16le(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
inline int16_t  s16le(const uint8_t *p) { return (int16_t)u16le(p); }
}  // namespace

void Bmp280Sensor::resetState() {
  bus_ = nullptr;
  cal_ = CalibData{};
  data_ = Bmp280Data{};
}

bool Bmp280Sensor::begin(TwoWire &bus, Stream &out, float seaLevelHpa) {
  resetState();
  bus_ = &bus;
  seaLevelHpa_ = seaLevelHpa;

  uint8_t detectedAddr = 0;
  if (i2cProbeAddress(bus, BMP280_I2C_ADDR_PRIMARY)) {
    detectedAddr = BMP280_I2C_ADDR_PRIMARY;
  } else if (i2cProbeAddress(bus, BMP280_I2C_ADDR_ALT)) {
    detectedAddr = BMP280_I2C_ADDR_ALT;
  } else {
    out.println("[BMP280] FAIL: Khong tim thay 0x76 hoac 0x77.");
    return false;
  }

  uint8_t chipId = 0;
  if (!i2cReadByte(bus, detectedAddr, REG_CHIP_ID, chipId)) {
    out.println("[BMP280] FAIL: Doc CHIP_ID that bai.");
    return false;
  }

  data_.addr = detectedAddr;
  data_.chipId = chipId;
  if (chipId != CHIP_ID_BMP280 && chipId != CHIP_ID_BME280) {
    out.printf("[BMP280] FAIL: CHIP_ID = 0x%02X.\n", chipId);
    return false;
  }

  if (!i2cWriteByte(bus, detectedAddr, REG_RESET, SOFT_RESET_CMD)) {
    out.println("[BMP280] FAIL: Soft reset that bai.");
    return false;
  }

  const uint32_t t0 = millis();
  uint8_t status = 0x01;
  while ((millis() - t0) < 50) {
    delay(5);
    if (i2cReadByte(bus, detectedAddr, REG_STATUS, status) && ((status & 0x01) == 0)) {
      break;
    }
  }

  uint8_t calib[24];
  if (!i2cReadBytes(bus, detectedAddr, REG_CALIB_START, calib, sizeof(calib))) {
    out.println("[BMP280] FAIL: Doc he so NVM loi.");
    return false;
  }

  cal_.dig_T1 = u16le(&calib[0]);  cal_.dig_T2 = s16le(&calib[2]);  cal_.dig_T3 = s16le(&calib[4]);
  cal_.dig_P1 = u16le(&calib[6]);  cal_.dig_P2 = s16le(&calib[8]);  cal_.dig_P3 = s16le(&calib[10]);
  cal_.dig_P4 = s16le(&calib[12]); cal_.dig_P5 = s16le(&calib[14]); cal_.dig_P6 = s16le(&calib[16]);
  cal_.dig_P7 = s16le(&calib[18]); cal_.dig_P8 = s16le(&calib[20]); cal_.dig_P9 = s16le(&calib[22]);

  if (cal_.dig_T1 == 0 || cal_.dig_P1 == 0) {
    out.println("[BMP280] FAIL: Du lieu hieu chuan khong hop le.");
    return false;
  }

  bool ok = true;
  ok &= i2cWriteByte(bus, detectedAddr, REG_CONFIG,    0x10); // IIR x16
  ok &= i2cWriteByte(bus, detectedAddr, REG_CTRL_MEAS, 0x57); // osrs_t x2, osrs_p x16, Normal
  if (!ok) {
    out.println("[BMP280] FAIL: Loi ghi thanh ghi.");
    return false;
  }

  data_.initialized = true;
  out.printf("[BMP280] OK: 0x%02X | ID=0x%02X (%s)\n",
             data_.addr, data_.chipId, (chipId == CHIP_ID_BME280) ? "BME280" : "BMP280");

  delay(40);
  for (int i = 0; i < 5; ++i) {
    read();
    delay(20);
  }
  zeroRelativeAltitude();
  return true;
}

void Bmp280Sensor::zeroRelativeAltitude() {
  if (data_.valid && data_.pressHpa > 100.0f) {
    data_.baselineHpa = data_.pressHpa;
    data_.hasBaseline = true;
    data_.relAltitudeM = 0.0f;
  }
}

bool Bmp280Sensor::read() {
  if (!data_.initialized || bus_ == nullptr) return false;

  uint8_t buf[6];
  if (!i2cReadBytes(*bus_, data_.addr, REG_PRESS_MSB, buf, sizeof(buf))) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  const int32_t adc_P = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4) | ((int32_t)buf[2] >> 4);
  const int32_t adc_T = ((int32_t)buf[3] << 12) | ((int32_t)buf[4] << 4) | ((int32_t)buf[5] >> 4);
  if (adc_P == 0x80000 || adc_T == 0x80000) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  const int32_t tvar1 = ((((adc_T >> 3) - ((int32_t)cal_.dig_T1 << 1))) * ((int32_t)cal_.dig_T2)) >> 11;
  const int32_t tvar2 = (((((adc_T >> 4) - ((int32_t)cal_.dig_T1)) *
                           ((adc_T >> 4) - ((int32_t)cal_.dig_T1))) >> 12) *
                         ((int32_t)cal_.dig_T3)) >> 14;
  const int32_t t_fine = tvar1 + tvar2;
  const int32_t T = (t_fine * 5 + 128) >> 8;

  int64_t pvar1 = ((int64_t)t_fine) - 128000;
  int64_t pvar2 = pvar1 * pvar1 * (int64_t)cal_.dig_P6;
  pvar2 = pvar2 + ((pvar1 * (int64_t)cal_.dig_P5) << 17);
  pvar2 = pvar2 + (((int64_t)cal_.dig_P4) << 35);
  pvar1 = ((pvar1 * pvar1 * (int64_t)cal_.dig_P3) >> 8) +
          ((pvar1 * (int64_t)cal_.dig_P2) << 12);
  pvar1 = (((((int64_t)1) << 47) + pvar1)) * ((int64_t)cal_.dig_P1) >> 33;

  if (pvar1 == 0) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  int64_t p = 1048576 - adc_P;
  p = (((p << 31) - pvar2) * 3125) / pvar1;
  pvar1 = (((int64_t)cal_.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  pvar2 = (((int64_t)cal_.dig_P8) * p) >> 19;
  p = ((p + pvar1 + pvar2) >> 8) + (((int64_t)cal_.dig_P7) << 4);

  data_.tempC = (float)T / 100.0f;
  data_.pressPa = (float)p / 256.0f;
  data_.pressHpa = data_.pressPa / 100.0f;
  data_.altitudeM = 44330.0f * (1.0f - powf(data_.pressHpa / seaLevelHpa_, 0.190294957f));

  if (!data_.hasBaseline) {
    data_.baselineHpa = data_.pressHpa;
    data_.hasBaseline = true;
  }
  data_.relAltitudeM = 44330.0f * (1.0f - powf(data_.pressHpa / data_.baselineHpa, 0.190294957f));

  data_.valid = true;
  ++data_.okCount;
  data_.lastReadMs = millis();
  return true;
}

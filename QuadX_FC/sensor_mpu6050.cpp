#include "sensor_mpu6050.h"
#include "config.h"
#include "i2c_helpers.h"
#include <math.h>

namespace {
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_INT_PIN_CFG  = 0x37;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_USER_CTRL    = 0x6A;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

// +-8g (4096 LSB/g), +-500 dps (65.5 LSB/dps)
constexpr float ACCEL_LSB_PER_G    = 4096.0f;
constexpr float GYRO_LSB_PER_DPS   = 65.5f;
}  // namespace

void Mpu6050Sensor::resetState() {
  bus_ = nullptr;
  data_ = Mpu6050Data{};
}

bool Mpu6050Sensor::begin(TwoWire &bus, Stream &out, bool doBootGyroCal,
                          float initBiasX, float initBiasY, float initBiasZ) {
  resetState();
  bus_ = &bus;

  uint8_t detectedAddr = 0;
  if (i2cProbeAddress(bus, MPU6050_I2C_ADDR)) {
    detectedAddr = MPU6050_I2C_ADDR;
  } else if (i2cProbeAddress(bus, 0x69)) {
    detectedAddr = 0x69;
  } else {
    out.println("[MPU6050] FAIL: Khong tim thay 0x68 hoac 0x69.");
    return false;
  }

  uint8_t who = 0;
  if (!i2cReadByte(bus, detectedAddr, REG_WHO_AM_I, who)) {
    out.printf("[MPU6050] FAIL: ACK 0x%02X nhung doc WHO_AM_I loi.\n", detectedAddr);
    return false;
  }

  data_.addr = detectedAddr;
  data_.whoAmI = who;

  if (who == 0x00 || who == 0xFF) {
    out.printf("[MPU6050] FAIL: WHO_AM_I khong hop le (0x%02X).\n", who);
    return false;
  }

  if (!i2cWriteByte(bus, detectedAddr, REG_PWR_MGMT_1, 0x01)) {
    out.println("[MPU6050] FAIL: Khong ghi duoc PWR_MGMT_1.");
    return false;
  }
  delay(80);

  bool ok = true;
  ok &= i2cWriteByte(bus, detectedAddr, REG_SMPLRT_DIV,   0x00); // 1kHz internal rate
  ok &= i2cWriteByte(bus, detectedAddr, REG_CONFIG,       0x03); // DLPF ~42Hz gyro / 44Hz accel (giam rung chong nhieu)
  ok &= i2cWriteByte(bus, detectedAddr, REG_GYRO_CONFIG,  0x08); // +-500 dps
  ok &= i2cWriteByte(bus, detectedAddr, REG_ACCEL_CONFIG, 0x10); // +-8g
  (void)i2cWriteByte(bus, detectedAddr, REG_USER_CTRL,    0x00);
  (void)i2cWriteByte(bus, detectedAddr, REG_INT_PIN_CFG,  0x02);

  if (!ok) {
    out.println("[MPU6050] FAIL: Loi cau hinh thanh ghi.");
    return false;
  }

  data_.initialized = true;
  setGyroBias(initBiasX, initBiasY, initBiasZ);
  out.printf("[MPU6050] OK: 0x%02X | WHO=0x%02X | +-8g | +-500dps\n",
             data_.addr, data_.whoAmI);

  if (doBootGyroCal) {
    calibrateGyroBlocking(out, 200);
  } else {
    out.printf("[MPU6050] Da nap Gyro Bias tu NVS: X=%.3f Y=%.3f Z=%.3f dps\n",
               data_.gyroBiasX, data_.gyroBiasY, data_.gyroBiasZ);
  }
  read();
  return true;
}

bool Mpu6050Sensor::calibrateGyroBlocking(Stream &out, uint16_t samples) {
  if (!data_.initialized || bus_ == nullptr || samples == 0) return false;

  out.print("[MPU6050] Zero Gyro tam thoi luc khoi dong... ");
  double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
  uint16_t validSamples = 0;

  for (uint16_t i = 0; i < samples; ++i) {
    uint8_t buf[14];
    if (i2cReadBytes(*bus_, data_.addr, REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
      const int16_t gx = (int16_t)((buf[8]  << 8) | buf[9]);
      const int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
      const int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);
      sumX += (double)gx / GYRO_LSB_PER_DPS;
      sumY += (double)gy / GYRO_LSB_PER_DPS;
      sumZ += (double)gz / GYRO_LSB_PER_DPS;
      ++validSamples;
    }
    delay(3);
  }

  if (validSamples < samples / 2) {
    out.println("THAT BAI!");
    return false;
  }

  setGyroBias((float)(sumX / validSamples),
              (float)(sumY / validSamples),
              (float)(sumZ / validSamples));
  out.printf("Xong (X=%.2f, Y=%.2f, Z=%.2f dps)\n",
             data_.gyroBiasX, data_.gyroBiasY, data_.gyroBiasZ);
  return true;
}

bool Mpu6050Sensor::read() {
  if (!data_.initialized || bus_ == nullptr) return false;

  uint8_t buf[14];
  if (!i2cReadBytes(*bus_, data_.addr, REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
    data_.valid = false;
    ++data_.errCount;
    return false;
  }

  data_.rawAx   = (int16_t)((buf[0]  << 8) | buf[1]);
  data_.rawAy   = (int16_t)((buf[2]  << 8) | buf[3]);
  data_.rawAz   = (int16_t)((buf[4]  << 8) | buf[5]);
  data_.rawTemp = (int16_t)((buf[6]  << 8) | buf[7]);
  data_.rawGx   = (int16_t)((buf[8]  << 8) | buf[9]);
  data_.rawGy   = (int16_t)((buf[10] << 8) | buf[11]);
  data_.rawGz   = (int16_t)((buf[12] << 8) | buf[13]);

  data_.axG = (float)data_.rawAx / ACCEL_LSB_PER_G;
  data_.ayG = (float)data_.rawAy / ACCEL_LSB_PER_G;
  data_.azG = (float)data_.rawAz / ACCEL_LSB_PER_G;
  data_.accelNormG = sqrtf(data_.axG * data_.axG + data_.ayG * data_.ayG + data_.azG * data_.azG);

  data_.rawGxDps = (float)data_.rawGx / GYRO_LSB_PER_DPS;
  data_.rawGyDps = (float)data_.rawGy / GYRO_LSB_PER_DPS;
  data_.rawGzDps = (float)data_.rawGz / GYRO_LSB_PER_DPS;

  data_.gxDps = data_.rawGxDps - data_.gyroBiasX;
  data_.gyDps = data_.rawGyDps - data_.gyroBiasY;
  data_.gzDps = data_.rawGzDps - data_.gyroBiasZ;

  data_.tempC = ((float)data_.rawTemp / 340.0f) + 36.53f;

  data_.valid = true;
  ++data_.okCount;
  data_.lastReadMs = millis();
  return true;
}

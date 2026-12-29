#pragma once
#include <Arduino.h>
#include <Wire.h>

struct Mpu6050Data {
  bool    initialized   = false;
  bool    valid         = false;
  uint8_t addr          = 0;
  uint8_t whoAmI        = 0;

  int16_t rawAx = 0, rawAy = 0, rawAz = 0;
  int16_t rawGx = 0, rawGy = 0, rawGz = 0;
  int16_t rawTemp = 0;

  float   axG = 0.0f, ayG = 0.0f, azG = 0.0f;
  float   accelNormG = 0.0f;
  float   gxDps = 0.0f, gyDps = 0.0f, gzDps = 0.0f;
  float   rawGxDps = 0.0f, rawGyDps = 0.0f, rawGzDps = 0.0f; // Chua tru bias
  float   tempC = 0.0f;

  float   gyroBiasX = 0.0f;
  float   gyroBiasY = 0.0f;
  float   gyroBiasZ = 0.0f;

  uint32_t okCount   = 0;
  uint32_t errCount  = 0;
  uint32_t lastReadMs = 0;
};

class Mpu6050Sensor {
public:
  bool begin(TwoWire &bus, Stream &out, bool doBootGyroCal,
             float initBiasX = 0.0f, float initBiasY = 0.0f, float initBiasZ = 0.0f);
  bool calibrateGyroBlocking(Stream &out, uint16_t samples = 200);
  bool read();

  void setGyroBias(float bx, float by, float bz) {
    data_.gyroBiasX = bx;
    data_.gyroBiasY = by;
    data_.gyroBiasZ = bz;
  }

  const Mpu6050Data &data() const { return data_; }
  void resetState();

private:
  TwoWire *bus_ = nullptr;
  Mpu6050Data data_;
};

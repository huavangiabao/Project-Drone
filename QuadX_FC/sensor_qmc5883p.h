#pragma once
#include <Arduino.h>
#include <Wire.h>

struct Qmc5883pData {
  bool     initialized   = false;
  bool     valid         = false;
  bool     overflow      = false;
  uint8_t  chipId        = 0;

  int16_t  rawX = 0, rawY = 0, rawZ = 0;
  float    utX = 0.0f, utY = 0.0f, utZ = 0.0f;
  float    normUt        = 0.0f;

  uint32_t okCount       = 0;
  uint32_t errCount      = 0;
  uint32_t notReadyCount = 0;
  uint32_t lastReadMs    = 0;
};

class Qmc5883pSensor {
public:
  bool begin(TwoWire &bus, Stream &out);
  bool read();

  const Qmc5883pData &data() const { return data_; }
  void resetState();

private:
  TwoWire *bus_ = nullptr;
  Qmc5883pData data_;
};

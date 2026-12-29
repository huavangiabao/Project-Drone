#pragma once
#include <Arduino.h>
#include <Wire.h>

struct Bmp280Data {
  bool     initialized  = false;
  bool     valid        = false;
  bool     hasBaseline  = false;
  uint8_t  addr         = 0;
  uint8_t  chipId       = 0;

  float    tempC        = 0.0f;
  float    pressPa      = 0.0f;
  float    pressHpa     = 0.0f;
  float    altitudeM    = 0.0f;
  float    relAltitudeM = 0.0f;
  float    baselineHpa  = 1013.25f;

  uint32_t okCount      = 0;
  uint32_t errCount     = 0;
  uint32_t lastReadMs   = 0;
};

class Bmp280Sensor {
public:
  bool begin(TwoWire &bus, Stream &out, float seaLevelHpa = 1013.25f);
  bool read();
  void zeroRelativeAltitude();

  const Bmp280Data &data() const { return data_; }
  void resetState();

private:
  struct CalibData {
    uint16_t dig_T1 = 0;
    int16_t  dig_T2 = 0, dig_T3 = 0;
    uint16_t dig_P1 = 0;
    int16_t  dig_P2 = 0, dig_P3 = 0, dig_P4 = 0, dig_P5 = 0;
    int16_t  dig_P6 = 0, dig_P7 = 0, dig_P8 = 0, dig_P9 = 0;
  };

  TwoWire *bus_ = nullptr;
  float seaLevelHpa_ = 1013.25f;
  CalibData cal_;
  Bmp280Data data_;
};

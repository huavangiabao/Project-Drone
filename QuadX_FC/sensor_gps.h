#pragma once
#include <Arduino.h>
#include <HardwareSerial.h>

struct GpsData {
  bool     initialized      = false;
  bool     hasFix           = false;
  uint8_t  fixQuality       = 0;
  uint8_t  satellitesUsed   = 0;
  uint8_t  satellitesInView = 0;

  double   latitude         = 0.0;
  double   longitude        = 0.0;
  float    altitudeM        = 0.0f;
  float    speedKmh         = 0.0f;
  float    courseDeg        = 0.0f;
  float    hdop             = 99.9f;

  uint32_t rxBytes          = 0;
  uint32_t validSentences   = 0;
  uint32_t checksumErrors   = 0;
  uint32_t lastByteMs       = 0;
  uint32_t lastFixMs        = 0;
  uint32_t posSeq           = 0;
};

class GpsNeo6mSensor {
public:
  void begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud, Stream &out);
  void update();
  const GpsData &data() const { return data_; }

private:
  void processSentence(const char *line);
  void parseGGA(char **fields, int count);
  void parseRMC(char **fields, int count);
  void parseGSV(char **fields, int count);

  HardwareSerial *serial_ = nullptr;
  GpsData data_;
  char    lineBuf_[128]   = {0};
  char    lastPosUtc_[16] = {0};
  size_t  lineLen_        = 0;
  bool    inSentence_     = false;
};

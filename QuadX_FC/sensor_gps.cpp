#include "sensor_gps.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

namespace {
int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool verifyNmeaChecksum(const char *line) {
  if (line[0] != '$') return false;
  const char *star = strchr(line, '*');
  if (star == nullptr || star[1] == '\0' || star[2] == '\0') return false;

  uint8_t calc = 0;
  for (const char *p = line + 1; p < star; ++p) {
    calc ^= (uint8_t)(*p);
  }
  const int hi = hexVal(star[1]);
  const int lo = hexVal(star[2]);
  if (hi < 0 || lo < 0) return false;
  return (calc == (uint8_t)((hi << 4) | lo));
}

int splitNmeaFields(char *body, char **fields, int maxFields) {
  int count = 0;
  fields[count++] = body;
  for (char *p = body; *p != '\0'; ++p) {
    if (*p == '*') {
      *p = '\0';
      break;
    }
    if (*p == ',') {
      *p = '\0';
      if (count < maxFields) fields[count++] = p + 1;
    }
  }
  return count;
}

bool parseLatLon(const char *valStr, const char *hemiStr, double &outDeg) {
  if (valStr == nullptr || valStr[0] == '\0' || hemiStr == nullptr || hemiStr[0] == '\0') {
    return false;
  }
  const double raw = atof(valStr);
  if (raw <= 0.0) return false;
  const double deg = floor(raw / 100.0);
  const double min = raw - (deg * 100.0);
  double dec = deg + (min / 60.0);
  if (hemiStr[0] == 'S' || hemiStr[0] == 'W') dec = -dec;
  outDeg = dec;
  return true;
}

void sendUbxCmd(HardwareSerial *ser, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  if (ser == nullptr) return;
  uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFFU), (uint8_t)(len >> 8) };
  uint8_t ckA = 0, ckB = 0;
  for (int i = 2; i < 6; ++i) {
    ckA = (uint8_t)(ckA + hdr[i]);
    ckB = (uint8_t)(ckB + ckA);
  }
  for (uint16_t i = 0; i < len; ++i) {
    ckA = (uint8_t)(ckA + payload[i]);
    ckB = (uint8_t)(ckB + ckA);
  }
  ser->write(hdr, 6);
  if (len > 0 && payload != nullptr) ser->write(payload, len);
  ser->write(ckA);
  ser->write(ckB);
}
}  // namespace

void GpsNeo6mSensor::begin(HardwareSerial &serial, int rxPin, int txPin, uint32_t baud, Stream &out) {
  serial_ = &serial;
  data_ = GpsData{};
  memset(lastPosUtc_, 0, sizeof(lastPosUtc_));
  lineLen_ = 0;
  inSentence_ = false;

  serial_->setRxBufferSize(1024);
  serial_->begin(baud, SERIAL_8N1, rxPin, txPin);
  delay(20);

  // Cau hinh u-blox NEO-6M len 5 Hz an toan o 9600 baud (tat GLL/GSA/VTG, giam GSV)
  static const uint8_t kMsgGga[3] = { 0xF0, 0x00, 1 };
  static const uint8_t kMsgGll[3] = { 0xF0, 0x01, 0 };
  static const uint8_t kMsgGsa[3] = { 0xF0, 0x02, 0 };
  static const uint8_t kMsgGsv[3] = { 0xF0, 0x03, 10 };
  static const uint8_t kMsgRmc[3] = { 0xF0, 0x04, 1 };
  static const uint8_t kMsgVtg[3] = { 0xF0, 0x05, 0 };
  static const uint8_t kRate5Hz[6] = { 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00 }; // 200 ms = 5 Hz

  sendUbxCmd(serial_, 0x06, 0x01, kMsgGll, sizeof(kMsgGll));
  sendUbxCmd(serial_, 0x06, 0x01, kMsgGsa, sizeof(kMsgGsa));
  sendUbxCmd(serial_, 0x06, 0x01, kMsgVtg, sizeof(kMsgVtg));
  sendUbxCmd(serial_, 0x06, 0x01, kMsgGsv, sizeof(kMsgGsv));
  sendUbxCmd(serial_, 0x06, 0x01, kMsgGga, sizeof(kMsgGga));
  sendUbxCmd(serial_, 0x06, 0x01, kMsgRmc, sizeof(kMsgRmc));
  sendUbxCmd(serial_, 0x06, 0x08, kRate5Hz, sizeof(kRate5Hz));

  data_.initialized = true;

  out.printf("[GPS NEO-6M] UART1 OK: RX=GPIO%d (<-TX), TX=GPIO%d (->RX), %lu baud (UBX 5Hz)\n",
             rxPin, txPin, (unsigned long)baud);
}

void GpsNeo6mSensor::update() {
  if (!data_.initialized || serial_ == nullptr) return;

  while (serial_->available() > 0) {
    const char c = (char)serial_->read();
    ++data_.rxBytes;
    data_.lastByteMs = millis();

    if (c == '$') {
      lineLen_ = 0;
      inSentence_ = true;
      lineBuf_[lineLen_++] = c;
      continue;
    }
    if (!inSentence_) continue;
    if (c == '\r') continue;

    if (c == '\n') {
      lineBuf_[lineLen_] = '\0';
      inSentence_ = false;
      if (lineLen_ >= 6) processSentence(lineBuf_);
      lineLen_ = 0;
      continue;
    }
    if (lineLen_ < sizeof(lineBuf_) - 1) {
      lineBuf_[lineLen_++] = c;
    } else {
      inSentence_ = false;
      lineLen_ = 0;
    }
  }
}

void GpsNeo6mSensor::processSentence(const char *line) {
  if (!verifyNmeaChecksum(line)) {
    ++data_.checksumErrors;
    return;
  }
  ++data_.validSentences;

  char copy[128];
  strncpy(copy, line, sizeof(copy) - 1);
  copy[sizeof(copy) - 1] = '\0';

  char *fields[24] = {nullptr};
  const int count = splitNmeaFields(copy, fields, 24);
  if (count < 2 || strlen(fields[0]) < 6) return;

  const char *msgType = fields[0] + 3;
  if (strcmp(msgType, "GGA") == 0) parseGGA(fields, count);
  else if (strcmp(msgType, "RMC") == 0) parseRMC(fields, count);
  else if (strcmp(msgType, "GSV") == 0) parseGSV(fields, count);
}

void GpsNeo6mSensor::parseGGA(char **fields, int count) {
  if (count < 10) return;
  const uint8_t q = (fields[6][0] != '\0') ? (uint8_t)atoi(fields[6]) : 0;
  data_.fixQuality = q;
  data_.hasFix = (q > 0);
  if (fields[7][0] != '\0') data_.satellitesUsed = (uint8_t)atoi(fields[7]);
  if (fields[8][0] != '\0') data_.hdop = (float)atof(fields[8]);
  if (fields[9][0] != '\0') data_.altitudeM = (float)atof(fields[9]);

  if (data_.hasFix) {
    double lat = 0.0, lon = 0.0;
    if (parseLatLon(fields[2], fields[3], lat) && parseLatLon(fields[4], fields[5], lon)) {
      data_.latitude = lat;
      data_.longitude = lon;
      data_.lastFixMs = millis();
      if (fields[1][0] == '\0' || strcmp(fields[1], lastPosUtc_) != 0) {
        strncpy(lastPosUtc_, fields[1], sizeof(lastPosUtc_) - 1);
        lastPosUtc_[sizeof(lastPosUtc_) - 1] = '\0';
        ++data_.posSeq;
      }
    }
  }
}

void GpsNeo6mSensor::parseRMC(char **fields, int count) {
  if (count < 10) return;
  if (fields[2][0] == 'A') {
    data_.hasFix = true;
    if (fields[7][0] != '\0') data_.speedKmh = (float)(atof(fields[7]) * 1.852);
    if (fields[8][0] != '\0') data_.courseDeg = (float)atof(fields[8]);
    double lat = 0.0, lon = 0.0;
    if (parseLatLon(fields[3], fields[4], lat) && parseLatLon(fields[5], fields[6], lon)) {
      data_.latitude = lat;
      data_.longitude = lon;
      data_.lastFixMs = millis();
      if (fields[1][0] == '\0' || strcmp(fields[1], lastPosUtc_) != 0) {
        strncpy(lastPosUtc_, fields[1], sizeof(lastPosUtc_) - 1);
        lastPosUtc_[sizeof(lastPosUtc_) - 1] = '\0';
        ++data_.posSeq;
      }
    }
  } else if (data_.fixQuality == 0) {
    data_.hasFix = false;
  }
}

void GpsNeo6mSensor::parseGSV(char **fields, int count) {
  if (count >= 4 && fields[3][0] != '\0') {
    data_.satellitesInView = (uint8_t)atoi(fields[3]);
  }
}

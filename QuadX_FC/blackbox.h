#pragma once
#include <Arduino.h>
#include <FS.h>
#include <WebServer.h>

// ============================================================================
// QuadX_FC Blackbox Logger (PSRAM/RAM Ring Buffer + LittleFS Auto-Save)
// - Core 1 (400 Hz) chi ghi vao RAM/PSRAM khi dang ARMED (khong cham Flash!)
// - Core 0 tu dong luu file log vao LittleFS ngay sau khi DISARMED
// - Ho tro tai CSV qua Wi-Fi HTTP, Web Serial USB UART, hoac get_log_usb.py
// ============================================================================

struct BlackboxPidSnapshot {
  float angRollP   = 0.0f;
  float angPitchP  = 0.0f;
  float rateRpP    = 0.0f;
  float rateRpI    = 0.0f;
  float rateRpD    = 0.0f;
  float yawAngleP  = 0.0f;
  float yawRateP   = 0.0f;
  float yawRateI   = 0.0f;
  float tpaBreakUs = 0.0f;
  float tpaRate    = 0.0f;
};

struct BlackboxSample {
  uint32_t tUs;
  int32_t  gpsLat1e7;
  int32_t  gpsLon1e7;
  uint16_t loopUs;
  int16_t  roll100;
  int16_t  pitch100;
  int16_t  yaw100;
  int16_t  tgtRoll100;
  int16_t  tgtPitch100;
  int16_t  gx10;
  int16_t  gy10;
  int16_t  gz10;
  int16_t  ax1000;
  int16_t  ay1000;
  int16_t  az1000;
  int16_t  pidR10;
  int16_t  pidP10;
  int16_t  pidY10;
  int16_t  magHdg10;
  int16_t  magX10;
  int16_t  magY10;
  int16_t  magZ10;
  int16_t  baroAlt100;
  int16_t  baroVel100;
  uint16_t baroHpa10;
  int16_t  baroTemp10;
  uint16_t gpsSpd10;
  uint16_t rc[6];
  uint16_t esc[4];
  uint8_t  tpaPct;
  uint8_t  gpsSats;
  uint8_t  flags;     // bit0=rxOk, bit1=mpuOk, bit2=magOk, bit3=baroOk, bit4=gpsFix, bit5=mixSat, bit6..7=failsafe
  uint8_t  posFlags;  // bit0=ch5Sw, bit1=posHoldActive, bit2=gpsFresh, bit3=satsOk, bit4=hdopOk, bit5=magOkCal, bit6=airborne, bit7=pilotMoving
};
static_assert(sizeof(BlackboxSample) == 84, "BlackboxSample must be 84 bytes");

struct BlackboxCompactSample {
  uint32_t tUs;
  int32_t  gpsLat1e7;
  int32_t  gpsLon1e7;
  int16_t  roll100;
  int16_t  pitch100;
  int16_t  yaw100;
  int16_t  tgtRoll100;
  int16_t  tgtPitch100;
  int16_t  gx10;
  int16_t  gy10;
  int16_t  gz10;
  int16_t  pidR10;
  int16_t  pidP10;
  int16_t  pidY10;
  int16_t  magHdg10;
  int16_t  baroAlt100;
  int16_t  baroVel100;
  uint16_t gpsSpd10;
  uint8_t  rcPacked[9];   // 6 x 11-bit (us - 800), chinh xac 1us trong [800..2847]
  uint8_t  escPacked[5];  // 4 x 10-bit (us - 1000), chinh xac 1us trong [1000..2023]
  int8_t   ax25;          // 0.04 g/LSB (+/- 5.08 g)
  int8_t   ay25;
  int8_t   az25;
  uint8_t  loopUs25;      // 25 us/LSB (0..6375 us)
  uint8_t  tpaPct;
  uint8_t  gpsSats;
  uint8_t  flags;
  uint8_t  posFlags;
};
static_assert(sizeof(BlackboxCompactSample) == 64, "BlackboxCompactSample must be 64 bytes");

struct BlackboxFileHeader {
  uint32_t magic;       // 0x33584251 ("QBX3")
  uint16_t version;     // 1
  uint16_t sampleSize;  // 84
  uint16_t sampleHz;    // 50, 100, 200, 400
  uint16_t flags;       // bit0=ramWrapped, bit1=flashTruncated
  uint32_t sampleCount;
  uint32_t durationMs;
  uint32_t flightId;
  float    angRollP;
  float    angPitchP;
  float    rateRpP;
  float    rateRpI;
  float    rateRpD;
  float    yawAngleP;
  float    yawRateP;
  float    yawRateI;
  float    tpaBreakUs;
  float    tpaRate;
};
static_assert(sizeof(BlackboxFileHeader) == 64, "BlackboxFileHeader must be 64 bytes");

struct BlackboxFileEntry {
  uint32_t id         = 0;
  uint32_t samples    = 0;
  uint32_t durationMs = 0;
  uint32_t bytes      = 0;
  uint16_t sampleHz   = 0;
  uint16_t flags      = 0;
  float    angRollP   = 0.0f;
  float    rateRpP    = 0.0f;
  float    rateRpI    = 0.0f;
  float    rateRpD    = 0.0f;
  char     path[24]   = "";
};

class BlackboxLogger {
public:
  static constexpr uint32_t MAGIC            = 0x33584251UL; // "QBX3"
  static constexpr uint16_t VERSION          = 1;
  static constexpr uint8_t  MAX_FILES        = 20;
  static constexpr uint32_t MIN_SAVE_SAMPLES = 20;

  void begin(Stream &logOut);
  void initRamBuffer(Stream &logOut);

  // Core 1 (400 Hz loop)
  void startFlight(uint32_t nowUs, uint16_t sampleHz, const BlackboxPidSnapshot &pid);
  void pushTick(uint32_t nowUs, uint16_t loopUs,
                float rollDeg, float pitchDeg, float yawDeg,
                float tgtRollDeg, float tgtPitchDeg,
                const float gyroFilt[3], const float accFilt[3], const float pidOut[3],
                float magHdgDeg, const float magUt[3],
                float baroAltM, float baroVelMs, float baroHpa, float baroTempC,
                double gpsLat, double gpsLon, float gpsSpdKmh, uint8_t gpsSats,
                const uint16_t rcUs[6], const uint16_t escUs[4], float tpaScale,
                bool rxOk, bool mpuOk, bool magOk, bool baroOk, bool gpsFix,
                bool mixSat, uint8_t failsafe, uint8_t posFlags = 0);
  bool finishFlight();

  // Core 0 (khi !armed)
  bool savePendingToFs();
  void clearSavingPending() { savingPending_ = false; }
  String buildLogsJson();
  bool streamCsvHttp(WebServer &srv, const String &idArg);
  bool deleteFileById(uint32_t id);
  void clearAllFiles();
  void printSerialList(Stream &out);
  bool dumpSerialCsv(Stream &out, const String &idArg);
  bool dumpSerialB64(Stream &out, const String &idArg);

  bool     isRecording() const { return armedRec_; }
  bool     isBusy() const { return savingPending_ || ioBusy_; }
  bool     isSavingPending() const { return savingPending_; }
  bool     fsReady() const { return fsReady_; }
  bool     psramReady() const { return psramOk_; }
  uint32_t ramSampleCount() const { return ramCount_; }
  uint32_t activeSamples() const { return armedRec_ ? (adaptiveFull_ ? writeIdx_ : totalPushed_) : ramCount_; }
  uint32_t ramCapacity() const { return cap_; }
  uint8_t  fileCount() const { return fileCount_; }
  uint32_t lastSavedId() const { return lastSavedId_; }

private:
  bool     acquireIoGuard();
  void     releaseIoGuard();
  void     scanFiles();
  uint64_t fsTotalBytes() const;
  uint64_t fsUsedBytes() const;
  int      findFileIndex(uint32_t id) const;
  bool     removeFileAtIndex(uint8_t idx);
  void     makeHeader(BlackboxFileHeader &hdr, uint32_t count, uint32_t durationMs,
                      uint32_t flightId, uint16_t flags) const;
  bool     openSourceByArg(const String &idArg, bool &useRam, File &f,
                           BlackboxFileHeader &hdr, char *outCsvName, size_t nameCap);
  bool     readSourceSample(bool useRam, File &f, uint32_t idx, BlackboxSample &out) const;

  bool              fsReady_        = false;
  bool              psramOk_        = false;
  BlackboxSample        *buf_       = nullptr;
  BlackboxCompactSample *compactBuf_= nullptr;
  uint32_t          cap_            = 0;

  volatile bool     armedRec_       = false;
  volatile bool     savingPending_  = false;
  volatile bool     ioBusy_         = false;

  uint16_t          sampleHz_       = 100;
  uint16_t          divTarget_      = 4;
  uint16_t          divCnt_         = 0;
  uint32_t          armStartUs_     = 0;
  uint32_t          lastRelUs_      = 0;
  uint32_t          totalPushed_    = 0;
  uint32_t          writeIdx_       = 0;
  uint32_t          ramCount_       = 0;
  uint32_t          ramDurMs_       = 0;
  uint32_t          oldestIdx_      = 0;
  bool              ramWrapped_     = false;
  bool              adaptiveFull_   = false;
  bool              ramDecimated_   = false;
  BlackboxPidSnapshot pidSnap_{};

  BlackboxFileEntry files_[MAX_FILES];
  uint8_t           fileCount_      = 0;
  uint32_t          nextFlightId_   = 1;
  uint32_t          lastSavedId_    = 0;
};

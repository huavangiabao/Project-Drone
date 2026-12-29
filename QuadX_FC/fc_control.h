#pragma once
#include <Arduino.h>
#include "fc_types.h"
#include "sensor_mpu6050.h"
#include "blackbox.h"

struct SharedMagData {
  bool     ok         = false;
  bool     valid      = false;
  float    headingDeg = 0.0f;
  float    ut[3]      = {0, 0, 0};
  int16_t  raw[3]     = {0, 0, 0};
  uint32_t stampMs    = 0;
};

struct SharedBaroData {
  bool     ok       = false;
  float    altM     = 0.0f;
  float    velMs    = 0.0f;
  float    pressHpa = 1013.25f;
  float    tempC    = 25.0f;
  uint32_t stampMs  = 0;
};

struct SharedGpsData {
  bool     ok         = false;
  bool     fix        = false;
  uint8_t  sats       = 0;
  uint8_t  satsView   = 0;
  float    hdop       = 99.9f;
  double   lat        = 0.0;
  double   lon        = 0.0;
  float    altM       = 0.0f;
  float    spdKmh     = 0.0f;
  float    courseDeg  = 0.0f;
  uint32_t rxBytes    = 0;
  uint32_t nmeaOk     = 0;
  uint32_t fixStampMs = 0;
  uint32_t posSeq     = 0;
};

// Ep 4 ESC ve 1000us ngay khi khoi dong hoac chay Auto Calib ESC 1 lan khi cam pin
void fcControlPreInitSafeEsc();
void fcControlRunBootEscCal(Stream &logOut);

// Khoi tao PWM ESC, SBUS UART2, Mutex I2C0 va MPU6050
bool fcControlInit(const FcConfig &initialCfg, Stream &logOut);

// Cap nhat/doc cau hinh thread-safe giua Core 0 & Core 1
void fcControlSetConfig(const FcConfig &newCfg);
void fcControlGetConfig(FcConfig &outCfg);

// Day du lieu cam bien tu Core 0 sang Core 1
void fcControlUpdateMag(const SharedMagData &m);
void fcControlUpdateBaro(const SharedBaroData &b);
void fcControlUpdateGps(const SharedGpsData &g);

// Lenh hieu chuan, thu motor (chi khi DISARMED) & tien ich tu OLED / Web / CLI
bool fcControlRequestGyroCal();
bool fcControlRequestLevelCal();
void fcControlCancelGyroLevelCal();
void fcControlZeroYaw();
bool fcControlSetHomeHere();
void fcControlClearTrack();
size_t fcControlCopyTrackSince(uint32_t sinceSeq, GpsTrackPoint *outPts, size_t maxPts,
                               uint32_t &outHeadSeq, uint32_t &outOldestSeq,
                               bool &outHomeValid, double &outHomeLat, double &outHomeLon,
                               bool &outRthArrived);
void fcControlUpdateSbusInvert(uint8_t inv);
bool fcControlRequestMotorTest(uint8_t mask, uint16_t us);
bool fcControlRequestEscCal(uint8_t step); // 0=off, 1=max(2000), 2=min(1000), 3=auto(8s MAX->3.5s MIN)
void fcControlStopAllMotors();
bool fcControlIsMotorTestActive();
uint8_t fcControlPollEscCalEvent();        // 0=none, 1=switched_low, 2=auto_done

// Trang thai & tien trinh Calib Gyro / Level:
// tra ve 0=idle, 1=running, 2=done_ok, 3=fail_moved
uint8_t fcControlPollGyroCalStatus(uint8_t &outPct);
uint8_t fcControlPollLevelCalStatus(uint8_t &outPct);
void    fcControlSetCalBusy(bool busy);

// Snapshot Telemetry cho Core 0 (OLED, LED, Serial CLI)
void fcControlGetTelemetry(FcTelemetry &outTelem);

// Truy cap doi tuong Blackbox Logger (dung cho Core 0 luu/xuat log khi disarmed)
BlackboxLogger &fcControlBlackbox();

// Vong lap dieu khien bay 400 Hz tren Core 1
void fcControlStep(uint32_t nowUs, float dt);

// Mutex bao ve I2C0 (Wire) dung chung MPU6050 + QMC5883P + BMP280
bool fcI2c0Lock(uint32_t timeoutMs = 5);
void fcI2c0Unlock();

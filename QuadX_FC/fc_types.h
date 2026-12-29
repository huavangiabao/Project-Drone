#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"

enum FailsafeState : uint8_t {
  FS_NONE    = 0,
  FS_DESCEND = 1,
  FS_CUTOFF  = 2
};

enum FlightMode : uint8_t {
  MODE_ANGLE    = 0,
  MODE_POS_HOLD = 1,
  MODE_RTH      = 2
};

enum CalSeqState : uint8_t {
  CALSEQ_IDLE      = 0,
  CALSEQ_GYRO      = 1,
  CALSEQ_MAG_PREP  = 2,
  CALSEQ_MAG_1     = 3,
  CALSEQ_MAG_2     = 4,
  CALSEQ_MAG_3     = 5,
  CALSEQ_LVL_WAIT  = 6,
  CALSEQ_LVL_RUN   = 7,
  CALSEQ_DONE      = 8,
  CALSEQ_FAIL      = 9
};

enum ArmBlockBits : uint8_t {
  ARM_BLK_NONE     = 0,
  ARM_BLK_RX_LOST  = (1 << 0),
  ARM_BLK_NO_IMU   = (1 << 1),
  ARM_BLK_THROTTLE = (1 << 2),
  ARM_BLK_TILT     = (1 << 3),
  ARM_BLK_CAL      = (1 << 4),
  ARM_BLK_SW_HIGH  = (1 << 5)
};

struct FcConfig {
  // 1. Vong ngoai (Outer Angle PID -> deg/s)
  float angRollP;
  float angPitchP;
  float maxAngleDeg;
  float maxRateRpDps;

  // 2. Vong trong (Inner Rate PID Roll / Pitch)
  float rateRpP;
  float rateRpI;
  float rateRpD;
  float rateRpImax;

  // 3. Yaw PID (Outer Heading Hold + Inner Rate)
  float yawAngleP;
  float yawRateP;
  float yawRateI;
  float yawRateD;
  float maxYawRateDps;
  float yawHoldOn;      // 1.0 = Bat giu huong khi can Yaw o giua

  // 4. Loc nhieu & Complementary & RC curve
  float gyroLpfHz;
  float dLpfHz;
  float compTauSec;
  float rcDeadbandUs;
  float yawDeadbandUs;
  float rcExpo;

  // 5. TPA (Throttle PID Attenuation)
  float tpaBreakUs;     // Nguong ga bat dau giam P/D (vd 1350 us)
  float tpaRate;        // Ty le giam toi da o 2000 us (vd 0.40 = giam 40%)

  // 6. Hieu chuan luu NVS Flash: Gyro, Mat phang (Level), La ban (Mag)
  uint8_t gyroCalValid; // 1 = Da calib Gyro & luu NVS
  float   gyroBias[3];  // Bias [X, Y, Z] don vi deg/s

  uint8_t levelCalValid;// 1 = Da calib Mat phang & luu NVS
  float   levelRollDeg;
  float   levelPitchDeg;

  uint8_t magCalValid;  // 1 = Da calib La ban 3D & luu NVS
  float   magOffset[3]; // Hard-iron offset (raw LSB)
  float   magScale[3];  // Soft-iron scale
  float   magDeclDeg;   // Do lech tu khu vuc (deg)
  float   magBlendRate; // Toc do tron la ban vao Yaw (1/s)
  uint8_t magOrient;    // Huong lap PCB QMC5883P (0..11)

  // 7. Cau hinh RC SBUS & dau truc
  uint16_t rcLo[RX_NUM_CH];
  uint16_t rcMid[RX_NUM_CH];
  uint16_t rcHi[RX_NUM_CH];
  uint16_t rcStickLowUs;
  uint8_t  rcMap;       // 0=AETR, 1=TAER, 2=TEAR, 3=RETA
  uint8_t  sbusInvert;  // 1=Dao cuc phan cung UART2
  float    imuSign[3];  // [Roll, Pitch, Yaw]
  float    rcSign[3];   // [Roll, Pitch, Yaw]

  // 8. Blackbox (tan so ghi log: 10 / 20 / 25 / 50 / 100 / 200 / 400 Hz)
  uint16_t bbHz;

  // 9. GPS Position Hold & RTH (CH5 3 nac: <1250 Angle, 1250..1749 PosHold, >=1750 RTH)
  float    posP;          // Vong vi tri -> van toc (m/s moi met lech)
  float    posVelP;       // Vong van toc P (deg nghieng moi m/s)
  float    posVelI;       // Vong van toc I (bu gio deu)
  float    posVelD;       // Vong van toc D (ham vot lo)
  float    posMaxTiltDeg; // Goc nghieng toi da GPS duoc keo (deg)
  float    rthSpeedMs;    // Toc do bay ve Home trong che do RTH (m/s)
  uint8_t  gpsMinSats;    // So ve tinh toi thieu de bat PosHold/RTH
  float    gpsMaxHdop;    // HDOP toi da cho phep
};

struct GpsTrackPoint {
  uint32_t seq;
  uint32_t ms;
  int32_t  lat1e7;
  int32_t  lon1e7;
  int16_t  altDm;   // Do cao (0.1 m)
  int16_t  hdgDeg;  // Huong mui (deg)
  uint16_t spdDkmh; // Toc do (0.1 km/h)
  uint8_t  mode;    // FlightMode
  uint8_t  sats;
};

struct FcTelemetry {
  uint32_t ms;
  uint32_t loopDtUs;
  uint32_t loopOverrunCount;
  float    loopHz;

  bool     armed;
  uint8_t  modeReq;
  uint8_t  modeActive;
  uint8_t  failsafe;
  uint8_t  armBlockMask;
  bool     mixSaturated;

  bool     rxOk;
  bool     mpuOk;
  bool     magOk;
  bool     baroOk;
  bool     gpsOk;
  bool     gpsFix;

  // Trang thai hieu chuan NVS
  bool     gyroCalSaved;
  bool     levelCalSaved;
  bool     magCalSaved;

  // Goc & Cam bien
  float    rollDeg;
  float    pitchDeg;
  float    yawDeg;
  float    gyroDps[3];
  float    accG[3];
  float    imuTempC;

  float    magHeadingDeg;
  float    magUt[3];
  int16_t  magRaw[3];

  float    baroAltM;
  float    baroVelMs;
  float    baroPressHpa;
  float    baroTempC;

  uint8_t  gpsSats;
  uint8_t  gpsSatsView;
  float    gpsHdop;
  double   gpsLat;
  double   gpsLon;
  float    gpsAltM;
  float    gpsSpdKmh;

  // RC, ESC, PID & TPA
  uint16_t rcUs[RX_NUM_CH];
  uint16_t escUs[4];
  float    tpaScale;
  float    pidOut[3];
  float    tgtRollDeg;
  float    tgtPitchDeg;
  float    posErrNm;
  float    posErrEm;
  float    gpsVelN;
  float    gpsVelE;

  // Home & RTH & Track Sync
  bool     homeValid;
  bool     rthArrived;
  double   homeLat;
  double   homeLon;
  double   holdLat;
  double   holdLon;
  float    homeDistM;
  float    homeBrgDeg;
  uint32_t trackSeq;

  // Blackbox
  bool     bbRec;
  uint32_t bbSamples;

  // ESC Calibration live state (0=off, 1=man_high, 2=man_low, 3=auto_high, 4=auto_low)
  uint8_t  escCalStep;
  uint16_t escCalRemMs;
};

inline float clampf(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline void setDefaultFcConfig(FcConfig &c) {
  c.angRollP      = 4.20f;
  c.angPitchP     = 4.80f;
  c.maxAngleDeg   = 30.0f;
  c.maxRateRpDps  = 200.0f;

  c.rateRpP       = 1.05f;
  c.rateRpI       = 0.80f;
  c.rateRpD       = 0.016f;
  c.rateRpImax    = 60.0f;

  c.yawAngleP     = 3.20f;
  c.yawRateP      = 1.80f;
  c.yawRateI      = 0.55f;
  c.yawRateD      = 0.0f;
  c.maxYawRateDps = 150.0f;
  c.yawHoldOn     = 1.0f;

  c.gyroLpfHz     = 42.0f;
  c.dLpfHz        = 16.0f;
  c.compTauSec    = 3.80f;
  c.rcDeadbandUs  = 60.0f;
  c.yawDeadbandUs = 25.0f;
  c.rcExpo        = 0.25f;

  c.tpaBreakUs    = 1550.0f;
  c.tpaRate       = 0.30f;

  c.gyroCalValid  = 0;
  for (int i = 0; i < 3; ++i) c.gyroBias[i] = 0.0f;

  c.levelCalValid = 0;
  c.levelRollDeg  = 0.0f;
  c.levelPitchDeg = 0.0f;

  c.magCalValid   = 0;
  for (int i = 0; i < 3; ++i) {
    c.magOffset[i] = 0.0f;
    c.magScale[i]  = 1.0f;
  }
  c.magDeclDeg    = -1.0f;
  c.magBlendRate  = 0.15f;
  c.magOrient     = MAG_DEFAULT_ORIENT;

  for (int i = 0; i < RX_NUM_CH; ++i) {
    c.rcLo[i]  = 1000;
    c.rcMid[i] = 1500;
    c.rcHi[i]  = 2000;
  }
  c.rcStickLowUs  = 1050;
  c.rcMap         = 0;
  c.sbusInvert    = RX_SBUS_INVERT;

  c.imuSign[0] = ROLL_IMU_SIGN;
  c.imuSign[1] = PITCH_IMU_SIGN;
  c.imuSign[2] = YAW_IMU_SIGN;
  c.rcSign[0]  = ROLL_RC_SIGN;
  c.rcSign[1]  = PITCH_RC_SIGN;
  c.rcSign[2]  = YAW_RC_SIGN;
  c.bbHz       = 100;

  c.posP          = 0.58f;
  c.posVelP       = 3.80f;
  c.posVelI       = 0.65f;
  c.posVelD       = 0.22f;
  c.posMaxTiltDeg = 12.0f;
  c.rthSpeedMs    = 4.0f;
  c.gpsMinSats    = 6;
  c.gpsMaxHdop    = 3.5f;
}

inline void sanitizeFcConfig(FcConfig &c) {
  FcConfig d;
  setDefaultFcConfig(d);
  auto san = [](float v, float lo, float hi, float def) -> float {
    if (!isfinite(v)) return def;
    return (v < lo) ? lo : ((v > hi) ? hi : v);
  };

  c.angRollP      = san(c.angRollP,      0.0f, 15.0f, d.angRollP);
  c.angPitchP     = san(c.angPitchP,     0.0f, 15.0f, d.angPitchP);
  c.maxAngleDeg   = san(c.maxAngleDeg,   5.0f, 55.0f, d.maxAngleDeg);
  c.maxRateRpDps  = san(c.maxRateRpDps,  40.0f, 500.0f, d.maxRateRpDps);

  c.rateRpP       = san(c.rateRpP,       0.0f, 8.0f,   d.rateRpP);
  c.rateRpI       = san(c.rateRpI,       0.0f, 5.0f,   d.rateRpI);
  c.rateRpD       = san(c.rateRpD,       0.0f, 0.5f,   d.rateRpD);
  c.rateRpImax    = san(c.rateRpImax,    0.0f, 150.0f, d.rateRpImax);

  c.yawAngleP     = san(c.yawAngleP,     0.0f, 12.0f, d.yawAngleP);
  c.yawRateP      = san(c.yawRateP,      0.0f, 10.0f, d.yawRateP);
  c.yawRateI      = san(c.yawRateI,      0.0f, 4.0f,  d.yawRateI);
  c.yawRateD      = san(c.yawRateD,      0.0f, 0.5f,  d.yawRateD);
  c.maxYawRateDps = san(c.maxYawRateDps, 30.0f, 360.0f, d.maxYawRateDps);
  c.yawHoldOn     = (c.yawHoldOn >= 0.5f) ? 1.0f : 0.0f;

  c.gyroLpfHz     = san(c.gyroLpfHz,     20.0f, 180.0f, d.gyroLpfHz);
  c.dLpfHz        = san(c.dLpfHz,        10.0f, 120.0f, d.dLpfHz);
  c.compTauSec    = san(c.compTauSec,    0.1f,  5.0f,   d.compTauSec);
  c.rcDeadbandUs  = san(c.rcDeadbandUs,  0.0f,  100.0f, d.rcDeadbandUs);
  c.yawDeadbandUs = san(c.yawDeadbandUs, 0.0f,  100.0f, d.yawDeadbandUs);
  c.rcExpo        = san(c.rcExpo,        0.0f,  0.8f,   d.rcExpo);

  c.tpaBreakUs    = san(c.tpaBreakUs,    1050.0f, 1950.0f, d.tpaBreakUs);
  c.tpaRate       = san(c.tpaRate,       0.0f,    0.85f,   d.tpaRate);

  c.gyroCalValid  = (c.gyroCalValid != 0) ? 1 : 0;
  for (int i = 0; i < 3; ++i) {
    c.gyroBias[i] = san(c.gyroBias[i], -50.0f, 50.0f, 0.0f);
  }

  c.levelCalValid = (c.levelCalValid != 0) ? 1 : 0;
  c.levelRollDeg  = san(c.levelRollDeg,  -15.0f, 15.0f, 0.0f);
  c.levelPitchDeg = san(c.levelPitchDeg, -15.0f, 15.0f, 0.0f);

  c.magCalValid   = (c.magCalValid != 0) ? 1 : 0;
  for (int i = 0; i < 3; ++i) {
    c.magOffset[i] = san(c.magOffset[i], -20000.0f, 20000.0f, 0.0f);
    c.magScale[i]  = san(c.magScale[i],  0.2f, 5.0f, 1.0f);
  }
  c.magDeclDeg    = san(c.magDeclDeg,    -180.0f, 180.0f, d.magDeclDeg);
  c.magBlendRate  = san(c.magBlendRate,  0.0f,    2.0f,   d.magBlendRate);
  if (c.magOrient > 11) c.magOrient = MAG_DEFAULT_ORIENT;

  for (int i = 0; i < RX_NUM_CH; ++i) {
    if (c.rcLo[i]  < 800  || c.rcLo[i]  > 1400) c.rcLo[i]  = 1000;
    if (c.rcMid[i] < 1300 || c.rcMid[i] > 1700) c.rcMid[i] = 1500;
    if (c.rcHi[i]  < 1600 || c.rcHi[i]  > 2200) c.rcHi[i]  = 2000;
    if (c.rcMid[i] <= c.rcLo[i] + 50 || c.rcHi[i] <= c.rcMid[i] + 50) {
      c.rcLo[i] = 1000; c.rcMid[i] = 1500; c.rcHi[i] = 2000;
    }
  }
  if (c.rcStickLowUs < 900 || c.rcStickLowUs > 1300) c.rcStickLowUs = d.rcStickLowUs;
  if (c.rcMap > 3) c.rcMap = 0;
  c.sbusInvert = (c.sbusInvert != 0) ? 1 : 0;

  for (int i = 0; i < 3; ++i) {
    c.imuSign[i] = (c.imuSign[i] < 0.0f) ? -1.0f : 1.0f;
    c.rcSign[i]  = (c.rcSign[i]  < 0.0f) ? -1.0f : 1.0f;
  }
  if (c.bbHz >= 300) c.bbHz = 400;
  else if (c.bbHz >= 150) c.bbHz = 200;
  else if (c.bbHz >= 75) c.bbHz = 100;
  else if (c.bbHz >= 38) c.bbHz = 50;
  else if (c.bbHz >= 22) c.bbHz = 25;
  else if (c.bbHz >= 15) c.bbHz = 20;
  else c.bbHz = 10;

  c.posP          = san(c.posP,          0.1f, 3.0f,  d.posP);
  c.posVelP       = san(c.posVelP,       0.5f, 8.0f,  d.posVelP);
  c.posVelI       = san(c.posVelI,       0.0f, 3.0f,  d.posVelI);
  c.posVelD       = san(c.posVelD,       0.0f, 2.0f,  d.posVelD);
  c.posMaxTiltDeg = san(c.posMaxTiltDeg, 4.0f, 22.0f, d.posMaxTiltDeg);
  c.rthSpeedMs    = san(c.rthSpeedMs,    1.5f, 8.0f,  d.rthSpeedMs);
  if (c.gpsMinSats < 4 || c.gpsMinSats > 12) c.gpsMinSats = d.gpsMinSats;
  c.gpsMaxHdop    = san(c.gpsMaxHdop,    1.0f, 6.0f,  d.gpsMaxHdop);
}

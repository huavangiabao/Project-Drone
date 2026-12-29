#include "fc_control.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include <HardwareSerial.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

namespace {
constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float DEG_TO_RAD_F = 0.0174532925f;

struct BiquadLpf {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;

  void configure(float fs, float fc) {
    fc = clampf(fc, 5.0f, fs * 0.45f);
    const float w0 = 2.0f * (float)M_PI * fc / fs;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float alpha = sw / (2.0f * 0.70710678f);
    const float a0 = 1.0f + alpha;
    b0 = (1.0f - cw) * 0.5f / a0;
    b1 = (1.0f - cw) / a0;
    b2 = b0;
    a1 = -2.0f * cw / a0;
    a2 = (1.0f - alpha) / a0;
  }

  void reset(float v = 0.0f) {
    z1 = (1.0f - b0) * v;
    z2 = (b2 - a2) * v;
  }

  float apply(float x) {
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

// Dong bo Core 0 <-> Core 1
portMUX_TYPE      g_ctrlMux   = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t g_i2c0Mutex = nullptr;

FcConfig          g_cfgShared;
FcConfig          g_cfg;
volatile uint32_t g_cfgRev        = 0;
uint32_t          g_appliedCfgRev = 0xFFFFFFFFUL;

SharedMagData     g_magShared;
SharedBaroData    g_baroShared;
SharedGpsData     g_gpsShared;
FcTelemetry       g_telemShared;

// ----------------------------------------------------------------------------
// RX MC7RE V2 (SBUS UART2 @ 100000 8E2, hardware inverted)
// ----------------------------------------------------------------------------
HardwareSerial g_sbusSerial(2);
uint8_t  g_sbusBuf[25]      = {0};
uint8_t  g_sbusIdx          = 0;
uint32_t g_sbusLastByteUs   = 0;
uint32_t g_sbusLastOkUs     = 0;
bool     g_sbusFailsafeFlag = false;
volatile int8_t g_reqSbusInvert = -1;
uint16_t g_sbusChUs[RX_NUM_CH] = {1500, 1500, 1000, 1500, 1000, 1000};

const uint8_t kRcMapIdx[4][4] = {
  {0, 1, 2, 3}, // 0: AETR
  {1, 2, 0, 3}, // 1: TAER
  {2, 1, 0, 3}, // 2: TEAR
  {0, 1, 3, 2}  // 3: RETA
};

inline uint16_t sbusRawToUs(uint16_t raw) {
  return (uint16_t)constrain((int)lroundf(1500.0f + ((float)raw - 992.0f) * 0.625f),
                             RX_MIN_VALID_US, RX_MAX_VALID_US);
}

void pollSbusInput(uint32_t nowUs) {
  if (g_reqSbusInvert >= 0) {
    const bool inv = (g_reqSbusInvert != 0);
    g_reqSbusInvert = -1;
    g_sbusIdx = 0;
    g_sbusSerial.end();
    g_sbusSerial.setRxBufferSize(256);
    g_sbusSerial.begin(100000, SERIAL_8E2, RX_SBUS_PIN, -1, inv);
  }
  if (g_sbusIdx > 0 && (uint32_t)(nowUs - g_sbusLastByteUs) > 5500UL) {
    g_sbusIdx = 0;
  }

  while (g_sbusSerial.available() > 0) {
    const int v = g_sbusSerial.read();
    if (v < 0) break;
    const uint8_t b = (uint8_t)v;
    g_sbusLastByteUs = nowUs;

    if (g_sbusIdx == 0 && b != 0x0F) continue;

    g_sbusBuf[g_sbusIdx++] = b;
    if (g_sbusIdx == 25) {
      const uint8_t foot = g_sbusBuf[24];
      const bool validFooter = (foot == 0x00) || ((foot & 0x0F) == 0x04);
      if (!validFooter) {
        uint8_t nextStart = 25;
        for (uint8_t k = 1; k < 25; ++k) {
          if (g_sbusBuf[k] == 0x0F) {
            nextStart = k;
            break;
          }
        }
        if (nextStart < 25) {
          const uint8_t rem = (uint8_t)(25 - nextStart);
          memmove(g_sbusBuf, g_sbusBuf + nextStart, rem);
          g_sbusIdx = rem;
        } else {
          g_sbusIdx = 0;
        }
        continue;
      }

      uint16_t raw[6];
      raw[0] = (uint16_t)((g_sbusBuf[1]       | (g_sbusBuf[2] << 8))                          & 0x07FF);
      raw[1] = (uint16_t)(((g_sbusBuf[2] >> 3) | (g_sbusBuf[3] << 5))                         & 0x07FF);
      raw[2] = (uint16_t)(((g_sbusBuf[3] >> 6) | (g_sbusBuf[4] << 2) | (g_sbusBuf[5] << 10)) & 0x07FF);
      raw[3] = (uint16_t)(((g_sbusBuf[5] >> 1) | (g_sbusBuf[6] << 7))                         & 0x07FF);
      raw[4] = (uint16_t)(((g_sbusBuf[6] >> 4) | (g_sbusBuf[7] << 4))                         & 0x07FF);
      raw[5] = (uint16_t)(((g_sbusBuf[7] >> 7) | (g_sbusBuf[8] << 1) | (g_sbusBuf[9] << 9))  & 0x07FF);

      const uint8_t flags = g_sbusBuf[23];
      const bool fsFlag = (flags & 0x08) != 0;
      g_sbusFailsafeFlag = fsFlag;

      if (!fsFlag) {
        for (int i = 0; i < RX_NUM_CH; ++i) {
          g_sbusChUs[i] = sbusRawToUs(raw[i]);
        }
        g_sbusLastOkUs = nowUs;
      }
      g_sbusIdx = 0;
    }
  }
}

// ----------------------------------------------------------------------------
// 4 ESC QuadX PWM 400 Hz (FL=GPIO7 CW, FR=GPIO12 CCW, BL=GPIO6 CCW, BR=GPIO13 CW)
// ----------------------------------------------------------------------------
const uint8_t kEscPins[4]   = { ESC_FL_PIN, ESC_FR_PIN, ESC_BL_PIN, ESC_BR_PIN };
uint16_t      g_escOut[4]   = { ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US };
bool          g_escAttached = false;
bool          g_escAttachOk = false;

bool attachEsc(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  return ledcAttach(pin, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
#else
  const double freq = ledcSetup(ch, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  if (freq <= 0.0) return false;
  ledcAttachPin(pin, ch);
  return true;
#endif
}

bool ensureEscAttached() {
  if (g_escAttached) return g_escAttachOk;
  bool ok = true;
  for (uint8_t i = 0; i < 4; ++i) {
    if (!attachEsc(kEscPins[i], i)) ok = false;
  }
  g_escAttached = true;
  g_escAttachOk = ok;
  return ok;
}

void writeEscUs(uint8_t idx, uint16_t us) {
  us = (uint16_t)constrain((int)us, ESC_MIN_US, ESC_MAX_US);
  g_escOut[idx] = us;
  const uint32_t maxDuty = (1UL << ESC_PWM_RES_BITS) - 1UL;
  const uint32_t duty = (uint32_t)(((uint64_t)us * ESC_PWM_FREQ_HZ * maxDuty + 500000ULL) / 1000000ULL);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(kEscPins[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

void writeAllEscUs(uint16_t us) {
  for (uint8_t i = 0; i < 4; ++i) writeEscUs(i, us);
}

// ----------------------------------------------------------------------------
// IMU, Attitude & Control State
// ----------------------------------------------------------------------------
Mpu6050Sensor g_mpu;
bool          g_mpuOk         = false;
uint8_t       g_mpuFailStreak = 0;

BiquadLpf     g_gyroLpf[3];
BiquadLpf     g_dTermLpf[3];
float         g_gyroFilt[3]   = {0, 0, 0};
float         g_accFilt[3]    = {0, 0, 1};
float         g_prevGyro[3]   = {0, 0, 0};
bool          g_filtInit      = false;

float         g_rollDeg       = 0.0f;
float         g_pitchDeg      = 0.0f;
float         g_yawDeg        = 0.0f;
bool          g_attInit       = false;
bool          g_yawMagSeeded  = false;
float         g_lastRawGyro[3]= {0, 0, 0};
float         g_lastAcc[3]    = {0, 0, 1};
float         g_magBaseUtNorm = 0.0f;
float         g_lastThrottleUs = (float)ESC_MIN_US;

// Phat hien cat canh / ha canh cho GPS PosHold
bool          g_airborne        = false;
uint32_t      g_landWaitUs      = 0;

// GPS Position Hold / RTH (CH5: <1250 Angle, 1250..1749 PosHold, >=1750 RTH)
bool          g_posHoldInit     = false;
bool          g_prevUseRth      = false;
double        g_holdLat         = 0.0;
double        g_holdLon         = 0.0;
bool          g_homeValid       = false;
bool          g_homeLocked      = false;
bool          g_rthArrived      = false;
double        g_homeLat         = 0.0;
double        g_homeLon         = 0.0;
float         g_homeDistM       = 0.0f;
float         g_homeBrgDeg      = 0.0f;
double        g_prevGpsLat      = 0.0;
double        g_prevGpsLon      = 0.0;
uint32_t      g_prevGpsStampMs  = 0;
uint32_t      g_prevGpsPosSeq   = 0;
float         g_gpsVelN         = 0.0f;
float         g_gpsVelE         = 0.0f;
float         g_posVelIntN      = 0.0f;
float         g_posVelIntE      = 0.0f;
float         g_posVelDerivN    = 0.0f;
float         g_posVelDerivE    = 0.0f;
uint32_t      g_posBrakeUntilMs = 0;
float         g_posErrNm        = 0.0f;
float         g_posErrEm        = 0.0f;
float         g_posRollDeg      = 0.0f;
float         g_posPitchDeg     = 0.0f;

// Ring buffer quy dao GPS trong RAM de dong bo lai Map khi mat roi ket noi lai Wi-Fi
constexpr size_t GPS_TRACK_CAP  = 1024;
GpsTrackPoint g_trackRing[GPS_TRACK_CAP];
uint32_t      g_trackHeadSeq    = 0;
uint32_t      g_trackLastMs     = 0;
uint32_t      g_trackLastGpsSeq = 0;
double        g_trackLastLat    = 0.0;
double        g_trackLastLon    = 0.0;
uint8_t       g_trackLastMode   = 255;

void resetTrackLocked() {
  g_trackHeadSeq    = 0;
  g_trackLastMs     = 0;
  g_trackLastGpsSeq = 0;
  g_trackLastLat    = 0.0;
  g_trackLastLon    = 0.0;
  g_trackLastMode   = 255;
}

void pushTrackLocked(uint32_t nowMs, const SharedGpsData &gps, float baroAltM,
                     float magHdgDeg, uint8_t modeActive, bool armed) {
  if (!gps.fix || (gps.lat == 0.0 && gps.lon == 0.0)) return;
  bool shouldPush = false;
  if (g_trackHeadSeq == 0) {
    shouldPush = true;
  } else if (armed) {
    if (modeActive != g_trackLastMode) {
      shouldPush = true;
    } else if (gps.posSeq != g_trackLastGpsSeq) {
      const float dN = (float)((gps.lat - g_trackLastLat) * 111319.5);
      const float dE = (float)((gps.lon - g_trackLastLon) * 111319.5 * cos(gps.lat * DEG_TO_RAD_F));
      const float movedM = hypotf(dN, dE);
      if ((nowMs - g_trackLastMs) >= 900UL || (movedM >= 2.0f && (nowMs - g_trackLastMs) >= 400UL)) {
        shouldPush = true;
      }
    }
  }
  if (!shouldPush) return;

  const uint32_t nextSeq = g_trackHeadSeq + 1UL;
  GpsTrackPoint &pt = g_trackRing[(nextSeq - 1UL) % GPS_TRACK_CAP];
  pt.seq     = nextSeq;
  pt.ms      = nowMs;
  pt.lat1e7  = (int32_t)llround(gps.lat * 1e7);
  pt.lon1e7  = (int32_t)llround(gps.lon * 1e7);
  pt.altDm   = (int16_t)constrain((int)lroundf(baroAltM * 10.0f), -32000, 32000);
  int hdg    = (int)lroundf(magHdgDeg) % 360;
  if (hdg < 0) hdg += 360;
  pt.hdgDeg  = (int16_t)hdg;
  pt.spdDkmh = (uint16_t)constrain((int)lroundf(gps.spdKmh * 10.0f), 0, 65000);
  pt.mode    = modeActive;
  pt.sats    = gps.sats;

  g_trackHeadSeq    = nextSeq;
  g_trackLastMs     = nowMs;
  g_trackLastGpsSeq = gps.posSeq;
  g_trackLastLat    = gps.lat;
  g_trackLastLon    = gps.lon;
  g_trackLastMode   = modeActive;
}

float         g_rateInt[3]        = {0, 0, 0};
float         g_yawHoldTarget     = 0.0f;
bool          g_yawHoldValid      = false;
uint32_t      g_yawStickLastUs    = 0;
bool          g_yawRunaway        = false;
uint32_t      g_yawRunawaySinceUs = 0;
bool          g_yawWasHold        = false;
float         g_yawRateTargetPrev = 0.0f;
float         g_yawExitOffset     = 0.0f;
float         g_lastPidYawOut     = 0.0f;

bool          g_armed          = false;
bool          g_armSwitchLock  = false;
uint8_t       g_disarmDebounce = 0;
uint8_t       g_failsafe       = FS_NONE;
uint32_t      g_rxLostSinceUs  = 0;
float         g_fsThrottleUs   = (float)ESC_MIN_US;

// Calibration states (Gyro & Level)
volatile bool    g_reqGyroCal     = false;
volatile bool    g_reqLevelCal    = false;
volatile bool    g_cancelCalReq   = false;
volatile uint8_t g_gyroCalStatus  = 0; // 0=idle, 1=run, 2=ok, 3=fail
volatile uint8_t g_gyroCalPct     = 0;
volatile uint8_t g_levelCalStatus = 0;
volatile uint8_t g_levelCalPct    = 0;
volatile bool    g_calBusyExt     = false;

bool     g_gyroCalActive = false;
uint16_t g_gyroCalCount  = 0;
double   g_gyroCalSum[3] = {0, 0, 0};
float    g_gyroCalMin[3] = {0, 0, 0};
float    g_gyroCalMax[3] = {0, 0, 0};

bool     g_levelCalActive = false;
bool     g_levelCalMoved  = false;
uint16_t g_levelCalCount  = 0;
double   g_levelSumR = 0.0, g_levelSumP = 0.0;

uint32_t          g_loopOverruns = 0;
volatile bool     g_reqZeroYaw   = false;
bool              g_mixSaturated = false;
bool              g_rpSaturated  = false;
bool              g_yawSaturated = false;

volatile bool     g_motorTestActive = false;
volatile uint8_t  g_motorTestMask   = 0;
volatile uint16_t g_motorTestUs     = ESC_MIN_US;
volatile uint32_t g_motorTestEndMs  = 0;

volatile uint8_t  g_escCalStep      = 0;  // 0=off, 1=man_high, 2=man_low, 3=auto_high, 4=auto_low
volatile uint32_t g_escCalEndMs     = 0;
volatile uint8_t  g_escCalEvent     = 0;  // 0=none, 1=auto_low, 2=auto_done

BlackboxLogger    g_blackbox;

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------
float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

float normalizeRcChannel(uint16_t rawUs, uint16_t lo, uint16_t mid, uint16_t hi,
                         float deadbandUs, float expo) {
  const float delta = (float)rawUs - (float)mid;
  if (fabsf(delta) <= deadbandUs) return 0.0f;

  float norm = 0.0f;
  if (delta > 0.0f) {
    const float span = (float)hi - (float)mid - deadbandUs;
    norm = (span > 20.0f) ? ((delta - deadbandUs) / span) : 0.0f;
  } else {
    const float span = (float)mid - (float)lo - deadbandUs;
    norm = (span > 20.0f) ? ((delta + deadbandUs) / span) : 0.0f;
  }
  norm = clampf(norm, -1.0f, 1.0f);
  if (expo > 0.001f) {
    norm = norm * (1.0f - expo) + (norm * norm * norm) * expo;
  }
  return norm;
}

float mapRcThrottleUs(uint16_t rawUs, uint16_t loUs, uint16_t hiUs) {
  if (hiUs <= loUs + 50) {
    return clampf((float)rawUs, (float)ESC_MIN_US, (float)ESC_MAX_US);
  }
  const float frac = clampf(((float)rawUs - (float)loUs) / (float)(hiUs - loUs), 0.0f, 1.0f);
  return (float)ESC_MIN_US + frac * (float)(ESC_MAX_US - ESC_MIN_US);
}

void applyConfigIfNeeded() {
  uint32_t rev = g_cfgRev;
  if (rev == g_appliedCfgRev) return;

  const float prevImuSign[3] = { g_cfg.imuSign[0], g_cfg.imuSign[1], g_cfg.imuSign[2] };
  const float prevLvlR = g_cfg.levelRollDeg;
  const float prevLvlP = g_cfg.levelPitchDeg;
  const uint8_t prevMagValid = g_cfg.magCalValid;
  const bool hadPrev = (g_appliedCfgRev != 0xFFFFFFFFUL);

  portENTER_CRITICAL(&g_ctrlMux);
  g_cfg = g_cfgShared;
  rev = g_cfgRev;
  portEXIT_CRITICAL(&g_ctrlMux);

  if (hadPrev && g_attInit && !g_levelCalActive) {
    const float dR = g_cfg.levelRollDeg - prevLvlR;
    const float dP = g_cfg.levelPitchDeg - prevLvlP;
    if (fabsf(dR) > 1e-4f) g_rollDeg  = clampf(g_rollDeg - dR, -180.0f, 180.0f);
    if (fabsf(dP) > 1e-4f) g_pitchDeg = clampf(g_pitchDeg - dP, -180.0f, 180.0f);
  }
  if (g_cfg.magCalValid && !prevMagValid) {
    g_yawMagSeeded = false;
  }

  const float fs = 1000000.0f / (float)LOOP_PERIOD_US;
  for (int i = 0; i < 3; ++i) {
    g_gyroLpf[i].configure(fs, g_cfg.gyroLpfHz);
    g_dTermLpf[i].configure(fs, g_cfg.dLpfHz);
    if (hadPrev && fabsf(g_cfg.imuSign[i] - prevImuSign[i]) > 0.5f) {
      g_attInit = false;
      g_yawMagSeeded = false;
      g_filtInit = false;
      g_rateInt[i] = 0.0f;
    }
  }
  g_appliedCfgRev = rev;
}

void resetControllers() {
  for (int i = 0; i < 3; ++i) {
    g_rateInt[i] = 0.0f;
    g_prevGyro[i] = g_gyroFilt[i];
    g_dTermLpf[i].reset(0.0f);
  }
  g_yawHoldValid = false;
  g_yawStickLastUs = (uint32_t)esp_timer_get_time();
  g_yawRunaway = false;
  g_yawRunawaySinceUs = 0;
  g_yawWasHold = false;
  g_yawRateTargetPrev = 0.0f;
  g_yawExitOffset = 0.0f;
  g_lastPidYawOut = 0.0f;
  g_mixSaturated = false;
  g_rpSaturated = false;
  g_yawSaturated = false;

  g_airborne = false;
  g_landWaitUs = 0;

  g_posHoldInit     = false;
  g_prevUseRth      = false;
  g_rthArrived      = false;
  g_holdLat         = 0.0;
  g_holdLon         = 0.0;
  g_prevGpsLat      = 0.0;
  g_prevGpsLon      = 0.0;
  g_prevGpsStampMs  = 0;
  g_prevGpsPosSeq   = 0;
  g_gpsVelN         = 0.0f;
  g_gpsVelE         = 0.0f;
  g_posVelIntN      = 0.0f;
  g_posVelIntE      = 0.0f;
  g_posVelDerivN    = 0.0f;
  g_posVelDerivE    = 0.0f;
  g_posBrakeUntilMs = 0;
  g_posErrNm        = 0.0f;
  g_posErrEm        = 0.0f;
  g_posRollDeg      = 0.0f;
  g_posPitchDeg     = 0.0f;
}

void mixQuadX(float throttleUs, float outRoll, float outPitch, float outYaw, uint16_t outEsc[4]) {
  // QuadX:
  //   FL (0, CW ): +Pitch +Roll -Yaw
  //   FR (1, CCW): +Pitch -Roll +Yaw
  //   BL (2, CCW): -Pitch +Roll +Yaw
  //   BR (3, CW ): -Pitch -Roll -Yaw
  // Uu tien bao toan Roll & Pitch truoc, sau do gioi han Yaw trong khoang du con lai
  // (cho phep dich ga tap the toi da kMaxYawShift us de Yaw khong mat hoan toan o ga cao).
  const float lo = (float)ESC_ARM_IDLE_US;
  const float hi = (float)ESC_MAX_US;
  const float availSpan = hi - lo;
  constexpr float kMaxYawShift = 60.0f;

  float rp[4];
  rp[0] = throttleUs + outPitch + outRoll;
  rp[1] = throttleUs + outPitch - outRoll;
  rp[2] = throttleUs - outPitch + outRoll;
  rp[3] = throttleUs - outPitch - outRoll;

  bool rpSat = false;
  float rpMax = rp[0], rpMin = rp[0];
  for (int i = 1; i < 4; ++i) {
    if (rp[i] > rpMax) rpMax = rp[i];
    if (rp[i] < rpMin) rpMin = rp[i];
  }
  const float rpSpan = rpMax - rpMin;
  if (rpSpan > availSpan && rpSpan > 1.0f) {
    const float scale = availSpan / rpSpan;
    for (int i = 0; i < 4; ++i) rp[i] = throttleUs + (rp[i] - throttleUs) * scale;
    rpMax = rpMin = rp[0];
    for (int i = 1; i < 4; ++i) {
      if (rp[i] > rpMax) rpMax = rp[i];
      if (rp[i] < rpMin) rpMin = rp[i];
    }
    rpSat = true;
  }
  if (rpMax > hi) {
    const float shift = rpMax - hi;
    for (int i = 0; i < 4; ++i) rp[i] -= shift;
    rpSat = true;
  } else if (rpMin < lo) {
    const float shift = lo - rpMin;
    for (int i = 0; i < 4; ++i) rp[i] += shift;
    rpSat = true;
  }

  // Nhom CCW (+Yaw): FR(1), BL(2); Nhom CW (-Yaw): FL(0), BR(3)
  const float maxP = fmaxf(rp[1], rp[2]);
  const float minP = fminf(rp[1], rp[2]);
  const float maxN = fmaxf(rp[0], rp[3]);
  const float minN = fminf(rp[0], rp[3]);

  const float yPosMax = fmaxf(0.0f, fminf(0.5f * (availSpan - (maxP - minN)),
                                           fminf((hi + kMaxYawShift) - maxP, minN - (lo - kMaxYawShift))));
  const float yNegMax = fmaxf(0.0f, fminf(0.5f * (availSpan - (maxN - minP)),
                                           fminf((hi + kMaxYawShift) - maxN, minP - (lo - kMaxYawShift))));
  const float yUsed = clampf(outYaw, -yNegMax, yPosMax);
  const bool yawSat = (fabsf(yUsed - outYaw) > 0.5f);

  float m[4];
  m[0] = rp[0] - yUsed;
  m[1] = rp[1] + yUsed;
  m[2] = rp[2] + yUsed;
  m[3] = rp[3] - yUsed;

  float maxVal = m[0], minVal = m[0];
  for (int i = 1; i < 4; ++i) {
    if (m[i] > maxVal) maxVal = m[i];
    if (m[i] < minVal) minVal = m[i];
  }
  if (maxVal > hi) {
    const float shift = maxVal - hi;
    for (int i = 0; i < 4; ++i) m[i] -= shift;
  } else if (minVal < lo) {
    const float shift = lo - minVal;
    for (int i = 0; i < 4; ++i) m[i] += shift;
  }

  g_rpSaturated  = rpSat;
  g_yawSaturated = yawSat;
  g_mixSaturated = (rpSat || yawSat);

  for (int i = 0; i < 4; ++i) {
    outEsc[i] = (uint16_t)constrain((int)lroundf(m[i]), ESC_ARM_IDLE_US, ESC_MAX_US);
  }
}

void publishTelemetry(float dt, bool armed, uint8_t modeReq, uint8_t modeActive,
                      bool rxOk, const SharedMagData &mag,
                      const SharedBaroData &baro, const SharedGpsData &gps,
                      const uint16_t rcUs[RX_NUM_CH], float tpaScale,
                      const float pidOut[3], float tgtR, float tgtP, uint8_t armBlk) {
  portENTER_CRITICAL(&g_ctrlMux);
  g_telemShared.ms = millis();
  g_telemShared.loopDtUs = (uint32_t)(dt * 1e6f);
  g_telemShared.loopOverrunCount = g_loopOverruns;
  g_telemShared.loopHz = (dt > 1e-5f) ? (1.0f / dt) : 0.0f;

  g_telemShared.armed = armed;
  g_telemShared.modeReq = modeReq;
  g_telemShared.modeActive = modeActive;
  g_telemShared.failsafe = g_failsafe;
  g_telemShared.armBlockMask = armBlk;
  g_telemShared.mixSaturated = g_mixSaturated;

  g_telemShared.rxOk = rxOk;
  g_telemShared.mpuOk = g_mpuOk && (g_mpuFailStreak < 10);
  g_telemShared.magOk = mag.ok;
  g_telemShared.baroOk = baro.ok;
  g_telemShared.gpsOk = gps.ok;
  g_telemShared.gpsFix = gps.fix;

  g_telemShared.gyroCalSaved  = (g_cfg.gyroCalValid != 0);
  g_telemShared.levelCalSaved = (g_cfg.levelCalValid != 0);
  g_telemShared.magCalSaved   = (g_cfg.magCalValid != 0);

  g_telemShared.rollDeg = g_rollDeg;
  g_telemShared.pitchDeg = g_pitchDeg;
  g_telemShared.yawDeg = g_yawDeg;
  for (int i = 0; i < 3; ++i) {
    g_telemShared.gyroDps[i] = g_gyroFilt[i];
    g_telemShared.accG[i] = g_accFilt[i];
    g_telemShared.magUt[i] = mag.ut[i];
    g_telemShared.magRaw[i] = mag.raw[i];
    g_telemShared.pidOut[i] = pidOut[i];
  }
  g_telemShared.imuTempC = g_mpu.data().tempC;
  g_telemShared.magHeadingDeg = mag.headingDeg;

  g_telemShared.baroAltM = baro.altM;
  g_telemShared.baroVelMs = baro.velMs;
  g_telemShared.baroPressHpa = baro.pressHpa;
  g_telemShared.baroTempC = baro.tempC;

  g_telemShared.gpsSats = gps.sats;
  g_telemShared.gpsSatsView = gps.satsView;
  g_telemShared.gpsHdop = gps.hdop;
  g_telemShared.gpsLat = gps.lat;
  g_telemShared.gpsLon = gps.lon;
  g_telemShared.gpsAltM = gps.altM;
  g_telemShared.gpsSpdKmh = gps.spdKmh;

  for (int i = 0; i < RX_NUM_CH; ++i) g_telemShared.rcUs[i] = rcUs[i];
  for (int i = 0; i < 4; ++i) g_telemShared.escUs[i] = g_escOut[i];
  g_telemShared.tpaScale = tpaScale;
  g_telemShared.tgtRollDeg = tgtR;
  g_telemShared.tgtPitchDeg = tgtP;
  g_telemShared.posErrNm = g_posErrNm;
  g_telemShared.posErrEm = g_posErrEm;
  g_telemShared.gpsVelN = g_gpsVelN;
  g_telemShared.gpsVelE = g_gpsVelE;
  g_telemShared.homeValid = g_homeValid;
  g_telemShared.rthArrived = g_rthArrived;
  g_telemShared.homeLat = g_homeLat;
  g_telemShared.homeLon = g_homeLon;
  g_telemShared.holdLat = g_holdLat;
  g_telemShared.holdLon = g_holdLon;
  g_telemShared.homeDistM = g_homeDistM;
  g_telemShared.homeBrgDeg = g_homeBrgDeg;
  g_telemShared.trackSeq = g_trackHeadSeq;
  g_telemShared.bbRec = g_blackbox.isRecording();
  g_telemShared.bbSamples = g_blackbox.activeSamples();
  g_telemShared.escCalStep = (!armed) ? g_escCalStep : 0;
  uint16_t remMs = 0;
  if (!armed && (g_escCalStep == 3 || g_escCalStep == 4)) {
    const int32_t diff = (int32_t)(g_escCalEndMs - millis());
    if (diff > 0) remMs = (uint16_t)((diff > 65000L) ? 65000L : diff);
  }
  g_telemShared.escCalRemMs = remMs;
  portEXIT_CRITICAL(&g_ctrlMux);
}

void startBlackboxForFlight(uint32_t nowUs) {
  BlackboxPidSnapshot snap;
  snap.angRollP   = g_cfg.angRollP;
  snap.angPitchP  = g_cfg.angPitchP;
  snap.rateRpP    = g_cfg.rateRpP;
  snap.rateRpI    = g_cfg.rateRpI;
  snap.rateRpD    = g_cfg.rateRpD;
  snap.yawAngleP  = g_cfg.yawAngleP;
  snap.yawRateP   = g_cfg.yawRateP;
  snap.yawRateI   = g_cfg.yawRateI;
  snap.tpaBreakUs = g_cfg.tpaBreakUs;
  snap.tpaRate    = g_cfg.tpaRate;
  g_blackbox.startFlight(nowUs, g_cfg.bbHz, snap);
}
}  // namespace

// ============================================================================
// Public API
// ============================================================================
void fcControlPreInitSafeEsc() {
  ensureEscAttached();
  writeAllEscUs(ESC_MIN_US);
}

void fcControlRunBootEscCal(Stream &logOut) {
  ensureEscAttached();
  writeAllEscUs(ESC_MAX_US);
  logOut.printf("[ESC BOOT-CAL] Phat MAX %d us (%lu ms) - Cho ESC nhan diem ga cao...\n",
                ESC_MAX_US, (unsigned long)ESC_CAL_BOOT_HIGH_MS);
  delay(ESC_CAL_BOOT_HIGH_MS);
  writeAllEscUs(ESC_MIN_US);
  logOut.printf("[ESC BOOT-CAL] Ha MIN %d us (%lu ms) - Luu diem ga thap...\n",
                ESC_MIN_US, (unsigned long)ESC_CAL_BOOT_LOW_MS);
  delay(ESC_CAL_BOOT_LOW_MS);
  logOut.println("[ESC BOOT-CAL] Hoan tat! 4 ESC da tro ve 1000 us an toan.");
}

bool fcControlInit(const FcConfig &initialCfg, Stream &logOut) {
  portENTER_CRITICAL(&g_ctrlMux);
  g_cfgShared = initialCfg;
  sanitizeFcConfig(g_cfgShared);
  g_cfg = g_cfgShared;
  g_cfgRev = 1;
  portEXIT_CRITICAL(&g_ctrlMux);

  const bool escOk = ensureEscAttached();
  writeAllEscUs(ESC_MIN_US);
  logOut.printf("[ESC QuadX] %s (FL=GPIO%d CW, FR=GPIO%d CCW, BL=GPIO%d CCW, BR=GPIO%d CW @ %dHz)\n",
                escOk ? "OK" : "FAIL",
                ESC_FL_PIN, ESC_FR_PIN, ESC_BL_PIN, ESC_BR_PIN, ESC_PWM_FREQ_HZ);

  g_sbusSerial.setRxBufferSize(256);
  g_sbusSerial.begin(100000, SERIAL_8E2, RX_SBUS_PIN, -1, (g_cfg.sbusInvert != 0));
  logOut.printf("[RX SBUS] UART2 RX=GPIO%d | 100000 8E2 | invert=%u\n",
                RX_SBUS_PIN, (unsigned)g_cfg.sbusInvert);

  if (g_i2c0Mutex == nullptr) {
    g_i2c0Mutex = xSemaphoreCreateMutex();
  }
  Wire.begin(I2C0_SDA_PIN, I2C0_SCL_PIN, I2C0_FREQ_HZ);
  Wire.setTimeOut(5);

  const bool needBootGyroCal = (g_cfg.gyroCalValid == 0);
  g_mpuOk = g_mpu.begin(Wire, logOut, needBootGyroCal,
                        g_cfg.gyroBias[0], g_cfg.gyroBias[1], g_cfg.gyroBias[2]);

  applyConfigIfNeeded();
  g_blackbox.begin(logOut);
  return escOk && g_mpuOk;
}

void fcControlSetConfig(const FcConfig &newCfg) {
  FcConfig san = newCfg;
  sanitizeFcConfig(san);
  portENTER_CRITICAL(&g_ctrlMux);
  g_cfgShared = san;
  g_cfgRev = g_cfgRev + 1;
  portEXIT_CRITICAL(&g_ctrlMux);
}

void fcControlGetConfig(FcConfig &outCfg) {
  portENTER_CRITICAL(&g_ctrlMux);
  outCfg = g_cfgShared;
  portEXIT_CRITICAL(&g_ctrlMux);
}

void fcControlUpdateMag(const SharedMagData &m) {
  portENTER_CRITICAL(&g_ctrlMux);
  g_magShared = m;
  portEXIT_CRITICAL(&g_ctrlMux);
}

void fcControlUpdateBaro(const SharedBaroData &b) {
  portENTER_CRITICAL(&g_ctrlMux);
  g_baroShared = b;
  portEXIT_CRITICAL(&g_ctrlMux);
}

void fcControlUpdateGps(const SharedGpsData &g) {
  portENTER_CRITICAL(&g_ctrlMux);
  g_gpsShared = g;
  portEXIT_CRITICAL(&g_ctrlMux);
}

bool fcControlRequestGyroCal() {
  if (g_armed || !g_mpuOk) return false;
  g_gyroCalPct = 0;
  g_gyroCalStatus = 1;
  g_reqGyroCal = true;
  return true;
}

bool fcControlRequestLevelCal() {
  if (g_armed || !g_mpuOk) return false;
  g_levelCalPct = 0;
  g_levelCalStatus = 1;
  g_reqLevelCal = true;
  return true;
}

void fcControlCancelGyroLevelCal() {
  g_cancelCalReq = true;
}

void fcControlZeroYaw() {
  g_reqZeroYaw = true;
}

bool fcControlSetHomeHere() {
  portENTER_CRITICAL(&g_ctrlMux);
  const SharedGpsData g = g_gpsShared;
  if (g.fix && (g.lat != 0.0 || g.lon != 0.0)) {
    g_homeLat = g.lat;
    g_homeLon = g.lon;
    g_homeValid = true;
    g_homeLocked = true;
    g_rthArrived = false;
    g_homeDistM = 0.0f;
    g_homeBrgDeg = 0.0f;
    g_telemShared.homeValid = true;
    g_telemShared.homeLat = g.lat;
    g_telemShared.homeLon = g.lon;
    g_telemShared.rthArrived = false;
    g_telemShared.homeDistM = 0.0f;
    g_telemShared.homeBrgDeg = 0.0f;
    portEXIT_CRITICAL(&g_ctrlMux);
    return true;
  }
  portEXIT_CRITICAL(&g_ctrlMux);
  return false;
}

void fcControlClearTrack() {
  portENTER_CRITICAL(&g_ctrlMux);
  resetTrackLocked();
  g_telemShared.trackSeq = 0;
  portEXIT_CRITICAL(&g_ctrlMux);
}

size_t fcControlCopyTrackSince(uint32_t sinceSeq, GpsTrackPoint *outPts, size_t maxPts,
                               uint32_t &outHeadSeq, uint32_t &outOldestSeq,
                               bool &outHomeValid, double &outHomeLat, double &outHomeLon,
                               bool &outRthArrived) {
  portENTER_CRITICAL(&g_ctrlMux);
  const uint32_t head = g_trackHeadSeq;
  const uint32_t oldest = (head > GPS_TRACK_CAP) ? (head - (uint32_t)GPS_TRACK_CAP + 1UL) : ((head > 0UL) ? 1UL : 0UL);
  outHeadSeq    = head;
  outOldestSeq  = oldest;
  outHomeValid  = g_telemShared.homeValid;
  outHomeLat    = g_telemShared.homeLat;
  outHomeLon    = g_telemShared.homeLon;
  outRthArrived = g_telemShared.rthArrived;

  size_t copied = 0;
  if (head > 0 && sinceSeq < head && outPts != nullptr && maxPts > 0) {
    uint32_t cur = (sinceSeq + 1UL > oldest) ? (sinceSeq + 1UL) : oldest;
    while (cur <= head && copied < maxPts) {
      outPts[copied++] = g_trackRing[(cur - 1UL) % GPS_TRACK_CAP];
      ++cur;
    }
  }
  portEXIT_CRITICAL(&g_ctrlMux);
  return copied;
}

void fcControlUpdateSbusInvert(uint8_t inv) {
  g_reqSbusInvert = (inv != 0) ? 1 : 0;
}

bool fcControlRequestMotorTest(uint8_t mask, uint16_t us) {
  if (g_armed || g_gyroCalActive || g_levelCalActive || g_calBusyExt) return false;
  g_escCalStep = 0;
  g_motorTestMask = mask & 0x0F;
  g_motorTestUs   = (uint16_t)constrain((int)us, ESC_MIN_US, ESC_TEST_MAX_US);
  g_motorTestEndMs = millis() + ESC_TEST_TIMEOUT_MS;
  g_motorTestActive = (g_motorTestMask != 0 && g_motorTestUs > ESC_MIN_US);
  if (!g_motorTestActive) {
    writeAllEscUs(ESC_MIN_US);
  }
  return true;
}

bool fcControlRequestEscCal(uint8_t step) {
  if (g_armed || g_gyroCalActive || g_levelCalActive || g_calBusyExt) return false;
  g_motorTestActive = false;
  g_motorTestMask = 0;
  g_escCalEvent = 0;
  if (step == 3) {
    g_escCalStep = 3;
    g_escCalEndMs = millis() + ESC_CAL_LIVE_HIGH_MS;
    writeAllEscUs(ESC_MAX_US);
  } else if (step == 1) {
    g_escCalStep = 1;
    writeAllEscUs(ESC_MAX_US);
  } else if (step == 2) {
    g_escCalStep = 2;
    writeAllEscUs(ESC_MIN_US);
  } else {
    g_escCalStep = 0;
    writeAllEscUs(ESC_MIN_US);
  }
  return true;
}

void fcControlStopAllMotors() {
  g_motorTestActive = false;
  g_motorTestMask = 0;
  g_motorTestUs = ESC_MIN_US;
  g_escCalStep = 0;
  g_escCalEvent = 0;
  if (!g_armed) {
    writeAllEscUs(ESC_MIN_US);
  }
}

bool fcControlIsMotorTestActive() {
  return (!g_armed && g_motorTestActive);
}

uint8_t fcControlPollEscCalEvent() {
  const uint8_t ev = g_escCalEvent;
  if (ev != 0) g_escCalEvent = 0;
  return ev;
}

uint8_t fcControlPollGyroCalStatus(uint8_t &outPct) {
  outPct = g_gyroCalPct;
  const uint8_t val = g_gyroCalStatus;
  if (val >= 2) g_gyroCalStatus = 0;
  return val;
}

uint8_t fcControlPollLevelCalStatus(uint8_t &outPct) {
  outPct = g_levelCalPct;
  const uint8_t val = g_levelCalStatus;
  if (val >= 2) g_levelCalStatus = 0;
  return val;
}

void fcControlSetCalBusy(bool busy) {
  g_calBusyExt = busy;
}

void fcControlGetTelemetry(FcTelemetry &outTelem) {
  portENTER_CRITICAL(&g_ctrlMux);
  outTelem = g_telemShared;
  portEXIT_CRITICAL(&g_ctrlMux);
}

BlackboxLogger &fcControlBlackbox() {
  return g_blackbox;
}

bool fcI2c0Lock(uint32_t timeoutMs) {
  if (g_i2c0Mutex == nullptr) return true;
  return (xSemaphoreTake(g_i2c0Mutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

void fcI2c0Unlock() {
  if (g_i2c0Mutex != nullptr) {
    xSemaphoreGive(g_i2c0Mutex);
  }
}

// ============================================================================
// Core 1 400 Hz Flight Loop
// ============================================================================
void fcControlStep(uint32_t nowUs, float dt) {
  const uint32_t dtUs = (uint32_t)(dt * 1e6f);
  if (dtUs > (LOOP_PERIOD_US + 500UL)) ++g_loopOverruns;

  applyConfigIfNeeded();

  SharedMagData mag;
  SharedBaroData baro;
  SharedGpsData gps;
  portENTER_CRITICAL(&g_ctrlMux);
  mag = g_magShared;
  baro = g_baroShared;
  gps = g_gpsShared;
  portEXIT_CRITICAL(&g_ctrlMux);

  // 1. Doc RX SBUS (UART2 GPIO17)
  pollSbusInput(nowUs);
  const bool sbusExpired = (g_sbusLastOkUs == 0) || ((uint32_t)(nowUs - g_sbusLastOkUs) > RX_TIMEOUT_US);
  const bool rxOk = !sbusExpired && !g_sbusFailsafeFlag;

  uint16_t rcUs[RX_NUM_CH];
  const uint8_t mapIdx = (g_cfg.rcMap <= 3) ? g_cfg.rcMap : 0;
  for (int i = 0; i < 4; ++i) {
    rcUs[i] = rxOk ? g_sbusChUs[kRcMapIdx[mapIdx][i]] : ((i == 2) ? 1000 : 1500);
  }
  for (int i = 4; i < RX_NUM_CH; ++i) {
    rcUs[i] = rxOk ? g_sbusChUs[i] : 1000;
  }

  // 2. Doc MPU6050 qua I2C0 Mutex
  float rawGx = g_lastRawGyro[0], rawGy = g_lastRawGyro[1], rawGz = g_lastRawGyro[2];
  float ax = g_lastAcc[0], ay = g_lastAcc[1], az = g_lastAcc[2];
  bool mpuReadOk = false;
  if (g_mpuOk && fcI2c0Lock(4)) {
    mpuReadOk = g_mpu.read();
    fcI2c0Unlock();
  }
  if (mpuReadOk) {
    const Mpu6050Data &md = g_mpu.data();
    g_mpuFailStreak = 0;
    rawGx = md.gxDps * g_cfg.imuSign[0];
    rawGy = md.gyDps * g_cfg.imuSign[1];
    rawGz = md.gzDps * g_cfg.imuSign[2];
    ax    = md.axG   * g_cfg.imuSign[1];
    ay    = md.ayG   * g_cfg.imuSign[0];
    az    = md.azG;
    g_lastRawGyro[0] = rawGx; g_lastRawGyro[1] = rawGy; g_lastRawGyro[2] = rawGz;
    g_lastAcc[0]     = ax;    g_lastAcc[1]     = ay;    g_lastAcc[2]     = az;
  } else if (g_mpuFailStreak < 200) {
    ++g_mpuFailStreak;
  }

  if (g_cancelCalReq) {
    g_cancelCalReq = false;
    g_reqGyroCal = false;
    g_reqLevelCal = false;
    g_gyroCalActive = false;
    g_levelCalActive = false;
    g_gyroCalStatus = 0;
    g_levelCalStatus = 0;
  }

  // 3. Hieu chuan Gyro non-blocking (kiem tra do tinh, luu bias vao FcConfig de Core 0 ghi NVS)
  if (g_reqGyroCal && !g_armed) {
    g_reqGyroCal = false;
    g_gyroCalActive = true;
    g_gyroCalCount = 0;
    g_gyroCalPct = 0;
    for (int i = 0; i < 3; ++i) {
      g_gyroCalSum[i] = 0.0;
      g_gyroCalMin[i] =  1e6f;
      g_gyroCalMax[i] = -1e6f;
    }
  }
  if (g_gyroCalActive) {
    if (g_mpuFailStreak == 0) {
      const Mpu6050Data &md = g_mpu.data();
      const float r[3] = { md.rawGxDps, md.rawGyDps, md.rawGzDps };
      for (int i = 0; i < 3; ++i) {
        g_gyroCalSum[i] += (double)r[i];
        if (r[i] < g_gyroCalMin[i]) g_gyroCalMin[i] = r[i];
        if (r[i] > g_gyroCalMax[i]) g_gyroCalMax[i] = r[i];
      }
      ++g_gyroCalCount;
      g_gyroCalPct = (uint8_t)min(100U, (unsigned)((g_gyroCalCount * 100U) / GYRO_CAL_SAMPLES));
    }
    if (g_gyroCalCount >= GYRO_CAL_SAMPLES) {
      g_gyroCalActive = false;
      const float span0 = g_gyroCalMax[0] - g_gyroCalMin[0];
      const float span1 = g_gyroCalMax[1] - g_gyroCalMin[1];
      const float span2 = g_gyroCalMax[2] - g_gyroCalMin[2];
      if (span0 > 15.0f || span1 > 15.0f || span2 > 15.0f) {
        g_gyroCalStatus = 3; // Bi rung / di chuyen khi calib
      } else {
        const float bx = (float)(g_gyroCalSum[0] / g_gyroCalCount);
        const float by = (float)(g_gyroCalSum[1] / g_gyroCalCount);
        const float bz = (float)(g_gyroCalSum[2] / g_gyroCalCount);
        g_mpu.setGyroBias(bx, by, bz);

        FcConfig updated = g_cfg;
        updated.gyroCalValid = 1;
        updated.gyroBias[0]  = bx;
        updated.gyroBias[1]  = by;
        updated.gyroBias[2]  = bz;
        fcControlSetConfig(updated);
        g_cfg.gyroCalValid = 1;
        g_cfg.gyroBias[0]  = bx;
        g_cfg.gyroBias[1]  = by;
        g_cfg.gyroBias[2]  = bz;
        g_filtInit = false;
        g_gyroCalPct = 100;
        g_gyroCalStatus = 2; // Core 0 thay = 2 se tu dong luu NVS
      }
    }
  }

  // 4. Loc Biquad & Complementary Filter 3D + La ban QMC5883P
  if (!g_filtInit) {
    g_accFilt[0] = ax; g_accFilt[1] = ay; g_accFilt[2] = az;
    g_gyroLpf[0].reset(rawGx); g_prevGyro[0] = rawGx;
    g_gyroLpf[1].reset(rawGy); g_prevGyro[1] = rawGy;
    g_gyroLpf[2].reset(rawGz); g_prevGyro[2] = rawGz;
    for (int i = 0; i < 3; ++i) g_dTermLpf[i].reset(0.0f);
    g_filtInit = true;
  }

  g_gyroFilt[0] = g_gyroLpf[0].apply(rawGx);
  g_gyroFilt[1] = g_gyroLpf[1].apply(rawGy);
  g_gyroFilt[2] = g_gyroLpf[2].apply(rawGz);

  const float accAlpha = dt / (dt + (1.0f / (2.0f * (float)M_PI * 4.5f)));
  g_accFilt[0] += accAlpha * (ax - g_accFilt[0]);
  g_accFilt[1] += accAlpha * (ay - g_accFilt[1]);
  g_accFilt[2] += accAlpha * (az - g_accFilt[2]);

  const float yz = sqrtf(g_accFilt[1] * g_accFilt[1] + g_accFilt[2] * g_accFilt[2]);
  const float rawAccRollDeg  = atan2f(g_accFilt[1], g_accFilt[2]) * RAD_TO_DEG_F;
  const float rawAccPitchDeg = atan2f(-g_accFilt[0], (yz > 1e-4f) ? yz : 1e-4f) * RAD_TO_DEG_F;
  const float accRollDeg  = rawAccRollDeg  - g_cfg.levelRollDeg;
  const float accPitchDeg = rawAccPitchDeg - g_cfg.levelPitchDeg;

  const uint32_t nowMs = millis();
  const bool magCalOk = (g_cfg.magCalValid != 0);
  const bool magFresh = mag.valid && ((int32_t)(nowMs - mag.stampMs) < 800);

  if (g_reqZeroYaw) {
    g_reqZeroYaw = false;
    g_yawDeg = (magCalOk && magFresh) ? wrap180(mag.headingDeg) : 0.0f;
    g_yawMagSeeded = (magCalOk && magFresh);
    g_yawHoldValid = false;
    g_yawWasHold = false;
    g_yawExitOffset = 0.0f;
  }

  if (!g_attInit) {
    g_rollDeg  = accRollDeg;
    g_pitchDeg = accPitchDeg;
    g_yawDeg   = (magCalOk && magFresh) ? wrap180(mag.headingDeg) : 0.0f;
    g_yawMagSeeded = (magCalOk && magFresh);
    g_attInit  = true;
  } else {
    const float accMag = sqrtf(g_accFilt[0] * g_accFilt[0] +
                               g_accFilt[1] * g_accFilt[1] +
                               g_accFilt[2] * g_accFilt[2]);
    const float accErr = fabsf(accMag - 1.0f);
    // Ha tin cay gia toc xuong 0 khi rung manh, va giam dan khi nghieng/xoay nhanh
    // de gia toc ngang luc bay tien khong keo lech goc Pitch/Roll
    const float magTrust = (accMag > 0.65f && accMag < 1.45f)
                             ? clampf(1.0f - (accErr - 0.06f) / 0.25f, 0.0f, 1.0f)
                             : 0.0f;
    float dynTrust = 1.0f;
    if (g_armed) {
      const float maxTilt = fmaxf(fabsf(g_rollDeg), fabsf(g_pitchDeg));
      const float maxRateRp = fmaxf(fabsf(g_gyroFilt[0]), fabsf(g_gyroFilt[1]));
      const float tiltTrust = clampf(1.0f - (maxTilt - 8.0f) / 14.0f, 0.08f, 1.0f);
      const float rateTrust = clampf(1.0f - (maxRateRp - 40.0f) / 120.0f, 0.0f, 1.0f);
      dynTrust = tiltTrust * rateTrust;
    }
    const float accTrust = magTrust * dynTrust;
    const float kAcc = (dt / (g_cfg.compTauSec + dt)) * accTrust;

    const float gzRad     = g_gyroFilt[2] * DEG_TO_RAD_F;
    const float rollPred  = g_rollDeg  + (g_gyroFilt[0] + g_pitchDeg * gzRad) * dt;
    const float pitchPred = g_pitchDeg + (g_gyroFilt[1] - g_rollDeg  * gzRad) * dt;
    g_rollDeg  = rollPred  + kAcc * (accRollDeg  - rollPred);
    g_pitchDeg = pitchPred + kAcc * (accPitchDeg - pitchPred);
    g_yawDeg   = wrap180(g_yawDeg + g_gyroFilt[2] * dt);

    if (magFresh && magCalOk) {
      const float magUtNorm = sqrtf(mag.ut[0] * mag.ut[0] + mag.ut[1] * mag.ut[1] + mag.ut[2] * mag.ut[2]);
      if (!g_armed && magUtNorm >= 4.0f && magUtNorm <= 120.0f) {
        g_magBaseUtNorm = (g_magBaseUtNorm < 2.0f)
                            ? magUtNorm
                            : (g_magBaseUtNorm + 0.05f * (magUtNorm - g_magBaseUtNorm));
      }
      const bool magClean = (magUtNorm >= 4.0f && magUtNorm <= 120.0f) &&
                            (g_magBaseUtNorm < 2.0f || fabsf(magUtNorm - g_magBaseUtNorm) <= 0.20f * g_magBaseUtNorm);
      if (!g_yawMagSeeded && !g_armed && magClean) {
        g_yawDeg = wrap180(mag.headingDeg);
        g_yawMagSeeded = true;
      } else if (magClean && g_cfg.magBlendRate > 0.001f &&
                 fabsf(g_rollDeg) < 35.0f && fabsf(g_pitchDeg) < 35.0f &&
                 fabsf(g_gyroFilt[2]) < 150.0f && accErr < 0.35f) {
        // Giam dan trong so la ban khi ga cao de tranh nhieu tu truong dong co/ESC keo lech Yaw
        const float thrTrust = g_armed ? clampf(1.0f - (g_lastThrottleUs - 1400.0f) / 450.0f, 0.0f, 1.0f) : 1.0f;
        if (thrTrust > 0.01f) {
          const float magErr = wrap180(mag.headingDeg - g_yawDeg);
          const float blendGain = (fabsf(magErr) > 35.0f) ? (g_cfg.magBlendRate * 0.25f) : g_cfg.magBlendRate;
          const float maxStepDeg = (g_armed ? 4.0f : 45.0f) * dt;
          const float corr = clampf(magErr * clampf(blendGain * thrTrust * dt, 0.0f, 0.15f), -maxStepDeg, maxStepDeg);
          g_yawDeg = wrap180(g_yawDeg + corr);
        }
      }
    }
  }

  // 5. Hieu chuan Mat phang (Level Trim -> NVS)
  if (g_reqLevelCal && !g_armed) {
    g_reqLevelCal = false;
    g_levelCalActive = true;
    g_levelCalMoved = false;
    g_levelCalCount = 0;
    g_levelCalPct = 0;
    g_levelSumR = g_levelSumP = 0.0;
  }
  if (g_levelCalActive) {
    const float accMagNow = sqrtf(g_accFilt[0] * g_accFilt[0] +
                                  g_accFilt[1] * g_accFilt[1] +
                                  g_accFilt[2] * g_accFilt[2]);
    if (fabsf(g_gyroFilt[0]) > 8.0f || fabsf(g_gyroFilt[1]) > 8.0f || fabsf(g_gyroFilt[2]) > 8.0f ||
        fabsf(accMagNow - 1.0f) > 0.25f) {
      g_levelCalMoved = true;
    }
    g_levelSumR += rawAccRollDeg;
    g_levelSumP += rawAccPitchDeg;
    ++g_levelCalCount;
    g_levelCalPct = (uint8_t)min(100U, (unsigned)((g_levelCalCount * 100U) / LEVEL_CAL_SAMPLES));
    if (g_levelCalCount >= LEVEL_CAL_SAMPLES) {
      g_levelCalActive = false;
      if (g_levelCalMoved) {
        g_levelCalStatus = 3;
      } else {
        const float lr = clampf((float)(g_levelSumR / g_levelCalCount), -15.0f, 15.0f);
        const float lp = clampf((float)(g_levelSumP / g_levelCalCount), -15.0f, 15.0f);
        FcConfig updated = g_cfg;
        updated.levelCalValid = 1;
        updated.levelRollDeg  = lr;
        updated.levelPitchDeg = lp;
        fcControlSetConfig(updated);
        g_cfg.levelCalValid = 1;
        g_cfg.levelRollDeg  = lr;
        g_cfg.levelPitchDeg = lp;
        g_rollDeg = 0.0f;
        g_pitchDeg = 0.0f;
        g_levelCalPct = 100;
        g_levelCalStatus = 2; // Core 0 thay = 2 se tu dong luu NVS
      }
    }
  }

  // 6. Kiem tra ARM / DISARM (CH6 > 1700us) & Failsafe
  const float thrMappedUs = mapRcThrottleUs(rcUs[2], g_cfg.rcLo[2], g_cfg.rcHi[2]);
  const float rcRollNormRaw  = rxOk ? (g_cfg.rcSign[0] * normalizeRcChannel(rcUs[0], g_cfg.rcLo[0], g_cfg.rcMid[0], g_cfg.rcHi[0], g_cfg.rcDeadbandUs, g_cfg.rcExpo)) : 0.0f;
  const float rcPitchNormRaw = rxOk ? (g_cfg.rcSign[1] * normalizeRcChannel(rcUs[1], g_cfg.rcLo[1], g_cfg.rcMid[1], g_cfg.rcHi[1], g_cfg.rcDeadbandUs, g_cfg.rcExpo)) : 0.0f;
  const float rcYawNormRaw   = rxOk ? (g_cfg.rcSign[2] * normalizeRcChannel(rcUs[3], g_cfg.rcLo[3], g_cfg.rcMid[3], g_cfg.rcHi[3], g_cfg.yawDeadbandUs, g_cfg.rcExpo)) : 0.0f;

  uint8_t armBlk = ARM_BLK_NONE;
  if (!rxOk) armBlk |= ARM_BLK_RX_LOST;
  if (!g_mpuOk || g_mpuFailStreak >= 20) armBlk |= ARM_BLK_NO_IMU;
  if (thrMappedUs > (float)g_cfg.rcStickLowUs) armBlk |= ARM_BLK_THROTTLE;
  if (fabsf(g_rollDeg) > ARM_MAX_TILT_DEG || fabsf(g_pitchDeg) > ARM_MAX_TILT_DEG) armBlk |= ARM_BLK_TILT;
  if (g_gyroCalActive || g_levelCalActive || g_calBusyExt || g_motorTestActive || g_escCalStep != 0 || g_blackbox.isBusy()) armBlk |= ARM_BLK_CAL;

  const bool armSwHigh = (rcUs[5] > 1700);
  if (!armSwHigh) {
    if (g_armed) {
      if (++g_disarmDebounce >= 16) {
        g_armed = false;
        g_failsafe = FS_NONE;
        g_disarmDebounce = 0;
        resetControllers();
        g_blackbox.finishFlight();
      }
    } else {
      g_disarmDebounce = 0;
      g_armSwitchLock = false;
    }
  } else {
    g_disarmDebounce = 0;
    if (!g_armed && !g_armSwitchLock) {
      if (armBlk == ARM_BLK_NONE) {
        g_armed = true;
        g_failsafe = FS_NONE;
        resetControllers();
        portENTER_CRITICAL(&g_ctrlMux);
        g_homeValid = false;
        g_homeLocked = false;
        g_homeDistM = 0.0f;
        g_homeBrgDeg = 0.0f;
        resetTrackLocked();
        portEXIT_CRITICAL(&g_ctrlMux);
        startBlackboxForFlight(nowUs);
      } else {
        g_armSwitchLock = true;
      }
    }
    if (g_armSwitchLock) armBlk |= ARM_BLK_SW_HIGH;
  }

  if (g_armed) {
    if (!rxOk) {
      if (g_rxLostSinceUs == 0) g_rxLostSinceUs = nowUs;
      if ((uint32_t)(nowUs - g_rxLostSinceUs) > RX_TIMEOUT_US && g_failsafe == FS_NONE) {
        g_failsafe = FS_DESCEND;
        g_fsThrottleUs = (float)constrain((int)lroundf(thrMappedUs), ESC_ARM_IDLE_US, 1750);
      }
    } else {
      g_rxLostSinceUs = 0;
      g_failsafe = FS_NONE;
    }
  }

  // Kiem tra cong tac 3 nac CH5 (<1250 Angle, 1250..1749 PosHold, >=1750 RTH) & dieu kien GPS + La ban
  const uint8_t modeReq = (rcUs[4] >= 1750) ? MODE_RTH : ((rcUs[4] >= 1250) ? MODE_POS_HOLD : MODE_ANGLE);
  const bool ch5PosHoldSw = (modeReq != MODE_ANGLE);
  const bool gpsFresh = gps.ok && gps.fix &&
                        (gps.fixStampMs != 0) &&
                        ((int32_t)(nowMs - gps.fixStampMs) < 2500);
  const uint8_t minSatsNeed = g_posHoldInit ? (uint8_t)((g_cfg.gpsMinSats > 4) ? (g_cfg.gpsMinSats - 1) : 4) : g_cfg.gpsMinSats;
  const float maxHdopAllow  = g_posHoldInit ? (g_cfg.gpsMaxHdop + 1.0f) : g_cfg.gpsMaxHdop;
  const bool gpsSatsOk = (gps.sats >= minSatsNeed);
  const bool gpsHdopOk = (gps.hdop <= maxHdopAllow);
  const bool magHoldOk = magFresh && mag.ok && magCalOk;
  const bool gpsGoodForHold = gpsFresh && gpsSatsOk && gpsHdopOk && magHoldOk;

  // Cap nhat & khoa diem Home + tinh khoang cach / goc phuong vi ve Home
  const bool gpsLocValid = gpsFresh && (gps.lat != 0.0 || gps.lon != 0.0);
  if (!g_armed) {
    if (!g_homeLocked && !g_homeValid && gpsLocValid && gpsSatsOk && gpsHdopOk) {
      g_homeLat = gps.lat;
      g_homeLon = gps.lon;
      g_homeValid = true;
    }
  } else {
    if (!g_airborne) {
      if (!g_homeLocked && gpsLocValid && gpsSatsOk && gpsHdopOk) {
        g_homeLat = gps.lat;
        g_homeLon = gps.lon;
        g_homeValid = true;
      }
    } else if (!g_homeValid && gpsLocValid && gpsSatsOk && gpsHdopOk) {
      g_homeLat = gps.lat;
      g_homeLon = gps.lon;
      g_homeValid = true;
      g_homeLocked = true;
    }
  }
  if (g_homeValid && gpsLocValid) {
    const double latRad = gps.lat * DEG_TO_RAD_F;
    const float dHN = (float)((g_homeLat - gps.lat) * 111319.5);
    const float dHE = (float)((g_homeLon - gps.lon) * 111319.5 * cos(latRad));
    g_homeDistM = hypotf(dHN, dHE);
    if (g_homeDistM > 0.3f) {
      float brg = atan2f(dHE, dHN) * RAD_TO_DEG;
      if (brg < 0.0f) brg += 360.0f;
      g_homeBrgDeg = brg;
    } else {
      g_homeBrgDeg = 0.0f;
    }
  }

  const uint8_t previewMode = (ch5PosHoldSw && gpsGoodForHold)
                              ? ((modeReq == MODE_RTH && g_homeValid) ? MODE_RTH : MODE_POS_HOLD)
                              : MODE_ANGLE;

  // 7. Khi DISARMED: giu ESC o 1000us (hoac ESC Calib / Motor Test)
  if (!g_armed) {
    if (g_escCalStep == 1) {
      writeAllEscUs(ESC_MAX_US);
    } else if (g_escCalStep == 2) {
      writeAllEscUs(ESC_MIN_US);
    } else if (g_escCalStep == 3) {
      if ((int32_t)(nowMs - g_escCalEndMs) >= 0) {
        g_escCalStep = 4;
        g_escCalEndMs = nowMs + ESC_CAL_LIVE_LOW_MS;
        g_escCalEvent = 1;
        writeAllEscUs(ESC_MIN_US);
      } else {
        writeAllEscUs(ESC_MAX_US);
      }
    } else if (g_escCalStep == 4) {
      if ((int32_t)(nowMs - g_escCalEndMs) >= 0) {
        g_escCalStep = 0;
        g_escCalEvent = 2;
      }
      writeAllEscUs(ESC_MIN_US);
    } else if (g_motorTestActive) {
      if ((int32_t)(nowMs - g_motorTestEndMs) >= 0) {
        g_motorTestActive = false;
        g_motorTestMask = 0;
        writeAllEscUs(ESC_MIN_US);
      } else {
        for (int i = 0; i < 4; ++i) {
          writeEscUs(i, (g_motorTestMask & (1 << i)) ? g_motorTestUs : ESC_MIN_US);
        }
      }
    } else {
      writeAllEscUs(ESC_MIN_US);
    }
    for (int i = 0; i < 3; ++i) {
      g_prevGyro[i] = g_gyroFilt[i];
      g_dTermLpf[i].reset(0.0f);
    }
    g_mixSaturated = false;
    g_rpSaturated  = false;
    g_yawSaturated = false;
    g_lastPidYawOut = 0.0f;
    g_lastThrottleUs = (float)ESC_MIN_US;
    g_airborne = false;
    g_landWaitUs = 0;
    g_posHoldInit = false;
    g_posErrNm = g_posErrEm = 0.0f;
    g_gpsVelN = g_gpsVelE = 0.0f;
    g_posRollDeg = g_posPitchDeg = 0.0f;
    const float zeroPid[3] = {0.0f, 0.0f, 0.0f};
    if (gpsLocValid) {
      portENTER_CRITICAL(&g_ctrlMux);
      pushTrackLocked(nowMs, gps, baro.altM, mag.headingDeg, previewMode, false);
      portEXIT_CRITICAL(&g_ctrlMux);
    }
    publishTelemetry(dt, false, modeReq, previewMode, rxOk, mag, baro, gps, rcUs, 1.0f, zeroPid, 0.0f, 0.0f, armBlk);
    return;
  }

  // 8. ARMED -> TPA + PID 2 Vong (Angle -> Rate) + QuadX Mixer
  float rcRollNorm = 0.0f, rcPitchNorm = 0.0f, rcYawNorm = 0.0f;
  if (g_failsafe == FS_NONE) {
    rcRollNorm  = rcRollNormRaw;
    rcPitchNorm = rcPitchNormRaw;
    rcYawNorm   = rcYawNormRaw;
  }

  // 7b. Phat hien cat canh / ha canh (cho GPS PosHold / RTH) & Ga truc tiep kieu FPV
  if (!g_airborne) {
    if (thrMappedUs > 1350.0f) {
      g_airborne = true;
      g_homeLocked = true;
      g_landWaitUs = 0;
    }
  } else {
    const float accNormG = sqrtf(g_accFilt[0] * g_accFilt[0] +
                                 g_accFilt[1] * g_accFilt[1] +
                                 g_accFilt[2] * g_accFilt[2]);
    const bool stickAtMin = (thrMappedUs <= (float)g_cfg.rcStickLowUs);
    const bool motionCalm = (fabsf(g_gyroFilt[0]) < 15.0f &&
                             fabsf(g_gyroFilt[1]) < 15.0f &&
                             fabsf(g_gyroFilt[2]) < 15.0f) &&
                            (fabsf(accNormG - 1.0f) < 0.15f);
    if (stickAtMin && motionCalm) {
      g_landWaitUs += dtUs;
      if (g_landWaitUs >= 500000UL) {
        g_airborne = false;
      }
    } else {
      g_landWaitUs = 0;
    }
  }

  float throttleCmdUs = thrMappedUs;
  if (g_failsafe == FS_DESCEND) {
    g_fsThrottleUs -= 150.0f * dt;
    if (g_fsThrottleUs <= (float)ESC_ARM_IDLE_US) {
      g_failsafe = FS_CUTOFF;
      g_armed = false;
      resetControllers();
      g_blackbox.finishFlight();
      writeAllEscUs(ESC_MIN_US);
      const float zeroPid[3] = {0.0f, 0.0f, 0.0f};
      publishTelemetry(dt, false, modeReq, MODE_ANGLE, rxOk, mag, baro, gps, rcUs, 1.0f, zeroPid, 0.0f, 0.0f, armBlk);
      return;
    }
    throttleCmdUs = g_fsThrottleUs;
  }
  g_lastThrottleUs = throttleCmdUs;

  // GPS Position Hold / Return To Home (CH5 3 nac: <1250 Angle, 1250..1749 PosHold, >=1750 RTH)
  const bool wantRth = (modeReq == MODE_RTH) && g_homeValid;
  const bool useRth = (g_failsafe == FS_NONE) && wantRth && gpsGoodForHold &&
                      g_airborne && !g_yawRunaway;
  const bool usePosHold = (g_failsafe == FS_NONE) && !useRth && ch5PosHoldSw && gpsGoodForHold &&
                          g_airborne && !g_yawRunaway;
  const bool navActive = useRth || usePosHold;
  const uint8_t modeActive = useRth ? MODE_RTH : (usePosHold ? MODE_POS_HOLD : MODE_ANGLE);
  float tgtPosRollDeg = 0.0f, tgtPosPitchDeg = 0.0f;

  const bool pilotMoving = (fabsf(rcRollNorm) > 0.06f || fabsf(rcPitchNorm) > 0.06f);
  if (navActive) {
    if (useRth && !g_prevUseRth) {
      g_holdLat = g_homeLat;
      g_holdLon = g_homeLon;
      const double latRad = gps.lat * DEG_TO_RAD_F;
      g_posErrNm = (float)((g_homeLat - gps.lat) * 111319.5);
      g_posErrEm = (float)((g_homeLon - gps.lon) * 111319.5 * cos(latRad));
      g_rthArrived = (hypotf(g_posErrNm, g_posErrEm) <= 2.0f);
    }

    if (gps.posSeq != g_prevGpsPosSeq) {
      if (g_prevGpsStampMs == 0 || (uint32_t)(gps.fixStampMs - g_prevGpsStampMs) > 2000UL) {
        g_prevGpsLat     = gps.lat;
        g_prevGpsLon     = gps.lon;
        g_prevGpsStampMs = gps.fixStampMs;
        g_prevGpsPosSeq  = gps.posSeq;
        g_gpsVelN       *= 0.5f;
        g_gpsVelE       *= 0.5f;
        g_posVelDerivN   = 0.0f;
        g_posVelDerivE   = 0.0f;
      } else {
        const float gDt = (float)(gps.fixStampMs - g_prevGpsStampMs) * 0.001f;
        if (gDt >= 0.12f) {
          const double latRad = gps.lat * DEG_TO_RAD_F;
          const float dN = (float)((gps.lat - g_prevGpsLat) * 111319.5);
          const float dE = (float)((gps.lon - g_prevGpsLon) * 111319.5 * cos(latRad));
          if (fabsf(dN) < 20.0f && fabsf(dE) < 20.0f) {
            const float vPosN = clampf(dN / gDt, -15.0f, 15.0f);
            const float vPosE = clampf(dE / gDt, -15.0f, 15.0f);
            float vMeasN = vPosN;
            float vMeasE = vPosE;
            const float spdMs = gps.spdKmh * (1.0f / 3.6f);
            if (spdMs >= 0.25f && spdMs < 15.0f) {
              const float crsRad = gps.courseDeg * DEG_TO_RAD_F;
              const float vDopN  = spdMs * cosf(crsRad);
              const float vDopE  = spdMs * sinf(crsRad);
              vMeasN = 0.65f * vDopN + 0.35f * vPosN;
              vMeasE = 0.65f * vDopE + 0.35f * vPosE;
            }
            const float alphaV  = (gDt < 0.35f) ? 0.55f : 0.70f;
            const float newVelN = g_gpsVelN + alphaV * (vMeasN - g_gpsVelN);
            const float newVelE = g_gpsVelE + alphaV * (vMeasE - g_gpsVelE);
            const float rawDvN  = clampf((newVelN - g_gpsVelN) / gDt, -10.0f, 10.0f);
            const float rawDvE  = clampf((newVelE - g_gpsVelE) / gDt, -10.0f, 10.0f);
            g_posVelDerivN += 0.45f * (rawDvN - g_posVelDerivN);
            g_posVelDerivE += 0.45f * (rawDvE - g_posVelDerivE);
            g_gpsVelN = newVelN;
            g_gpsVelE = newVelE;
          }
          g_prevGpsLat     = gps.lat;
          g_prevGpsLon     = gps.lon;
          g_prevGpsStampMs = gps.fixStampMs;
          g_prevGpsPosSeq  = gps.posSeq;
        }
      }

      if (g_posHoldInit) {
        if (useRth) {
          g_holdLat = g_homeLat;
          g_holdLon = g_homeLon;
        }
        const double latRad = gps.lat * DEG_TO_RAD_F;
        const float measErrN = (float)((g_holdLat - gps.lat) * 111319.5);
        const float measErrE = (float)((g_holdLon - gps.lon) * 111319.5 * cos(latRad));
        if (!useRth && hypotf(measErrN, measErrE) > 35.0f) {
          // GPS nhay coc bat thuong -> neo lai ngay tai vi tri moi de tranh giat bay xa
          g_holdLat = gps.lat;
          g_holdLon = gps.lon;
          g_posErrNm = 0.0f;
          g_posErrEm = 0.0f;
          g_posVelIntN = 0.0f;
          g_posVelIntE = 0.0f;
        } else {
          g_posErrNm += 0.65f * (measErrN - g_posErrNm);
          g_posErrEm += 0.65f * (measErrE - g_posErrEm);
        }
      }
    } else if (g_posHoldInit) {
      // Noi suy muot 400Hz giua cac chu ky GPS
      g_posErrNm -= g_gpsVelN * dt;
      g_posErrEm -= g_gpsVelE * dt;
    }

    if (!g_posHoldInit || pilotMoving) {
      if (useRth) {
        g_holdLat = g_homeLat;
        g_holdLon = g_homeLon;
        const double latRad = gps.lat * DEG_TO_RAD_F;
        g_posErrNm = (float)((g_homeLat - gps.lat) * 111319.5);
        g_posErrEm = (float)((g_homeLon - gps.lon) * 111319.5 * cos(latRad));
      } else {
        g_holdLat = gps.lat;
        g_holdLon = gps.lon;
        g_posErrNm = 0.0f;
        g_posErrEm = 0.0f;
      }
      if (!g_posHoldInit) {
        g_posVelIntN = 0.0f;
        g_posVelIntE = 0.0f;
      } else {
        // Giu lai phan lon trim chong gio khi lai ne nhanh (<1s), xa dan khi lai lau
        const float windDecay = 2.5f / (2.5f + dt);
        g_posVelIntN *= windDecay;
        g_posVelIntE *= windDecay;
      }
      g_posHoldInit = true;
      if (pilotMoving) {
        g_posBrakeUntilMs = nowMs + 650UL;
      }
    } else {
      const float spdHoriz = hypotf(g_gpsVelN, g_gpsVelE);
      const bool braking = ((int32_t)(nowMs - g_posBrakeUntilMs) < 0) && (spdHoriz > 0.40f);
      float tgtVelN = 0.0f, tgtVelE = 0.0f;

      if (braking) {
        if (!useRth) {
          g_holdLat = gps.lat;
          g_holdLon = gps.lon;
          g_posErrNm = 0.0f;
          g_posErrEm = 0.0f;
        }
      } else if (useRth) {
        g_holdLat = g_homeLat;
        g_holdLon = g_homeLon;
        const float distHome = hypotf(g_posErrNm, g_posErrEm);
        if (distHome <= 2.0f) g_rthArrived = true;
        else if (distHome > 3.5f) g_rthArrived = false;

        if (!g_rthArrived && distHome > 2.0f) {
          const float rthSpd = clampf(g_cfg.posP * (distHome - 0.21f), 0.0f, g_cfg.rthSpeedMs);
          tgtVelN = rthSpd * (g_posErrNm / distHome);
          tgtVelE = rthSpd * (g_posErrEm / distHome);
        } else {
          auto shapeErr = [](float e) -> float {
            return (fabsf(e) <= 0.35f) ? (e * 0.40f) : (e - copysignf(0.21f, e));
          };
          tgtVelN = clampf(g_cfg.posP * shapeErr(g_posErrNm), -3.5f, 3.5f);
          tgtVelE = clampf(g_cfg.posP * shapeErr(g_posErrEm), -3.5f, 3.5f);
        }
      } else {
        auto shapeErr = [](float e) -> float {
          return (fabsf(e) <= 0.35f) ? (e * 0.40f) : (e - copysignf(0.21f, e));
        };
        tgtVelN = clampf(g_cfg.posP * shapeErr(g_posErrNm), -3.5f, 3.5f);
        tgtVelE = clampf(g_cfg.posP * shapeErr(g_posErrEm), -3.5f, 3.5f);
      }

      const float errVelN = tgtVelN - g_gpsVelN;
      const float errVelE = tgtVelE - g_gpsVelE;

      const float prevIntN = g_posVelIntN;
      const float prevIntE = g_posVelIntE;
      g_posVelIntN = clampf(g_posVelIntN + g_cfg.posVelI * errVelN * dt, -6.0f, 6.0f);
      g_posVelIntE = clampf(g_posVelIntE + g_cfg.posVelI * errVelE * dt, -6.0f, 6.0f);

      const float tiltN = g_cfg.posVelP * errVelN + g_posVelIntN - g_cfg.posVelD * g_posVelDerivN;
      const float tiltE = g_cfg.posVelP * errVelE + g_posVelIntE - g_cfg.posVelD * g_posVelDerivE;

      const float psi  = g_yawDeg * DEG_TO_RAD_F;
      const float cPsi = cosf(psi);
      const float sPsi = sinf(psi);

      const float bodyPitch = -(tiltN * cPsi + tiltE * sPsi);
      const float bodyRoll  = (-tiltN * sPsi + tiltE * cPsi);

      if (fabsf(bodyPitch) > g_cfg.posMaxTiltDeg || fabsf(bodyRoll) > g_cfg.posMaxTiltDeg) {
        if ((tiltN * errVelN) > 0.0f) g_posVelIntN = prevIntN;
        if ((tiltE * errVelE) > 0.0f) g_posVelIntE = prevIntE;
      }

      tgtPosPitchDeg = clampf(bodyPitch, -g_cfg.posMaxTiltDeg, g_cfg.posMaxTiltDeg);
      tgtPosRollDeg  = clampf(bodyRoll,  -g_cfg.posMaxTiltDeg, g_cfg.posMaxTiltDeg);
    }
  } else {
    g_posHoldInit = false;
    g_rthArrived = false;
    g_posBrakeUntilMs = 0;
    g_posVelIntN = g_posVelIntE = 0.0f;
    g_posVelDerivN = g_posVelDerivE = 0.0f;
    g_posErrNm = g_posErrEm = 0.0f;
    g_gpsVelN = g_gpsVelE = 0.0f;
    g_prevGpsStampMs = 0;
    g_prevGpsPosSeq = 0;
  }
  g_prevUseRth = useRth;

  const float posMaxStep = (navActive ? 22.0f : 35.0f) * dt;
  g_posRollDeg  += clampf(tgtPosRollDeg  - g_posRollDeg,  -posMaxStep, posMaxStep);
  g_posPitchDeg += clampf(tgtPosPitchDeg - g_posPitchDeg, -posMaxStep, posMaxStep);

  // TPA (Throttle PID Attenuation)
  float tpaScale = 1.0f;
  if (throttleCmdUs > g_cfg.tpaBreakUs && (float)ESC_MAX_US > g_cfg.tpaBreakUs) {
    const float frac = clampf((throttleCmdUs - g_cfg.tpaBreakUs) / ((float)ESC_MAX_US - g_cfg.tpaBreakUs),
                              0.0f, 1.0f);
    tpaScale = clampf(1.0f - g_cfg.tpaRate * frac, 0.15f, 1.0f);
  }

  // Vong ngoai (Outer Angle Loop -> deg/s; ket hop goc GPS khi PosHold & nha can)
  const float targetRollDeg  = clampf(rcRollNorm  * g_cfg.maxAngleDeg + g_posRollDeg,  -g_cfg.maxAngleDeg, g_cfg.maxAngleDeg);
  const float targetPitchDeg = clampf(rcPitchNorm * g_cfg.maxAngleDeg + g_posPitchDeg, -g_cfg.maxAngleDeg, g_cfg.maxAngleDeg);
  const float targetRateRoll  = clampf(g_cfg.angRollP  * (targetRollDeg  - g_rollDeg),
                                       -g_cfg.maxRateRpDps, g_cfg.maxRateRpDps);
  const float targetRatePitch = clampf(g_cfg.angPitchP * (targetPitchDeg - g_pitchDeg),
                                       -g_cfg.maxRateRpDps, g_cfg.maxRateRpDps);

  // Yaw Runaway Guard + Outer Heading Hold
  const bool yawStickActive = (fabsf(rcYawNorm) > 0.001f);
  if (!yawStickActive && fabsf(g_gyroFilt[2]) > 200.0f) {
    if (g_yawRunawaySinceUs == 0) g_yawRunawaySinceUs = nowUs;
    else if ((uint32_t)(nowUs - g_yawRunawaySinceUs) > 300000UL) g_yawRunaway = true;
  } else {
    g_yawRunawaySinceUs = 0;
    if (fabsf(g_gyroFilt[2]) < 50.0f) g_yawRunaway = false;
  }

  float targetRateYaw = 0.0f;
  const float stickRateYaw = rcYawNorm * g_cfg.maxYawRateDps;
  if (g_yawRunaway || yawStickActive || g_cfg.yawHoldOn < 0.5f ||
      throttleCmdUs < (float)I_TERM_MIN_THR_US || g_failsafe != FS_NONE) {
    if (g_yawWasHold && yawStickActive && !g_yawRunaway &&
        throttleCmdUs >= (float)I_TERM_MIN_THR_US && g_failsafe == FS_NONE) {
      // Lam muot buoc nhay setpoint khi vua cham can Yaw ra khoi deadband Heading Hold
      g_yawExitOffset = g_yawRateTargetPrev - stickRateYaw;
    } else if (!yawStickActive || g_yawRunaway || throttleCmdUs < (float)I_TERM_MIN_THR_US || g_failsafe != FS_NONE) {
      g_yawExitOffset = 0.0f;
    }
    g_yawHoldValid = false;
    g_yawWasHold = false;
    if (yawStickActive) g_yawStickLastUs = nowUs;
    g_yawExitOffset *= (0.06f / (0.06f + dt));
    if (fabsf(g_yawExitOffset) < 0.2f) g_yawExitOffset = 0.0f;
    targetRateYaw = clampf(stickRateYaw + g_yawExitOffset, -g_cfg.maxYawRateDps, g_cfg.maxYawRateDps);
  } else {
    g_yawExitOffset = 0.0f;
    const uint32_t settleUs = (uint32_t)(nowUs - g_yawStickLastUs);
    // Chi khoa huong khi toc do xoay da diu va truc Yaw/Mixer khong bi bao hoa
    if (!g_yawHoldValid && !g_yawSaturated && !g_rpSaturated &&
        ((settleUs >= 100000UL && fabsf(g_gyroFilt[2]) < 25.0f) ||
         (settleUs >= 350000UL && fabsf(g_gyroFilt[2]) < 60.0f))) {
      g_yawHoldTarget = g_yawDeg;
      g_yawHoldValid = true;
    }
    if (g_yawHoldValid) {
      float yawErr = wrap180(g_yawHoldTarget - g_yawDeg);
      // Gioi han sai so Heading Hold (chat hon khi bao hoa) de tranh windup goc muc tieu
      const float maxLagDeg = (g_yawSaturated || g_rpSaturated || fabsf(g_lastPidYawOut) >= 225.0f) ? 5.0f : 15.0f;
      if (fabsf(yawErr) > maxLagDeg) {
        yawErr = clampf(yawErr, -maxLagDeg, maxLagDeg);
        g_yawHoldTarget = wrap180(g_yawDeg + yawErr);
      }
      const float hhCap = fminf(120.0f, g_cfg.maxYawRateDps);
      targetRateYaw = clampf(g_cfg.yawAngleP * yawErr, -hhCap, hhCap);
    }
    g_yawWasHold = g_yawHoldValid;
  }
  g_yawRateTargetPrev = targetRateYaw;

  // Vong trong (Inner Rate PID)
  const float targetRates[3] = { targetRateRoll, targetRatePitch, targetRateYaw };
  float pidOut[3] = { 0.0f, 0.0f, 0.0f };

  for (int axIdx = 0; axIdx < 3; ++axIdx) {
    const float rateErr = targetRates[axIdx] - g_gyroFilt[axIdx];
    const float kp = (axIdx < 2) ? (g_cfg.rateRpP * tpaScale) : g_cfg.yawRateP;
    const float ki = (axIdx < 2) ? g_cfg.rateRpI : g_cfg.yawRateI;
    const float kd = (axIdx < 2) ? (g_cfg.rateRpD * tpaScale) : g_cfg.yawRateD;
    const float imax = (axIdx < 2) ? g_cfg.rateRpImax : 130.0f;
    const float outLimit = (axIdx < 2) ? 260.0f : 230.0f;

    const float prevInt = g_rateInt[axIdx];
    const bool axisSat = (axIdx < 2) ? g_rpSaturated : (g_yawSaturated || g_rpSaturated);
    if (throttleCmdUs < (float)I_TERM_MIN_THR_US || (axIdx == 2 && g_yawRunaway)) {
      g_rateInt[axIdx] = 0.0f;
    } else if (ki > 1.0e-6f) {
      const bool unwinding = (rateErr * prevInt) < 0.0f;
      if (!axisSat || unwinding) {
        float kiEff = ki;
        if (axIdx < 2 && !unwinding) {
          // I-term Relax dua tren toc do xoay thuc te (gyro), de goc nghieng tinh bi gio keo van tich I 100%
          const float relax = clampf(1.0f - (fabsf(g_gyroFilt[axIdx]) - 35.0f) / 85.0f, 0.15f, 1.0f);
          kiEff *= relax;
        }
        g_rateInt[axIdx] = clampf(prevInt + kiEff * rateErr * dt, -imax, imax);
      }
    }

    const float rawDeriv = (g_gyroFilt[axIdx] - g_prevGyro[axIdx]) / dt;
    g_prevGyro[axIdx] = g_gyroFilt[axIdx];
    const float filtDeriv = g_dTermLpf[axIdx].apply(rawDeriv);

    const float pTerm = kp * rateErr;
    const float dTerm = -kd * filtDeriv;
    float total = pTerm + g_rateInt[axIdx] + dTerm;
    if (fabsf(total) > outLimit && (total * rateErr) > 0.0f) {
      g_rateInt[axIdx] = prevInt;
      total = pTerm + g_rateInt[axIdx] + dTerm;
    }
    pidOut[axIdx] = clampf(total, -outLimit, outLimit);
  }
  g_lastPidYawOut = pidOut[2];

  // QuadX Mixer & Output ESC
  if (throttleCmdUs < (float)ESC_ARM_IDLE_US) {
    g_mixSaturated = false;
    g_rpSaturated  = false;
    g_yawSaturated = false;
    writeAllEscUs(ESC_ARM_IDLE_US);
  } else {
    uint16_t mixed[4];
    mixQuadX(throttleCmdUs, pidOut[0], pidOut[1], pidOut[2], mixed);
    for (int i = 0; i < 4; ++i) writeEscUs(i, mixed[i]);
  }

  const uint8_t bbPosFlags = (uint8_t)((ch5PosHoldSw ? 1U : 0U) |
                                       (navActive ? (1U << 1) : 0U) |
                                       (gpsFresh ? (1U << 2) : 0U) |
                                       (gpsSatsOk ? (1U << 3) : 0U) |
                                       (gpsHdopOk ? (1U << 4) : 0U) |
                                       (magHoldOk ? (1U << 5) : 0U) |
                                       (g_airborne ? (1U << 6) : 0U) |
                                       (pilotMoving ? (1U << 7) : 0U));

  if (gpsLocValid) {
    portENTER_CRITICAL(&g_ctrlMux);
    pushTrackLocked(nowMs, gps, baro.altM, mag.headingDeg, modeActive, true);
    portEXIT_CRITICAL(&g_ctrlMux);
  }

  g_blackbox.pushTick(nowUs, (uint16_t)(dt * 1e6f),
                      g_rollDeg, g_pitchDeg, g_yawDeg,
                      targetRollDeg, targetPitchDeg,
                      g_gyroFilt, g_accFilt, pidOut,
                      mag.headingDeg, mag.ut,
                      baro.altM, baro.velMs, baro.pressHpa, baro.tempC,
                      gps.lat, gps.lon, gps.spdKmh, gps.sats,
                      rcUs, g_escOut, tpaScale,
                      rxOk, (g_mpuOk && g_mpuFailStreak < 10), mag.ok, baro.ok, gps.fix,
                      g_mixSaturated, g_failsafe, bbPosFlags);

  publishTelemetry(dt, true, modeReq, modeActive, rxOk, mag, baro, gps, rcUs, tpaScale, pidOut,
                   targetRollDeg, targetPitchDeg, 0);
}

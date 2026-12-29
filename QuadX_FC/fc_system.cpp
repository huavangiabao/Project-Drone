#include "fc_system.h"
#include "config.h"
#include "fc_types.h"
#include "fc_storage.h"
#include "fc_control.h"
#include "i2c_helpers.h"
#include "sensor_qmc5883p.h"
#include "sensor_bmp280.h"
#include "sensor_gps.h"
#include "oled_ssd1306.h"

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {
constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float DEG_TO_RAD_F = 0.0174532925f;

Qmc5883pSensor g_qmc;
Bmp280Sensor   g_bmp;
GpsNeo6mSensor g_gps;
OledSsd1306    g_oled;
WebServer      g_httpServer(FC_HTTP_PORT);

uint32_t       g_webEvId     = 0;
char           g_webEvMsg[64]= {0};

void setWebEvent(const char *msg) {
  ++g_webEvId;
  if (msg) {
    strncpy(g_webEvMsg, msg, sizeof(g_webEvMsg) - 1);
    g_webEvMsg[sizeof(g_webEvMsg) - 1] = '\0';
  } else {
    g_webEvMsg[0] = '\0';
  }
}

SharedMagData  g_magState;
SharedBaroData g_baroState;
SharedGpsData  g_gpsState;

bool     g_baroVelInit  = false;
float    g_prevBaroAltM = 0.0f;
float    g_baroVelFilt  = 0.0f;
uint32_t g_prevBaroMs   = 0;

bool     g_serialStreamOn = false;
bool     g_uartJsonOn     = false;
bool     g_bootEscArmed   = false;

// ----------------------------------------------------------------------------
// Compass 3D Sphere + Ellipsoid Calibration (luu ket qua vao NVS Flash)
// ----------------------------------------------------------------------------
constexpr size_t MAX_MAG_CAL_PTS = 320;
bool    g_magCalActive  = false;
bool    g_magCalSuccess = false;
uint32_t g_magCalStartMs = 0;
uint32_t g_magCalSamples = 0;
float   g_magCalMin[3]  = {0, 0, 0};
float   g_magCalMax[3]  = {0, 0, 0};
float   g_magCalPts[MAX_MAG_CAL_PTS][3];
size_t  g_magCalPtCount = 0;
float   g_magCalMinDist = 110.0f;
int16_t g_magLastRaw[3] = {0, 0, 0};
bool    g_magHasLastRaw = false;
uint8_t g_magCalPct     = 0;

template <int N>
bool solveLinearSystem(double A[N][N], double b[N], double x[N]) {
  for (int col = 0; col < N; ++col) {
    int piv = col;
    double best = fabs(A[col][col]);
    for (int r = col + 1; r < N; ++r) {
      const double v = fabs(A[r][col]);
      if (v > best) { best = v; piv = r; }
    }
    if (best < 1e-12) return false;
    if (piv != col) {
      for (int c = col; c < N; ++c) {
        const double tmp = A[col][c];
        A[col][c] = A[piv][c];
        A[piv][c] = tmp;
      }
      const double tb = b[col];
      b[col] = b[piv];
      b[piv] = tb;
    }
    const double diag = A[col][col];
    for (int r = col + 1; r < N; ++r) {
      const double f = A[r][col] / diag;
      if (f == 0.0) continue;
      for (int c = col; c < N; ++c) A[r][c] -= f * A[col][c];
      b[r] -= f * b[col];
    }
  }
  for (int i = N - 1; i >= 0; --i) {
    double sum = b[i];
    for (int c = i + 1; c < N; ++c) sum -= A[i][c] * x[c];
    x[i] = sum / A[i][i];
    if (!isfinite(x[i])) return false;
  }
  return true;
}

bool fitMagSphere4(const bool *inlierMask, double &ox, double &oy, double &oz, double &radius) {
  double mx = 0.0, my = 0.0, mz = 0.0;
  size_t cnt = 0;
  for (size_t k = 0; k < g_magCalPtCount; ++k) {
    if (inlierMask != nullptr && !inlierMask[k]) continue;
    mx += g_magCalPts[k][0];
    my += g_magCalPts[k][1];
    mz += g_magCalPts[k][2];
    ++cnt;
  }
  if (cnt < 24) return false;
  mx /= (double)cnt;
  my /= (double)cnt;
  mz /= (double)cnt;

  double M[4][4] = {{0}};
  double rhs[4] = {0};
  for (size_t k = 0; k < g_magCalPtCount; ++k) {
    if (inlierMask != nullptr && !inlierMask[k]) continue;
    const double u = (double)g_magCalPts[k][0] - mx;
    const double v = (double)g_magCalPts[k][1] - my;
    const double w = (double)g_magCalPts[k][2] - mz;
    const double y = u * u + v * v + w * w;
    const double row[4] = {u, v, w, 1.0};
    for (int i = 0; i < 4; ++i) {
      rhs[i] += row[i] * y;
      for (int j = 0; j < 4; ++j) M[i][j] += row[i] * row[j];
    }
  }

  double sol[4] = {0};
  if (!solveLinearSystem<4>(M, rhs, sol)) return false;

  ox = mx + 0.5 * sol[0];
  oy = my + 0.5 * sol[1];
  oz = mz + 0.5 * sol[2];
  const double rSq = 0.25 * (sol[0] * sol[0] + sol[1] * sol[1] + sol[2] * sol[2]) + sol[3];
  if (!isfinite(rSq) || rSq <= 100.0) return false;
  radius = sqrt(rSq);
  return isfinite(ox) && isfinite(oy) && isfinite(oz) && isfinite(radius);
}

void addMagCalPoint(float x, float y, float z) {
  if (fabsf(x) > 28000.0f || fabsf(y) > 28000.0f || fabsf(z) > 28000.0f) return;
  if (g_magCalSamples == 0) {
    g_magCalMin[0] = g_magCalMax[0] = x;
    g_magCalMin[1] = g_magCalMax[1] = y;
    g_magCalMin[2] = g_magCalMax[2] = z;
  } else {
    if (x < g_magCalMin[0]) g_magCalMin[0] = x;
    if (x > g_magCalMax[0]) g_magCalMax[0] = x;
    if (y < g_magCalMin[1]) g_magCalMin[1] = y;
    if (y > g_magCalMax[1]) g_magCalMax[1] = y;
    if (z < g_magCalMin[2]) g_magCalMin[2] = z;
    if (z > g_magCalMax[2]) g_magCalMax[2] = z;
  }
  ++g_magCalSamples;

  const float minDistSq = g_magCalMinDist * g_magCalMinDist;
  for (size_t i = 0; i < g_magCalPtCount; ++i) {
    const float dx = x - g_magCalPts[i][0];
    const float dy = y - g_magCalPts[i][1];
    const float dz = z - g_magCalPts[i][2];
    if ((dx * dx + dy * dy + dz * dz) < minDistSq) return;
  }
  if (g_magCalPtCount >= MAX_MAG_CAL_PTS) {
    const size_t halfCnt = MAX_MAG_CAL_PTS / 2;
    for (size_t j = 0; j < halfCnt; ++j) {
      g_magCalPts[j][0] = g_magCalPts[j * 2][0];
      g_magCalPts[j][1] = g_magCalPts[j * 2][1];
      g_magCalPts[j][2] = g_magCalPts[j * 2][2];
    }
    g_magCalPtCount = halfCnt;
    g_magCalMinDist *= 1.45f;
  }
  g_magCalPts[g_magCalPtCount][0] = x;
  g_magCalPts[g_magCalPtCount][1] = y;
  g_magCalPts[g_magCalPtCount][2] = z;
  ++g_magCalPtCount;
}

void applyMagOrient(uint8_t orient, float x, float y, float z, float &mx, float &my, float &mz) {
  switch (orient) {
    case 1:  mx =  y; my = -x; mz =  z; break; // CW 90
    case 2:  mx = -x; my = -y; mz =  z; break; // CW 180
    case 3:  mx = -y; my =  x; mz =  z; break; // CW 270
    case 4:  mx =  x; my = -y; mz = -z; break; // Flip 0
    case 5:  mx = -y; my = -x; mz = -z; break; // Flip CW 90
    case 6:  mx = -x; my =  y; mz = -z; break; // Flip CW 180
    case 7:  mx =  y; my =  x; mz = -z; break; // Flip CW 270
    case 8:  mx =  x; my = -y; mz =  z; break; // Dao Y (QMC5883P mat ngua)
    case 9:  mx = -y; my = -x; mz =  z; break; // Dao Y + CW 90
    case 10: mx = -x; my =  y; mz =  z; break; // Dao Y + CW 180
    case 11: mx =  y; my =  x; mz =  z; break; // Dao Y + CW 270
    default: mx =  x; my =  y; mz =  z; break; // Chuan 0
  }
}

// ----------------------------------------------------------------------------
// UI State (OLED Menu, Combo Cal Sequence, Toast, RGB LED)
// ----------------------------------------------------------------------------
enum OledMode : uint8_t {
  OLED_HOME       = 0,
  OLED_MENU       = 1,
  OLED_ORIENT_CFG = 2,
  OLED_VIEW_NVS   = 3,
  OLED_CONFIRM_RST= 4
};

uint8_t  g_seqState        = CALSEQ_IDLE;
uint32_t g_seqStampMs      = 0;

OledMode g_oledMode        = OLED_HOME;
uint8_t  g_oledHomePage    = 0;  // 0=Tong quan, 1=La ban, 2=RC & PID/TPA
int8_t   g_oledMenuIdx     = 0;
uint8_t  g_oledNvsSubPage  = 0;  // 0=Calib NVS, 1=PID/TPA
uint8_t  g_editMagOrient   = MAG_DEFAULT_ORIENT;
bool     g_oledDirty       = false;

bool     g_gyroRunning     = false;
uint8_t  g_gyroPct         = 0;
bool     g_levelRunning    = false;
uint8_t  g_levelPct        = 0;

char     g_oledToast[24]   = {0};
char     g_oledToastSub[24]= {0};
uint32_t g_oledToastUntilMs= 0;

struct DebouncedButton {
  uint8_t  pin;
  bool     lastRawLow;
  bool     stableLow;
  uint32_t lastChangeMs;
};

DebouncedButton g_btns[3] = {
  { BTN_UP_PIN,   false, false, 0 },
  { BTN_DOWN_PIN, false, false, 0 },
  { BTN_OK_PIN,   false, false, 0 }
};

void setOledToast(const char *title, const char *sub, uint32_t durMs, uint32_t nowMs) {
  if (title) {
    strncpy(g_oledToast, title, sizeof(g_oledToast) - 1);
    g_oledToast[sizeof(g_oledToast) - 1] = '\0';
  }
  if (sub) {
    strncpy(g_oledToastSub, sub, sizeof(g_oledToastSub) - 1);
    g_oledToastSub[sizeof(g_oledToastSub) - 1] = '\0';
  } else {
    g_oledToastSub[0] = '\0';
  }
  g_oledToastUntilMs = nowMs + durMs;
  g_oledDirty = true;
}

enum NavLedMode : uint8_t {
  NAV_LED_AUTO        = 0,  // Tu dong theo trang thai bay
  NAV_LED_ON          = 1,  // Test sang ca 3 den (tu ve Auto khi ARM)
  NAV_LED_OFF         = 2,  // Tat den (van nhay khan cap neu Failsafe)
  NAV_LED_TEST_STROBE = 3   // Test nhay Strobe tren ban (tu ve Auto khi ARM)
};

volatile uint8_t g_navLedMode = NAV_LED_AUTO;

void writeExtLedPin(uint8_t pin, bool on) {
  const uint8_t level = (EXT_LED_ACTIVE_LOW != 0) ? (on ? LOW : HIGH) : (on ? HIGH : LOW);
  digitalWrite(pin, level);
}

void setNavLightOutputs(bool frontOn, bool rearOn, bool strobeOn) {
  static int8_t lastF = -1, lastR = -1, lastS = -1;
  const int8_t f = frontOn ? 1 : 0;
  const int8_t r = rearOn ? 1 : 0;
  const int8_t s = strobeOn ? 1 : 0;
  if (f != lastF) { lastF = f; writeExtLedPin(EXT_LED_FRONT_PIN, frontOn); }
  if (r != lastR) { lastR = r; writeExtLedPin(EXT_LED_REAR_PIN,  rearOn); }
  if (s != lastS) { lastS = s; writeExtLedPin(EXT_LED_STROBE_PIN, strobeOn); }
}

void initNavLights() {
  const uint8_t pins[3] = { EXT_LED_FRONT_PIN, EXT_LED_REAR_PIN, EXT_LED_STROBE_PIN };
  for (int i = 0; i < 3; ++i) {
    pinMode(pins[i], OUTPUT);
    gpio_set_drive_capability((gpio_num_t)pins[i], GPIO_DRIVE_CAP_3);
  }
  setNavLightOutputs(false, false, false);
}

void setRgbColor(uint8_t r, uint8_t g, uint8_t b) {
  static int16_t lastR = -1, lastG = -1, lastB = -1;
  const uint8_t sr = (uint8_t)(((uint16_t)r * FC_RGB_BRIGHTNESS) / 255U);
  const uint8_t sg = (uint8_t)(((uint16_t)g * FC_RGB_BRIGHTNESS) / 255U);
  const uint8_t sb = (uint8_t)(((uint16_t)b * FC_RGB_BRIGHTNESS) / 255U);
  if (sr == lastR && sg == lastG && sb == lastB) return;
  lastR = sr; lastG = sg; lastB = sb;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(FC_RGB_LED_PIN, sr, sg, sb);
#else
  neopixelWrite(FC_RGB_LED_PIN, sr, sg, sb);
#endif
}

bool startMagCalSession() {
  if (!g_qmc.data().initialized) return false;
  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (t.armed) return false;
  for (int i = 0; i < 3; ++i) {
    g_magCalMin[i] =  1e9f;
    g_magCalMax[i] = -1e9f;
  }
  g_magCalSamples = 0;
  g_magCalPtCount = 0;
  g_magCalMinDist = 110.0f;
  g_magHasLastRaw = false;
  g_magCalStartMs = millis();
  g_magCalSuccess = false;
  g_magCalPct     = 0;
  g_magCalActive  = true;
  fcControlSetCalBusy(true);
  return true;
}

void finishMagCal(uint32_t nowMs) {
  g_magCalActive = false;
  g_magCalPct = 100;
  if (g_seqState == CALSEQ_IDLE) {
    fcControlSetCalBusy(false);
  }

  bool inlier[MAX_MAG_CAL_PTS];
  for (size_t k = 0; k < g_magCalPtCount; ++k) inlier[k] = true;

  double ox = 0.0, oy = 0.0, oz = 0.0, radius = 0.0;
  const bool sphereOk = fitMagSphere4(nullptr, ox, oy, oz, radius);

  size_t inlierCnt = g_magCalPtCount;
  double sphereRms = 0.0;
  if (sphereOk) {
    double sumSq = 0.0;
    for (size_t k = 0; k < g_magCalPtCount; ++k) {
      const double dx = g_magCalPts[k][0] - ox;
      const double dy = g_magCalPts[k][1] - oy;
      const double dz = g_magCalPts[k][2] - oz;
      const double e = fabs(sqrt(dx * dx + dy * dy + dz * dz) - radius);
      sumSq += e * e;
    }
    const double rms1 = sqrt(sumSq / (double)g_magCalPtCount);
    const double thr = (rms1 * 2.5 > radius * 0.18) ? (rms1 * 2.5) : (radius * 0.18);
    inlierCnt = 0;
    for (size_t k = 0; k < g_magCalPtCount; ++k) {
      const double dx = g_magCalPts[k][0] - ox;
      const double dy = g_magCalPts[k][1] - oy;
      const double dz = g_magCalPts[k][2] - oz;
      const double e = fabs(sqrt(dx * dx + dy * dy + dz * dz) - radius);
      inlier[k] = (e <= thr);
      if (inlier[k]) ++inlierCnt;
    }
    if (inlierCnt >= 24 && inlierCnt < g_magCalPtCount) {
      fitMagSphere4(inlier, ox, oy, oz, radius);
    }
  }

  float iMin[3] = {1e9f, 1e9f, 1e9f};
  float iMax[3] = {-1e9f, -1e9f, -1e9f};
  size_t usedCnt = 0;
  if (sphereOk) {
    double sumSq2 = 0.0;
    for (size_t k = 0; k < g_magCalPtCount; ++k) {
      if (!inlier[k]) continue;
      for (int i = 0; i < 3; ++i) {
        if (g_magCalPts[k][i] < iMin[i]) iMin[i] = g_magCalPts[k][i];
        if (g_magCalPts[k][i] > iMax[i]) iMax[i] = g_magCalPts[k][i];
      }
      const double dx = g_magCalPts[k][0] - ox;
      const double dy = g_magCalPts[k][1] - oy;
      const double dz = g_magCalPts[k][2] - oz;
      const double e = fabs(sqrt(dx * dx + dy * dy + dz * dz) - radius);
      sumSq2 += e * e;
      ++usedCnt;
    }
    sphereRms = (usedCnt > 0) ? sqrt(sumSq2 / (double)usedCnt) : 1e9;
  }

  const float minReqSpan = (radius * 0.35 > 250.0) ? (float)(radius * 0.35) : 250.0f;
  bool good = sphereOk && (usedCnt >= 32) && (radius >= 250.0) &&
              ((sphereRms / radius) <= 0.28);
  for (int i = 0; i < 3; ++i) {
    const float sp = (usedCnt > 0) ? (iMax[i] - iMin[i]) : (g_magCalMax[i] - g_magCalMin[i]);
    if (sp < minReqSpan) good = false;
  }

  if (!good) {
    g_magCalSuccess = false;
    MON_SERIAL.println("[MAG CAL] FAIL: Chua xoay du 3 truc hoac nhieu tu truong.");
    setOledToast("LA BAN THAT BAI!", "Xoay du 3 truc 360", 2800UL, nowMs);
    setWebEvent("LA BAN THAT BAI: Xoay du 3 truc 360!");
    return;
  }

  float outOffset[3] = { (float)ox, (float)oy, (float)oz };
  float outScale[3]  = { 1.0f, 1.0f, 1.0f };

  double M6[6][6] = {{0}};
  double rhs6[6]  = {0};
  for (size_t k = 0; k < g_magCalPtCount; ++k) {
    if (!inlier[k]) continue;
    const double tx = ((double)g_magCalPts[k][0] - ox) / radius;
    const double ty = ((double)g_magCalPts[k][1] - oy) / radius;
    const double tz = ((double)g_magCalPts[k][2] - oz) / radius;
    const double row[6] = {tx * tx, ty * ty, tz * tz, tx, ty, tz};
    for (int i = 0; i < 6; ++i) {
      rhs6[i] += row[i];
      for (int j = 0; j < 6; ++j) M6[i][j] += row[i] * row[j];
    }
  }
  const double lamQuad = 0.04 * (double)usedCnt;
  const double lamLin  = 0.005 * (double)usedCnt;
  for (int i = 0; i < 3; ++i) {
    M6[i][i] += lamQuad;
    rhs6[i]  += lamQuad;
    M6[i + 3][i + 3] += lamLin;
  }

  double sol6[6] = {0};
  if (solveLinearSystem<6>(M6, rhs6, sol6) &&
      sol6[0] > 0.25 && sol6[1] > 0.25 && sol6[2] > 0.25 &&
      sol6[0] < 4.0  && sol6[1] < 4.0  && sol6[2] < 4.0) {
    const double candOff[3] = {
      ox - radius * (sol6[3] / (2.0 * sol6[0])),
      oy - radius * (sol6[4] / (2.0 * sol6[1])),
      oz - radius * (sol6[5] / (2.0 * sol6[2]))
    };
    const double sRaw[3] = { sqrt(sol6[0]), sqrt(sol6[1]), sqrt(sol6[2]) };
    const double sAvg = (sRaw[0] + sRaw[1] + sRaw[2]) / 3.0;
    const double candSc[3] = { sRaw[0] / sAvg, sRaw[1] / sAvg, sRaw[2] / sAvg };

    if (candSc[0] >= 0.55 && candSc[0] <= 1.85 &&
        candSc[1] >= 0.55 && candSc[1] <= 1.85 &&
        candSc[2] >= 0.55 && candSc[2] <= 1.85) {
      double eSum = 0.0, eSq = 0.0;
      for (size_t k = 0; k < g_magCalPtCount; ++k) {
        if (!inlier[k]) continue;
        const double ux = ((double)g_magCalPts[k][0] - candOff[0]) * candSc[0];
        const double uy = ((double)g_magCalPts[k][1] - candOff[1]) * candSc[1];
        const double uz = ((double)g_magCalPts[k][2] - candOff[2]) * candSc[2];
        eSum += sqrt(ux * ux + uy * uy + uz * uz);
      }
      const double rMean = eSum / (double)usedCnt;
      for (size_t k = 0; k < g_magCalPtCount; ++k) {
        if (!inlier[k]) continue;
        const double ux = ((double)g_magCalPts[k][0] - candOff[0]) * candSc[0];
        const double uy = ((double)g_magCalPts[k][1] - candOff[1]) * candSc[1];
        const double uz = ((double)g_magCalPts[k][2] - candOff[2]) * candSc[2];
        const double err = sqrt(ux * ux + uy * uy + uz * uz) - rMean;
        eSq += err * err;
      }
      const double ellipRms = sqrt(eSq / (double)usedCnt);
      if (isfinite(ellipRms) && ellipRms <= sphereRms * 1.02) {
        for (int i = 0; i < 3; ++i) {
          outOffset[i] = (float)candOff[i];
          outScale[i]  = (float)candSc[i];
        }
      }
    }
  }

  g_magCalSuccess = true;
  FcConfig c;
  fcControlGetConfig(c);
  c.magCalValid = 1;
  for (int i = 0; i < 3; ++i) {
    c.magOffset[i] = outOffset[i];
    c.magScale[i]  = outScale[i];
  }
  sanitizeFcConfig(c);
  fcControlSetConfig(c);
  const bool nvsOk = fcStorageSave(c);
  fcControlZeroYaw();

  MON_SERIAL.printf("[MAG CAL] OK (%s): Off=[%.1f, %.1f, %.1f] Sc=[%.3f, %.3f, %.3f]\n",
                    nvsOk ? "SAVED NVS" : "NVS FAIL",
                    c.magOffset[0], c.magOffset[1], c.magOffset[2],
                    c.magScale[0], c.magScale[1], c.magScale[2]);

  if (g_seqState == CALSEQ_IDLE) {
    setOledToast("LA BAN -> NVS OK!", nvsOk ? "Da luu Flash NVS" : "Loi ghi NVS!", 2600UL, nowMs);
    setWebEvent(nvsOk ? "La ban QMC5883P OK -> Da luu NVS!" : "La ban OK nhung loi ghi NVS!");
  }
}

void cancelAllCalibrations(uint32_t nowMs) {
  g_magCalActive = false;
  g_magCalPct = 0;
  g_seqState = CALSEQ_IDLE;
  g_gyroRunning = false;
  g_levelRunning = false;
  fcControlCancelGyroLevelCal();
  fcControlSetCalBusy(false);
  setOledToast("DA HUY CALIB!", nullptr, 1600UL, nowMs);
  setWebEvent("Da huy hieu chuan.");
}

bool startComboCalSequence(uint32_t nowMs) {
  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (t.armed) return false;
  if (!fcControlRequestGyroCal()) return false;
  g_gyroRunning = true;
  g_gyroPct = 0;
  g_seqState = CALSEQ_GYRO;
  g_seqStampMs = nowMs;
  fcControlSetCalBusy(true);
  MON_SERIAL.println("[CAL COMBO] Buoc 1/3: Calib Gyro (giu yen)...");
  return true;
}

// ----------------------------------------------------------------------------
// Cap nhat cam bien Core 0
// ----------------------------------------------------------------------------
void updateMagSensor(uint32_t nowMs) {
  if (!g_qmc.data().initialized) return;
  bool readOk = false;
  if (fcI2c0Lock(5)) {
    readOk = g_qmc.read();
    fcI2c0Unlock();
  }
  if (!readOk) return;

  const Qmc5883pData &qd = g_qmc.data();
  g_magState.ok     = true;
  g_magState.raw[0] = qd.rawX;
  g_magState.raw[1] = qd.rawY;
  g_magState.raw[2] = qd.rawZ;
  g_magState.ut[0]  = qd.utX;
  g_magState.ut[1]  = qd.utY;
  g_magState.ut[2]  = qd.utZ;

  if (g_magCalActive) {
    const bool dup = g_magHasLastRaw &&
                     (qd.rawX == g_magLastRaw[0]) &&
                     (qd.rawY == g_magLastRaw[1]) &&
                     (qd.rawZ == g_magLastRaw[2]);
    g_magLastRaw[0] = qd.rawX;
    g_magLastRaw[1] = qd.rawY;
    g_magLastRaw[2] = qd.rawZ;
    g_magHasLastRaw = true;
    if (!dup) addMagCalPoint((float)qd.rawX, (float)qd.rawY, (float)qd.rawZ);

    const uint32_t elapsed = nowMs - g_magCalStartMs;
    g_magCalPct = (uint8_t)min(100UL, (elapsed * 100UL) / MAG_CAL_DURATION_MS);
    if (elapsed >= MAG_CAL_DURATION_MS) {
      finishMagCal(nowMs);
    }
  }

  FcConfig c;
  fcControlGetConfig(c);
  FcTelemetry telem;
  fcControlGetTelemetry(telem);

  const float cx = ((float)qd.rawX - c.magOffset[0]) * c.magScale[0];
  const float cy = ((float)qd.rawY - c.magOffset[1]) * c.magScale[1];
  const float cz = ((float)qd.rawZ - c.magOffset[2]) * c.magScale[2];

  float mx = 0.0f, my = 0.0f, mz = 0.0f;
  applyMagOrient(c.magOrient, cx, cy, cz, mx, my, mz);

  if (c.magCalValid != 0) {
    // Luu vector da hieu chuan & xoay dung truc PCB sang uT de bo loc bay kiem tra dung bien do
    constexpr float kQmcRawToUt = 100.0f / 3750.0f;
    g_magState.ut[0] = mx * kQmcRawToUt;
    g_magState.ut[1] = my * kQmcRawToUt;
    g_magState.ut[2] = mz * kQmcRawToUt;
  }

  const float r = telem.rollDeg * DEG_TO_RAD_F;
  const float p = -telem.pitchDeg * DEG_TO_RAD_F;
  const float xh = mx * cosf(p) + my * sinf(r) * sinf(p) + mz * cosf(r) * sinf(p);
  const float yh = my * cosf(r) - mz * sinf(r);

  float hdg = atan2f(yh, xh) * RAD_TO_DEG_F + c.magDeclDeg;
  while (hdg < 0.0f) hdg += 360.0f;
  while (hdg >= 360.0f) hdg -= 360.0f;

  g_magState.headingDeg = hdg;
  g_magState.valid      = !g_magCalActive;
  g_magState.stampMs    = nowMs;
  fcControlUpdateMag(g_magState);
}

void updateBaroSensor(uint32_t nowMs) {
  if (!g_bmp.data().initialized) return;
  bool readOk = false;
  if (fcI2c0Lock(5)) {
    readOk = g_bmp.read();
    fcI2c0Unlock();
  }
  if (!readOk) return;

  const Bmp280Data &bd = g_bmp.data();
  g_baroState.ok       = true;
  g_baroState.altM     = bd.relAltitudeM;
  g_baroState.pressHpa = bd.pressHpa;
  g_baroState.tempC    = bd.tempC;

  if (!g_baroVelInit) {
    g_prevBaroAltM = bd.relAltitudeM;
    g_baroVelFilt = 0.0f;
    g_prevBaroMs = nowMs;
    g_baroVelInit = true;
  } else {
    const float dt = (float)(nowMs - g_prevBaroMs) / 1000.0f;
    if (dt >= 0.01f && dt <= 0.5f) {
      const float rawVel = clampf((bd.relAltitudeM - g_prevBaroAltM) / dt, -10.0f, 10.0f);
      g_baroVelFilt += 0.25f * (rawVel - g_baroVelFilt);
    }
    g_prevBaroAltM = bd.relAltitudeM;
    g_prevBaroMs = nowMs;
  }
  g_baroState.velMs = g_baroVelFilt;
  g_baroState.stampMs = nowMs;
  fcControlUpdateBaro(g_baroState);
}

void updateGpsSensor(uint32_t nowMs) {
  (void)nowMs;
  g_gps.update();
  const uint32_t postMs = millis();
  const GpsData &gd = g_gps.data();
  const bool rxFresh  = (gd.lastByteMs != 0) && ((int32_t)(postMs - gd.lastByteMs) < 3000);
  const bool fixFresh = gd.hasFix && (gd.lastFixMs != 0) && ((int32_t)(postMs - gd.lastFixMs) < 3000);
  g_gpsState.ok        = gd.initialized && rxFresh && (gd.validSentences > 0);
  g_gpsState.fix       = g_gpsState.ok && fixFresh;
  g_gpsState.sats      = gd.satellitesUsed;
  g_gpsState.satsView  = gd.satellitesInView;
  g_gpsState.hdop      = gd.hdop;
  g_gpsState.lat       = gd.latitude;
  g_gpsState.lon       = gd.longitude;
  g_gpsState.altM      = gd.altitudeM;
  g_gpsState.spdKmh    = gd.speedKmh;
  g_gpsState.courseDeg = gd.courseDeg;
  g_gpsState.rxBytes   = gd.rxBytes;
  g_gpsState.nmeaOk    = gd.validSentences;
  g_gpsState.fixStampMs = gd.lastFixMs;
  g_gpsState.posSeq    = gd.posSeq;
  fcControlUpdateGps(g_gpsState);
}

// ----------------------------------------------------------------------------
// Dong bo ket qua Calib Gyro / Level -> NVS & Chuoi Combo Calib
// ----------------------------------------------------------------------------
void pollCalibrationProgress(uint32_t nowMs) {
  uint8_t gyPct = 0, lvPct = 0;
  const uint8_t gySt = fcControlPollGyroCalStatus(gyPct);
  const uint8_t lvSt = fcControlPollLevelCalStatus(lvPct);
  g_gyroPct  = gyPct;
  g_levelPct = lvPct;

  if (gySt == 1) {
    g_gyroRunning = true;
  } else {
    g_gyroRunning = false;
    if (gySt == 2) {
      FcConfig cfg;
      fcControlGetConfig(cfg);
      const bool ok = fcStorageSave(cfg);
      MON_SERIAL.printf("[GYRO CAL] OK (%s): Bias=[%.3f, %.3f, %.3f] dps\n",
                        ok ? "SAVED NVS" : "NVS FAIL",
                        cfg.gyroBias[0], cfg.gyroBias[1], cfg.gyroBias[2]);
      if (g_seqState == CALSEQ_GYRO) {
        g_seqState = CALSEQ_MAG_PREP;
        g_seqStampMs = nowMs;
        MON_SERIAL.println("[CAL COMBO] Buoc 2/3: Chuan bi xoay la ban 30s...");
      } else {
        char sub[24];
        snprintf(sub, sizeof(sub), "X:%.2f Y:%.2f", cfg.gyroBias[0], cfg.gyroBias[1]);
        setOledToast("GYRO -> NVS OK!", sub, 2600UL, nowMs);
        setWebEvent(ok ? "Can Gyro OK -> Da luu Flash NVS!" : "Can Gyro OK nhung loi ghi NVS!");
      }
    } else if (gySt == 3) {
      MON_SERIAL.println("[GYRO CAL] FAIL: May bay bi rung/di chuyen!");
      if (g_seqState == CALSEQ_GYRO) {
        g_seqState = CALSEQ_FAIL;
        g_seqStampMs = nowMs;
        fcControlSetCalBusy(false);
        setWebEvent("GYRO THAT BAI: Bi rung khi can!");
      } else {
        setOledToast("GYRO THAT BAI!", "Giu may bay dung yen", 2600UL, nowMs);
        setWebEvent("GYRO THAT BAI: Giu may bay dung yen!");
      }
    }
  }

  if (lvSt == 1) {
    g_levelRunning = true;
  } else {
    g_levelRunning = false;
    if (lvSt == 2) {
      FcConfig cfg;
      fcControlGetConfig(cfg);
      const bool ok = fcStorageSave(cfg);
      MON_SERIAL.printf("[LEVEL CAL] OK (%s): Roll=%.2f Pitch=%.2f deg\n",
                        ok ? "SAVED NVS" : "NVS FAIL",
                        cfg.levelRollDeg, cfg.levelPitchDeg);
      if (g_seqState == CALSEQ_LVL_RUN) {
        g_seqState = CALSEQ_DONE;
        g_seqStampMs = nowMs;
        fcControlSetCalBusy(false);
        MON_SERIAL.println("[CAL COMBO] HOAN TAT TAT CA & LUU NVS!");
        setWebEvent("Combo Calib HOAN TAT & Da luu NVS!");
      } else {
        char sub[24];
        snprintf(sub, sizeof(sub), "R:%.1f P:%.1f", cfg.levelRollDeg, cfg.levelPitchDeg);
        setOledToast("MAT PHANG -> NVS!", sub, 2600UL, nowMs);
        setWebEvent(ok ? "Can Mat phang OK -> Da luu Flash NVS!" : "Can Mat phang OK nhung loi ghi NVS!");
      }
    } else if (lvSt == 3) {
      MON_SERIAL.println("[LEVEL CAL] FAIL: May bay bi rung/nghieng!");
      if (g_seqState == CALSEQ_LVL_RUN) {
        g_seqState = CALSEQ_FAIL;
        g_seqStampMs = nowMs;
        fcControlSetCalBusy(false);
        setWebEvent("MAT PHANG THAT BAI: Bi rung/nghieng!");
      } else {
        setOledToast("LEVEL THAT BAI!", "Dat phang & dung yen", 2600UL, nowMs);
        setWebEvent("MAT PHANG THAT BAI: Dat phang & dung yen!");
      }
    }
  }

  switch (g_seqState) {
    case CALSEQ_MAG_PREP:
      if ((nowMs - g_seqStampMs) >= 3000UL) {
        if (startMagCalSession()) {
          g_seqState = CALSEQ_MAG_1;
          g_seqStampMs = nowMs;
        } else {
          g_seqState = CALSEQ_FAIL;
          g_seqStampMs = nowMs;
          fcControlSetCalBusy(false);
        }
      }
      break;

    case CALSEQ_MAG_1:
    case CALSEQ_MAG_2:
    case CALSEQ_MAG_3:
      if (!g_magCalActive) {
        if (g_magCalSuccess) {
          g_seqState = CALSEQ_LVL_WAIT;
          g_seqStampMs = nowMs;
          MON_SERIAL.println("[CAL COMBO] Buoc 3/3: Dat may bay len mat phang trong 4s...");
        } else {
          g_seqState = CALSEQ_FAIL;
          g_seqStampMs = nowMs;
          fcControlSetCalBusy(false);
        }
      } else {
        const uint32_t el = nowMs - g_magCalStartMs;
        if (el >= 20000UL) g_seqState = CALSEQ_MAG_3;
        else if (el >= 10000UL) g_seqState = CALSEQ_MAG_2;
      }
      break;

    case CALSEQ_LVL_WAIT:
      if ((nowMs - g_seqStampMs) >= 4000UL) {
        if (fcControlRequestLevelCal()) {
          g_seqState = CALSEQ_LVL_RUN;
          g_seqStampMs = nowMs;
          g_levelRunning = true;
        } else {
          g_seqState = CALSEQ_FAIL;
          g_seqStampMs = nowMs;
          fcControlSetCalBusy(false);
        }
      }
      break;

    case CALSEQ_DONE:
    case CALSEQ_FAIL:
      if ((nowMs - g_seqStampMs) >= 3000UL) {
        g_seqState = CALSEQ_IDLE;
      }
      break;

    default:
      break;
  }
}

// ----------------------------------------------------------------------------
// WS2812 RGB LED (GPIO48)
// ----------------------------------------------------------------------------
void updateRgbLed(uint32_t nowMs) {
  if (g_seqState == CALSEQ_GYRO || g_gyroRunning) {
    const bool on = (nowMs % 200UL) < 100UL;
    setRgbColor(0, on ? 220 : 0, on ? 255 : 0); // Cyan nhay nhanh = Calib Gyro
    return;
  }
  if (g_seqState == CALSEQ_MAG_PREP) {
    const bool on = (nowMs % 240UL) < 120UL;
    setRgbColor(on ? 255 : 0, on ? 190 : 0, 0); // Vang = Chuan bi xoay la ban
    return;
  }
  if (g_seqState == CALSEQ_MAG_1 || (g_magCalActive && g_seqState == CALSEQ_IDLE && (nowMs - g_magCalStartMs) < 10000UL)) {
    const bool on = (nowMs % 900UL) < 200UL;
    setRgbColor(0, on ? 80 : 0, on ? 255 : 0); // Xanh duong 1 nhip = Truc 1
    return;
  }
  if (g_seqState == CALSEQ_MAG_2 || (g_magCalActive && g_seqState == CALSEQ_IDLE && (nowMs - g_magCalStartMs) < 20000UL)) {
    const uint32_t p = nowMs % 1050UL;
    const bool on = (p < 160UL) || (p >= 280UL && p < 440UL);
    setRgbColor(on ? 190 : 0, 0, on ? 255 : 0); // Tim 2 nhip = Truc 2
    return;
  }
  if (g_seqState == CALSEQ_MAG_3 || g_magCalActive) {
    const uint32_t p = nowMs % 1200UL;
    const bool on = (p < 150UL) || (p >= 250UL && p < 400UL) || (p >= 500UL && p < 650UL);
    setRgbColor(0, on ? 230 : 0, on ? 255 : 0); // Cyan 3 nhip = Truc 3
    return;
  }
  if (g_seqState == CALSEQ_LVL_WAIT) {
    const bool on = (nowMs % 500UL) < 250UL;
    setRgbColor(on ? 255 : 0, on ? 190 : 0, 0);
    return;
  }
  if (g_seqState == CALSEQ_LVL_RUN || g_levelRunning) {
    setRgbColor(255, 80, 0); // Cam = Dang do mat phang
    return;
  }
  if (g_seqState == CALSEQ_DONE) {
    setRgbColor(0, 255, 0);
    return;
  }
  if (g_seqState == CALSEQ_FAIL) {
    const bool on = (nowMs % 200UL) < 100UL;
    setRgbColor(on ? 255 : 0, 0, 0);
    return;
  }

  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (t.escCalStep != 0 || fcControlIsMotorTestActive()) {
    const bool alt = (nowMs % 240UL) < 120UL;
    setRgbColor(alt ? 0 : 210, alt ? 230 : 0, 255); // Cyan/Tim nhap nhay = ESC Calib / Motor Test
    return;
  }
  if (t.failsafe != 0 || !t.mpuOk || !t.rxOk) {
    const bool on = (nowMs % 260UL) < 130UL;
    setRgbColor(on ? 255 : 0, 0, 0); // Do nhay nhanh = Loi IMU / Mat RX / Failsafe
    return;
  }
  if (t.armed) {
    if (t.modeActive == MODE_RTH) {
      const bool pulse = (nowMs % 250UL) < 125UL;
      setRgbColor(pulse ? 255 : 160, pulse ? 80 : 0, pulse ? 0 : 255); // Cam/Tim nhay nhanh = RTH
    } else if (t.modeActive == MODE_POS_HOLD) setRgbColor(0, 120, 255); // Xanh duong = GPS PosHold dang giu
    else if (t.magCalSaved && t.magOk) setRgbColor(0, 255, 0);
    else setRgbColor(0, 200, 255);
    return;
  }
  if (t.armBlockMask != ARM_BLK_NONE) {
    const bool on = (nowMs % 800UL) < 400UL;
    setRgbColor(on ? 255 : 0, on ? 160 : 0, 0); // Vang nhay cham = Bi chan ARM
    return;
  }

  // San sang ARM: Xanh la (da calib du NVS) hoac Xanh duong (chua calib du NVS)
  const bool allCalSaved = t.gyroCalSaved && t.levelCalSaved && t.magCalSaved;
  const uint32_t p = nowMs % 1200UL;
  const bool pulse = (p < 180UL);
  if (allCalSaved) setRgbColor(0, pulse ? 255 : 0, 0);
  else             setRgbColor(0, pulse ? 90 : 0, pulse ? 255 : 0);
}

// ----------------------------------------------------------------------------
// Den dinh huong Truoc/Sau (GPIO10/11) & Strobe/Beacon (GPIO14)
// ----------------------------------------------------------------------------
void updateNavLights(uint32_t nowMs) {
  FcTelemetry t;
  FcConfig cfg;
  fcControlGetTelemetry(t);
  fcControlGetConfig(cfg);

  // Khi ARMED, tu thoat che do test tren ban ve AUTO
  uint8_t mode = g_navLedMode;
  if (t.armed && (mode == NAV_LED_ON || mode == NAV_LED_TEST_STROBE)) {
    mode = NAV_LED_AUTO;
    g_navLedMode = NAV_LED_AUTO;
  }

  // Che do test tren ban (khi DISARMED) luon chay ke ca chua bat tay RX
  if (!t.armed) {
    if (mode == NAV_LED_ON) {
      setNavLightOutputs(true, true, true);
      return;
    }
    if (mode == NAV_LED_TEST_STROBE) {
      const uint32_t p = nowMs % 1000UL;
      const bool strobe = (p < 85UL) || (p >= 185UL && p < 270UL);
      setNavLightOutputs(true, true, strobe);
      return;
    }
  }

  // An toan bay: Failsafe / Mat RX / Loi IMU luon nhay canh bao khan cap (5 Hz)
  if (t.failsafe != 0 || !t.mpuOk || !t.rxOk) {
    const bool flash = (nowMs % 200UL) < 100UL;
    setNavLightOutputs(flash, flash, flash);
    return;
  }

  if (mode == NAV_LED_OFF) {
    setNavLightOutputs(false, false, false);
    return;
  }

  // Dang hieu chuan / Test motor / Calib ESC -> nhay xen ke Truoc-Sau
  const bool maint = (g_seqState != CALSEQ_IDLE) || g_gyroRunning || g_levelRunning ||
                     g_magCalActive || (t.escCalStep != 0) || fcControlIsMotorTestActive();
  if (maint) {
    const uint32_t p = nowMs % 400UL;
    const bool alt = (p < 200UL);
    setNavLightOutputs(alt, !alt, p < 90UL);
    return;
  }

  // Dang bay (ARMED): Truoc/Sau sang lien tuc ro huong; Strobe bao Mode bay
  if (t.armed) {
    bool strobe = false;
    if (t.modeActive == MODE_RTH) {
      // RTH dang quay ve Home: Strobe nhay nhanh 4 Hz de phan biet ngay
      strobe = (nowMs % 250UL) < 125UL;
    } else if (t.modeActive == MODE_POS_HOLD) {
      const bool gpsHealthy = t.gpsFix && (t.gpsSats >= cfg.gpsMinSats);
      if (gpsHealthy) {
        // PosHold GPS tot: Strobe chop 3 nhip / 1.0s
        const uint32_t p = nowMs % 1000UL;
        strobe = (p < 80UL) || (p >= 170UL && p < 250UL) || (p >= 340UL && p < 420UL);
      } else {
        // PosHold thieu GPS: nhay canh bao nhanh
        strobe = (nowMs % 500UL) < 220UL;
      }
    } else {
      // Angle Mode: Strobe chop kep hang khong 2 nhip / 1.0s
      const uint32_t p = nowMs % 1000UL;
      strobe = (p < 85UL) || (p >= 185UL && p < 270UL);
    }
    setNavLightOutputs(true, true, strobe);
    return;
  }

  // DISARMED nhung bi chan ARM -> Truoc/Sau sang, Strobe nhay kep canh bao (chu ky 700ms)
  if (t.armBlockMask != ARM_BLK_NONE) {
    const uint32_t p = nowMs % 700UL;
    const bool strobe = (p < 95UL) || (p >= 185UL && p < 280UL);
    setNavLightOutputs(true, true, strobe);
    return;
  }

  // DISARMED san sang bay -> Truoc/Sau sang dinh huong, Strobe chay che do Beacon cham (1.2s)
  const bool beacon = (nowMs % 1200UL) < 110UL;
  setNavLightOutputs(true, true, beacon);
}

// ----------------------------------------------------------------------------
// 3 Nut nhan Menu (UP=GPIO4, DOWN=GPIO5, OK=GPIO21) & Giao dien OLED 0.96"
// ----------------------------------------------------------------------------
void pollOledButtons(uint32_t nowMs) {
  if (!g_oled.isReady()) return;

  bool pressed[3] = { false, false, false };
  for (int i = 0; i < 3; ++i) {
    const bool rawLow = (digitalRead(g_btns[i].pin) == LOW);
    if (rawLow != g_btns[i].lastRawLow) {
      g_btns[i].lastRawLow = rawLow;
      g_btns[i].lastChangeMs = nowMs;
    } else if ((uint32_t)(nowMs - g_btns[i].lastChangeMs) >= 35UL) {
      if (rawLow != g_btns[i].stableLow) {
        g_btns[i].stableLow = rawLow;
        if (rawLow) pressed[i] = true;
      }
    }
  }
  if (!pressed[0] && !pressed[1] && !pressed[2]) return;

  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (t.armed) {
    g_oledMode = OLED_HOME;
    g_oledHomePage = 0;
    return;
  }

  // Dong Toast neu khong trong calib
  if (g_oledToast[0] != '\0' && (int32_t)(nowMs - g_oledToastUntilMs) < 0 &&
      g_seqState == CALSEQ_IDLE && !g_magCalActive && !g_gyroRunning && !g_levelRunning) {
    g_oledToastUntilMs = 0;
    g_oledToast[0] = '\0';
    g_oledDirty = true;
    return;
  }

  // DONE / FAIL cua chuoi combo
  if (g_seqState == CALSEQ_DONE || g_seqState == CALSEQ_FAIL) {
    if (pressed[0] || pressed[2]) {
      g_seqState = CALSEQ_IDLE;
      g_oledDirty = true;
    }
    return;
  }

  // Dang trong bat ky qua trinh Calib nao: UP = Huy an toan
  if (g_seqState != CALSEQ_IDLE || g_magCalActive || g_gyroRunning || g_levelRunning) {
    if (pressed[0]) {
      cancelAllCalibrations(nowMs);
      MON_SERIAL.println("[CAL] Da huy qua trinh hieu chuan bang nut UP.");
      g_oledDirty = true;
    }
    return;
  }

  // Submenu: Chinh huong La ban (0..11)
  if (g_oledMode == OLED_ORIENT_CFG) {
    if (pressed[0]) {
      g_editMagOrient = (g_editMagOrient == 0) ? 11 : (uint8_t)(g_editMagOrient - 1);
      FcConfig c; fcControlGetConfig(c);
      c.magOrient = g_editMagOrient;
      fcControlSetConfig(c);
      g_oledDirty = true;
    } else if (pressed[1]) {
      g_editMagOrient = (uint8_t)((g_editMagOrient + 1) % 12);
      FcConfig c; fcControlGetConfig(c);
      c.magOrient = g_editMagOrient;
      fcControlSetConfig(c);
      g_oledDirty = true;
    } else if (pressed[2]) {
      FcConfig c; fcControlGetConfig(c);
      c.magOrient = g_editMagOrient;
      const bool ok = fcStorageSave(c);
      fcControlZeroYaw();
      g_oledMode = OLED_HOME;
      setOledToast("HUONG LB -> NVS", ok ? "Da luu huong moi" : "Loi ghi NVS!", 2000UL, nowMs);
      g_oledDirty = true;
    }
    return;
  }

  // Submenu: Xem NVS & PID/TPA
  if (g_oledMode == OLED_VIEW_NVS) {
    if (pressed[0] || pressed[1]) {
      g_oledNvsSubPage = (g_oledNvsSubPage == 0) ? 1 : 0;
      g_oledDirty = true;
    } else if (pressed[2]) {
      g_oledMode = OLED_MENU;
      g_oledDirty = true;
    }
    return;
  }

  // Submenu: Xac nhan Reset NVS
  if (g_oledMode == OLED_CONFIRM_RST) {
    if (pressed[2]) {
      FcConfig defCfg;
      setDefaultFcConfig(defCfg);
      fcControlSetConfig(defCfg);
      fcStorageClear();
      g_oledMode = OLED_HOME;
      setOledToast("DA XOA NVS!", "Ve thong so mac dinh", 2400UL, nowMs);
      MON_SERIAL.println("[NVS] Da xoa Flash NVS & khoi phuc mac dinh.");
      g_oledDirty = true;
    } else if (pressed[0] || pressed[1]) {
      g_oledMode = OLED_MENU;
      g_oledDirty = true;
    }
    return;
  }

  // Man hinh chinh (3 trang)
  if (g_oledMode == OLED_HOME) {
    if (pressed[2]) {
      g_oledMode = OLED_MENU;
      g_oledMenuIdx = 0;
      g_oledDirty = true;
    } else if (pressed[0]) {
      g_oledHomePage = (g_oledHomePage == 0) ? 2 : (uint8_t)(g_oledHomePage - 1);
      g_oledDirty = true;
    } else if (pressed[1]) {
      g_oledHomePage = (uint8_t)((g_oledHomePage + 1) % 3);
      g_oledDirty = true;
    }
    return;
  }

  // Menu chon chuc nang (9 muc)
  static constexpr int8_t kMenuCount = 9;
  if (pressed[0]) {
    g_oledMenuIdx = (g_oledMenuIdx <= 0) ? (kMenuCount - 1) : (g_oledMenuIdx - 1);
    g_oledDirty = true;
  } else if (pressed[1]) {
    g_oledMenuIdx = (int8_t)((g_oledMenuIdx + 1) % kMenuCount);
    g_oledDirty = true;
  } else if (pressed[2]) {
    g_oledDirty = true;
    switch (g_oledMenuIdx) {
      case 0: // 1. Calib Gyro -> NVS
        g_oledMode = OLED_HOME;
        if (fcControlRequestGyroCal()) {
          g_gyroRunning = true;
          g_gyroPct = 0;
        } else {
          setOledToast("LOI CALIB GYRO", "Kiem tra MPU6050", 2200UL, nowMs);
        }
        break;
      case 1: // 2. Calib Mat Phang -> NVS
        g_oledMode = OLED_HOME;
        if (fcControlRequestLevelCal()) {
          g_levelRunning = true;
          g_levelPct = 0;
        } else {
          setOledToast("LOI CALIB LEVEL", "Kiem tra MPU6050", 2200UL, nowMs);
        }
        break;
      case 2: // 3. Calib La Ban 30s -> NVS
        g_oledMode = OLED_HOME;
        if (!startMagCalSession()) {
          setOledToast("LOI QMC5883P!", "Khong thay la ban", 2200UL, nowMs);
        }
        break;
      case 3: // 4. Calib Tat Ca (Gyro + Mag 30s + Level -> NVS)
        g_oledMode = OLED_HOME;
        if (!startComboCalSequence(nowMs)) {
          setOledToast("LOI KHOI CHAY", "Kiem tra IMU / ARM", 2200UL, nowMs);
        }
        break;
      case 4: { // 5. Chinh huong La Ban
        FcConfig c; fcControlGetConfig(c);
        g_editMagOrient = c.magOrient;
        g_oledMode = OLED_ORIENT_CFG;
        break;
      }
      case 5: // 6. Zero Yaw & Baro
        g_oledMode = OLED_HOME;
        fcControlZeroYaw();
        g_bmp.zeroRelativeAltitude();
        g_baroVelInit = false;
        setOledToast("ZERO YAW & BARO", "Da dat goc = 0", 1800UL, nowMs);
        break;
      case 6: // 7. Xem Thong So NVS & PID
        g_oledNvsSubPage = 0;
        g_oledMode = OLED_VIEW_NVS;
        break;
      case 7: // 8. Xoa NVS / Mac dinh
        g_oledMode = OLED_CONFIRM_RST;
        break;
      default: // 9. Thoat Menu
        g_oledMode = OLED_HOME;
        break;
    }
  }
}

uint8_t calcPctU32(uint32_t num, uint32_t den) {
  if (den == 0UL) return 100;
  const uint32_t p = (num * 100UL) / den;
  return (uint8_t)((p > 100UL) ? 100UL : p);
}

float normHeading360(float deg) {
  if (!isfinite(deg)) return 0.0f;
  float h = fmodf(deg, 360.0f);
  if (h < 0.0f) h += 360.0f;
  return h;
}

void formatArmBlockShort(uint8_t mask, char *out, size_t len) {
  if (mask == ARM_BLK_NONE) {
    snprintf(out, len, "SAN SANG ARM (CH6)");
    return;
  }
  out[0] = '\0';
  auto add = [&](const char *tag) {
    if (strlen(out) + strlen(tag) + 2 < len) {
      if (out[0] != '\0') strcat(out, " ");
      strcat(out, tag);
    }
  };
  if (mask & ARM_BLK_NO_IMU)   add("IMU");
  if (mask & ARM_BLK_RX_LOST)  add("RX");
  if (mask & ARM_BLK_THROTTLE) add("GA>0");
  if (mask & ARM_BLK_TILT)     add("NGHIENG");
  if (mask & ARM_BLK_CAL)      add("CAL");
  if (mask & ARM_BLK_SW_HIGH)  add("TAT-CH6");
}

void updateOledUi(uint32_t nowMs) {
  if (!g_oled.isReady()) return;

  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (t.armed) {
    g_oledMode = OLED_HOME;
    g_oledHomePage = 0;
  }

  g_oled.clear();

  // 1. Chuoi Combo Calib (Gyro -> Mag 30s -> Level -> NVS)
  if (!t.armed && g_seqState != CALSEQ_IDLE) {
    if (g_seqState == CALSEQ_GYRO) {
      g_oled.drawHeader("COMBO 1/3: GYRO NVS");
      g_oled.drawProgressBar(4, 15, 120, 10, g_gyroPct);
      g_oled.drawText(0, 30, "Giu may bay DUNG YEN!");
      g_oled.drawTextF(0, 41, 1, true, "Tien do: %3u%%", (unsigned)g_gyroPct);
      g_oled.drawText(0, 55, "[UP]: Huy Calib");
    } else if (g_seqState == CALSEQ_MAG_PREP) {
      const uint8_t pct = calcPctU32(nowMs - g_seqStampMs, 3000UL);
      g_oled.drawHeader("COMBO 2/3: LA BAN 3s");
      g_oled.drawProgressBar(4, 15, 120, 10, pct);
      g_oled.drawText(0, 30, "Cam drone len san sang");
      g_oled.drawText(0, 41, "Sap xoay 3 truc 30s");
      g_oled.drawText(0, 55, "[UP]: Huy Calib");
    } else if (g_seqState == CALSEQ_MAG_1 || g_seqState == CALSEQ_MAG_2 || g_seqState == CALSEQ_MAG_3) {
      const uint32_t el = nowMs - g_magCalStartMs;
      const uint8_t ax = (g_seqState == CALSEQ_MAG_1) ? 1 : (g_seqState == CALSEQ_MAG_2 ? 2 : 3);
      const uint32_t axBase = (uint32_t)(ax - 1) * 10000UL;
      const uint32_t axEl = (el > axBase) ? (el - axBase) : 0;
      const uint8_t axPct = calcPctU32(axEl, 10000UL);
      const char *hdr = (ax == 1) ? "LA BAN 1/3: NGANG" : (ax == 2 ? "LA BAN 2/3: DOC" : "LA BAN 3/3: NGHIENG");
      const char *hint = (ax == 1) ? "Xoay ngang 360 do" : (ax == 2 ? "Chuc mui doc 360 do" : "Lat nghieng 360 do");
      g_oled.drawHeader(hdr);
      g_oled.drawProgressBar(4, 15, 120, 10, axPct);
      g_oled.drawTextF(0, 29, 1, true, "Diem:%3u  Tong:%3u%%", (unsigned)g_magCalPtCount, (unsigned)g_magCalPct);
      g_oled.drawText(0, 41, hint);
      g_oled.drawText(0, 55, "[UP]: Huy Calib");
    } else if (g_seqState == CALSEQ_LVL_WAIT) {
      const uint8_t pct = calcPctU32(nowMs - g_seqStampMs, 4000UL);
      g_oled.drawHeader("COMBO 3/3: DAT PHANG");
      g_oled.drawProgressBar(4, 15, 120, 10, pct);
      g_oled.drawText(0, 30, "Dat quad len mat phang");
      g_oled.drawTextF(0, 41, 1, true, "R:%+5.1f  P:%+5.1f", t.rollDeg, t.pitchDeg);
      g_oled.drawText(0, 55, "[UP]: Huy Calib");
    } else if (g_seqState == CALSEQ_LVL_RUN) {
      g_oled.drawHeader("DO MAT PHANG -> NVS");
      g_oled.drawProgressBar(4, 15, 120, 10, g_levelPct);
      g_oled.drawText(0, 30, "KHONG CHAM VAO DRONE!");
      g_oled.drawTextF(0, 41, 1, true, "Tien do: %3u%%", (unsigned)g_levelPct);
    } else if (g_seqState == CALSEQ_DONE) {
      g_oled.drawHeader("CALIB HOAN TAT (NVS)");
      g_oled.drawText(0, 18, "Gyro + La Ban + Level");
      g_oled.drawText(0, 30, "Da luu vao Flash NVS!");
      g_oled.drawText(0, 52, "[OK/UP]: Quay lai");
    } else {
      g_oled.drawHeader("CALIB THAT BAI!");
      g_oled.drawText(0, 18, "Kiem tra cam bien");
      g_oled.drawText(0, 30, "hoac giu yen/xoay du");
      g_oled.drawText(0, 52, "[OK/UP]: Dong");
    }
    g_oled.display();
    return;
  }

  // 2. Calib La Ban don le (30s -> NVS)
  if (!t.armed && g_magCalActive) {
    const uint32_t el = nowMs - g_magCalStartMs;
    const uint8_t ax = (el < 10000UL) ? 1 : (el < 20000UL ? 2 : 3);
    const uint8_t sec = (uint8_t)min(30UL, el / 1000UL);
    const char *hint = (ax == 1) ? "Xoay ngang 360 do" : (ax == 2 ? "Chuc mui doc 360 do" : "Lat nghieng 360 do");
    char hdr[22];
    snprintf(hdr, sizeof(hdr), "CAL LA BAN %u/3 (NVS)", (unsigned)ax);
    g_oled.drawHeader(hdr);
    g_oled.drawProgressBar(4, 15, 120, 10, g_magCalPct);
    g_oled.drawTextF(0, 29, 1, true, "%2us/30s  Pts:%u", (unsigned)sec, (unsigned)g_magCalPtCount);
    g_oled.drawText(0, 41, hint);
    g_oled.drawText(0, 55, "[UP]: Huy Calib");
    g_oled.display();
    return;
  }

  // 3. Calib Gyro / Mat phang don le (-> NVS)
  if (!t.armed && (g_gyroRunning || g_levelRunning)) {
    g_oled.drawHeader(g_gyroRunning ? "CALIB GYRO -> NVS" : "MAT PHANG -> NVS");
    g_oled.drawProgressBar(4, 15, 120, 10, g_gyroRunning ? g_gyroPct : g_levelPct);
    g_oled.drawText(0, 30, "Giu may bay DUNG YEN!");
    g_oled.drawTextF(0, 41, 1, true, "R:%+5.1f  P:%+5.1f", t.rollDeg, t.pitchDeg);
    g_oled.drawText(0, 55, "[UP]: Huy Calib");
    g_oled.display();
    return;
  }

  // 3b. Hien thi trang thai ESC Calibration neu dang chay tu Web/UART
  if (!t.armed && t.escCalStep != 0) {
    const bool isMax = (t.escCalStep == 1 || t.escCalStep == 3);
    g_oled.drawHeader(isMax ? "ESC CALIB: MAX 2000" : "ESC CALIB: MIN 1000");
    g_oled.drawText(0, 18, (t.escCalStep == 3) ? "Auto 8s: Cam pin LiPo" :
                           (t.escCalStep == 4) ? "Auto: Luu diem MIN..." :
                           isMax ? "Dang phat MAX 2000us" : "Dang ha MIN 1000us");
    if (t.escCalStep == 3 || t.escCalStep == 4) {
      g_oled.drawTextF(0, 34, 1, true, "Con lai: %.1f s", t.escCalRemMs * 0.001f);
    }
    g_oled.drawText(0, 54, "THAO CANH QUAT AN TOAN");
    g_oled.display();
    return;
  }

  // 4. Toast thong bao ket qua
  if (!t.armed && g_oledToast[0] != '\0' && (int32_t)(nowMs - g_oledToastUntilMs) < 0) {
    g_oled.drawHeader("THONG BAO");
    g_oled.drawText(2, 20, g_oledToast);
    if (g_oledToastSub[0] != '\0') g_oled.drawText(2, 34, g_oledToastSub);
    g_oled.drawText(0, 54, "[Bam nut bat ky]: Tiep");
    g_oled.display();
    return;
  }

  // 5. Submenu: Chinh huong La Ban QMC5883P
  const float hdg360 = normHeading360(t.magHeadingDeg);
  int hdgInt = ((int)lroundf(hdg360)) % 360;
  if (hdgInt < 0) hdgInt += 360;
  static const char *const kDirShort[8] = { "N ", "NE", "E ", "SE", "S ", "SW", "W ", "NW" };
  const uint8_t dirIdx = (uint8_t)(((int)lroundf(hdg360 / 45.0f)) & 7);

  if (!t.armed && g_oledMode == OLED_ORIENT_CFG) {
    static const char *const kOrientNames[12] = {
      "0: Chuan (0 deg)",
      "1: CW 90 deg",
      "2: CW 180 deg",
      "3: CW 270 deg",
      "4: Lat mat 0 deg",
      "5: Lat mat CW 90",
      "6: Lat mat CW 180",
      "7: Lat mat CW 270",
      "8: Dao Y (Mac dinh)",
      "9: Dao Y + CW 90",
      "10: Dao Y + CW 180",
      "11: Dao Y + CW 270"
    };
    g_oled.drawHeader("HUONG LA BAN (NVS)");
    g_oled.drawText(0, 14, kOrientNames[g_editMagOrient % 12]);
    g_oled.drawTextF(0, 28, 1, true, "Huong hien tai: %03d %-2s", hdgInt, kDirShort[dirIdx]);
    g_oled.drawText(0, 41, "[UP/DN]: Doi huong");
    g_oled.drawText(0, 54, "[OK]: Luu vao NVS");
    g_oled.display();
    return;
  }

  // 6. Submenu: Xem thong so da luu trong NVS & PID/TPA
  if (!t.armed && g_oledMode == OLED_VIEW_NVS) {
    FcConfig c;
    fcControlGetConfig(c);
    if (g_oledNvsSubPage == 0) {
      g_oled.drawHeader("NVS: CALIB DA LUU");
      g_oled.drawTextF(0, 12, 1, true, "GY %s:%+.1f %+.1f %+.1f",
                       c.gyroCalValid ? "OK" : "NO", c.gyroBias[0], c.gyroBias[1], c.gyroBias[2]);
      g_oled.drawTextF(0, 23, 1, true, "LV %s:R%+.2f P%+.2f",
                       c.levelCalValid ? "OK" : "NO", c.levelRollDeg, c.levelPitchDeg);
      g_oled.drawTextF(0, 34, 1, true, "MG %s:%.0f,%.0f,%.0f",
                       c.magCalValid ? "OK" : "NO", c.magOffset[0], c.magOffset[1], c.magOffset[2]);
      g_oled.drawTextF(0, 45, 1, true, "Sc:%.2f %.2f Ori:%u",
                       c.magScale[0], c.magScale[1], (unsigned)c.magOrient);
    } else {
      g_oled.drawHeader("NVS: PID 2-LOOP & TPA");
      g_oled.drawTextF(0, 12, 1, true, "AngP: R%.2f P%.2f", c.angRollP, c.angPitchP);
      g_oled.drawTextF(0, 23, 1, true, "Rate: %.2f %.2f %.3f", c.rateRpP, c.rateRpI, c.rateRpD);
      g_oled.drawTextF(0, 34, 1, true, "Yaw : A%.1f R%.2f %.2f", c.yawAngleP, c.yawRateP, c.yawRateI);
      g_oled.drawTextF(0, 45, 1, true, "TPA : %.0fus  %.0f%%", c.tpaBreakUs, c.tpaRate * 100.0f);
    }
    g_oled.drawText(0, 56, "[UP/DN]Trang [OK]Ve");
    g_oled.display();
    return;
  }

  // 7. Submenu: Xac nhan Reset NVS
  if (!t.armed && g_oledMode == OLED_CONFIRM_RST) {
    g_oled.drawHeader("XOA NVS & MAC DINH?");
    g_oled.drawText(0, 16, "Se xoa toan bo Calib");
    g_oled.drawText(0, 27, "Gyro/Level/Mag & PID");
    g_oled.drawText(0, 42, "[OK] : Dong y XOA");
    g_oled.drawText(0, 53, "[UP/DN] : Huy bo");
    g_oled.display();
    return;
  }

  // 8. Menu Calib chinh (9 muc, cua so cuon 5 dong)
  if (!t.armed && g_oledMode == OLED_MENU) {
    static const char *const kMenuItems[9] = {
      "1. Calib Gyro (NVS)",
      "2. Calib Mat Phang",
      "3. Calib La Ban 30s",
      "4. Calib Tat Ca NVS",
      "5. Huong La Ban",
      "6. Zero Yaw & Baro",
      "7. Xem NVS & PID/TPA",
      "8. Reset NVS Default",
      "9. Thoat Menu"
    };
    g_oled.drawHeader("MENU CALIB (OK:CHON)");
    int8_t top = (int8_t)(g_oledMenuIdx - 2);
    if (top < 0) top = 0;
    if (top > 4) top = 4;
    for (int8_t row = 0; row < 5; ++row) {
      const int8_t idx = top + row;
      const int16_t y = 12 + row * 10;
      if (idx == g_oledMenuIdx) {
        g_oled.fillRect(0, y - 1, 128, 9, true);
        g_oled.drawText(2, y, kMenuItems[idx], 1, false);
      } else {
        g_oled.drawText(2, y, kMenuItems[idx], 1, true);
      }
    }
    g_oled.display();
    return;
  }

  // 9. Man hinh chinh (Page 1: La Ban & GPS/Baro)
  if (!t.armed && g_oledHomePage == 1) {
    const char *hdr = !t.magOk ? "LA BAN: LOI QMC5883P!"
                               : (t.magCalSaved ? "LA BAN QMC (NVS OK)" : "LA BAN (CHUA CALIB)");
    g_oled.drawHeader(hdr);
    g_oled.drawCircle(28, 33, 13, true);
    g_oled.drawText(26, 11, "N");
    g_oled.drawText(26, 48, "S");
    g_oled.drawText(6, 30, "W");
    g_oled.drawText(45, 30, "E");

    if (t.magOk) {
      g_oled.fillRect(27, 32, 3, 3, true);
      const float rad = hdg360 * DEG_TO_RAD_F;
      const int16_t tipX = (int16_t)lroundf(28.0f + 11.0f * sinf(rad));
      const int16_t tipY = (int16_t)lroundf(33.0f - 11.0f * cosf(rad));
      g_oled.drawLine(28, 33, tipX, tipY, true);
      g_oled.fillRect((int16_t)(tipX - 1), (int16_t)(tipY - 1), 3, 3, true);

      g_oled.drawTextF(60, 11, 2, true, "%03d", hdgInt);
      g_oled.drawCircle(100, 13, 2, true);
      g_oled.drawTextF(60, 28, 1, true, "Huong: %-2s", kDirShort[dirIdx]);
      g_oled.drawTextF(60, 37, 1, true, "Alt:%+5.1fm", t.baroAltM);
      g_oled.drawTextF(60, 46, 1, true, "GPS:%s %u", t.gpsFix ? "FX" : (t.gpsOk ? "WT" : "NO"), (unsigned)t.gpsSats);
    } else {
      g_oled.drawText(26, 30, "X");
      g_oled.drawText(60, 22, "LOI QMC5883P");
      g_oled.drawText(60, 34, "Kiem tra I2C0");
    }
    g_oled.drawText(0, 56, "[OK]Menu [UP/DN]Trang");
    g_oled.display();
    return;
  }

  // 10. Man hinh chinh (Page 2: RC SBUS & PID/TPA)
  if (!t.armed && g_oledHomePage == 2) {
    FcConfig c; fcControlGetConfig(c);
    g_oled.drawHeader("SBUS RX & PID / TPA");
    g_oled.drawTextF(0, 12, 1, true, "R:%4u P:%4u T:%4u",
                     (unsigned)t.rcUs[0], (unsigned)t.rcUs[1], (unsigned)t.rcUs[2]);
    g_oled.drawTextF(0, 22, 1, true, "Y:%4u M:%4u A:%4u",
                     (unsigned)t.rcUs[3], (unsigned)t.rcUs[4], (unsigned)t.rcUs[5]);
    g_oled.drawTextF(0, 33, 1, true, "AngP:%.1f RP:%.2f/%.2f",
                     c.angRollP, c.rateRpP, c.rateRpI);
    g_oled.drawTextF(0, 44, 1, true, "TPA:%.0fus/%.0f%% %.0fHz",
                     c.tpaBreakUs, c.tpaRate * 100.0f, t.loopHz);
    g_oled.drawText(0, 56, "[OK]Menu [UP/DN]Trang");
    g_oled.display();
    return;
  }

  // 11. Man hinh chinh (Page 0: Tong quan bay & trang thai NVS)
  char hdr[22];
  if (t.armed) {
    const char *mStr = (t.modeActive == MODE_RTH) ? "ARM RTH"
                      : ((t.modeActive == MODE_POS_HOLD) ? "ARM POS" : "ARM ANG");
    snprintf(hdr, sizeof(hdr), "%s TPA:%.2f %3.0f", mStr, t.tpaScale, t.loopHz);
  } else {
    const char *mStr = (t.modeReq == MODE_RTH) ? ((t.modeActive == MODE_RTH) ? "RTH" : "RT*")
                      : ((t.modeReq == MODE_POS_HOLD) ? ((t.modeActive == MODE_POS_HOLD) ? "POS" : "WT*") : "ANG");
    snprintf(hdr, sizeof(hdr), "DIS %s %3.0f RX:%s", mStr, t.loopHz, t.rxOk ? "OK" : "NO");
  }
  g_oled.drawHeader(hdr);

  g_oled.drawTextF(0, 11, 1, true, "GY:%s LV:%s MG:%s",
                   t.gyroCalSaved ? "OK " : "CAL",
                   t.levelCalSaved ? "OK " : "CAL",
                   t.magCalSaved ? "OK " : "CAL");
  g_oled.drawTextF(0, 20, 1, true, "MPU:%s BMP:%s GPS:%s",
                   t.mpuOk ? "OK" : "NO",
                   t.baroOk ? "OK" : "NO",
                   t.gpsFix ? "FX" : (t.gpsOk ? "WT" : "NO"));
  g_oled.drawTextF(0, 29, 1, true, "R:%+5.1f  P:%+5.1f", t.rollDeg, t.pitchDeg);
  if (t.magOk) {
    g_oled.drawTextF(0, 38, 1, true, "LB:%03d %-2s  YAW:%+4.0f", hdgInt, kDirShort[dirIdx], t.yawDeg);
  } else {
    g_oled.drawTextF(0, 38, 1, true, "LB:LOI     YAW:%+4.0f", t.yawDeg);
  }

  if (t.armed) {
    g_oled.drawTextF(0, 47, 1, true, "GA:%4u REC:%lu",
                     (unsigned)t.rcUs[2], (unsigned long)t.bbSamples);
    g_oled.drawText(0, 56, "DANG BAY - KHOA MENU");
  } else {
    char blk[22];
    formatArmBlockShort(t.armBlockMask, blk, sizeof(blk));
    if (t.armBlockMask == ARM_BLK_NONE) g_oled.drawText(0, 47, blk);
    else g_oled.drawTextF(0, 47, 1, true, "CHAN:%-16s", blk);
    g_oled.drawTextF(0, 56, 1, true, "[OK]Menu [U/D] LOG:%u",
                     (unsigned)fcControlBlackbox().fileCount());
  }
  g_oled.display();
}

// ----------------------------------------------------------------------------
// Shared JSON Builders, Config Setter & Action Executor (HTTP + UART)
// ----------------------------------------------------------------------------
int formatTelemetryJson(char *buf, size_t cap, bool withType) {
  FcTelemetry t;
  fcControlGetTelemetry(t);
  const bool mt = fcControlIsMotorTestActive();
  BlackboxLogger &bb = fcControlBlackbox();

  return snprintf(
    buf, cap,
    "%s\"ms\":%lu,\"hz\":%.1f,\"ovr\":%lu,\"arm\":%d,\"mode\":[%u,%u],\"fs\":%u,\"blk\":%u,\"sat\":%d,"
    "\"ok\":[%d,%d,%d,%d,%d,%d],"
    "\"nv\":[%d,%d,%d],"
    "\"att\":[%.2f,%.2f,%.1f],\"tgt\":[%.2f,%.2f],"
    "\"gyro\":[%.1f,%.1f,%.1f],\"acc\":[%.2f,%.2f,%.2f],"
    "\"mag\":[%.1f,%.1f,%.1f,%.1f],"
    "\"baro\":[%.2f,%.2f,%.2f,%.1f],"
    "\"gps\":[%u,%u,%.1f,%.6f,%.6f,%.1f,%.1f],"
    "\"pos\":[%.2f,%.2f,%.2f,%.2f],"
    "\"hm\":[%d,%.6f,%.6f,%.1f,%.0f,%d],"
    "\"hl\":[%.6f,%.6f],"
    "\"tsq\":%lu,"
    "\"rc\":[%u,%u,%u,%u,%u,%u],"
    "\"esc\":[%u,%u,%u,%u],"
    "\"tpa\":%.2f,\"pid\":[%.1f,%.1f,%.1f],"
    "\"cal\":[%u,%d,%u,%d,%u,%d,%u,%u],"
    "\"bb\":[%d,%lu,%u,%d],"
    "\"ec\":[%u,%u,%d],"
    "\"mt\":%d,\"evId\":%lu,\"ev\":\"%s\"}",
    withType ? "{\"type\":\"fc\"," : "{",
    (unsigned long)t.ms, t.loopHz, (unsigned long)t.loopOverrunCount,
    t.armed ? 1 : 0, (unsigned)t.modeReq, (unsigned)t.modeActive,
    (unsigned)t.failsafe, (unsigned)t.armBlockMask, t.mixSaturated ? 1 : 0,
    t.rxOk ? 1 : 0, t.mpuOk ? 1 : 0, t.magOk ? 1 : 0,
    t.baroOk ? 1 : 0, t.gpsOk ? 1 : 0, t.gpsFix ? 1 : 0,
    t.gyroCalSaved ? 1 : 0, t.levelCalSaved ? 1 : 0, t.magCalSaved ? 1 : 0,
    t.rollDeg, t.pitchDeg, t.yawDeg, t.tgtRollDeg, t.tgtPitchDeg,
    t.gyroDps[0], t.gyroDps[1], t.gyroDps[2],
    t.accG[0], t.accG[1], t.accG[2],
    t.magHeadingDeg, t.magUt[0], t.magUt[1], t.magUt[2],
    t.baroAltM, t.baroVelMs, t.baroPressHpa, t.baroTempC,
    (unsigned)t.gpsSats, (unsigned)t.gpsSatsView, t.gpsHdop,
    t.gpsLat, t.gpsLon, t.gpsAltM, t.gpsSpdKmh,
    t.posErrNm, t.posErrEm, t.gpsVelN, t.gpsVelE,
    t.homeValid ? 1 : 0, t.homeLat, t.homeLon, t.homeDistM, t.homeBrgDeg, t.rthArrived ? 1 : 0,
    t.holdLat, t.holdLon,
    (unsigned long)t.trackSeq,
    t.rcUs[0], t.rcUs[1], t.rcUs[2], t.rcUs[3], t.rcUs[4], t.rcUs[5],
    t.escUs[0], t.escUs[1], t.escUs[2], t.escUs[3],
    t.tpaScale, t.pidOut[0], t.pidOut[1], t.pidOut[2],
    (unsigned)g_seqState, g_gyroRunning ? 1 : 0, (unsigned)g_gyroPct,
    g_levelRunning ? 1 : 0, (unsigned)g_levelPct,
    g_magCalActive ? 1 : 0, (unsigned)g_magCalPct, (unsigned)g_magCalPtCount,
    t.bbRec ? 1 : 0, (unsigned long)t.bbSamples, (unsigned)bb.fileCount(), bb.isSavingPending() ? 1 : 0,
    (unsigned)t.escCalStep, (unsigned)t.escCalRemMs, g_bootEscArmed ? 1 : 0,
    mt ? 1 : 0, (unsigned long)g_webEvId, g_webEvMsg
  );
}

int formatConfigJson(char *buf, size_t cap, bool withType) {
  FcConfig c;
  fcControlGetConfig(c);
  return snprintf(
    buf, cap,
    "%s\"ang\":[%.3f,%.3f,%.1f,%.1f],"
    "\"rp\":[%.3f,%.3f,%.4f,%.1f],"
    "\"yaw\":[%.3f,%.3f,%.3f,%.4f,%.1f,%.0f],"
    "\"flt\":[%.1f,%.1f,%.2f,%.1f,%.1f,%.2f],"
    "\"tpa\":[%.0f,%.2f],"
    "\"cal\":[%u,%.3f,%.3f,%.3f,%u,%.2f,%.2f,%u,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.1f,%.2f,%u],"
    "\"rx\":[%u,%u,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f],"
    "\"pos\":[%.3f,%.3f,%.3f,%.3f,%.1f,%u,%.2f,%.1f],"
    "\"bbHz\":%u}",
    withType ? "{\"type\":\"cfg\"," : "{",
    c.angRollP, c.angPitchP, c.maxAngleDeg, c.maxRateRpDps,
    c.rateRpP, c.rateRpI, c.rateRpD, c.rateRpImax,
    c.yawAngleP, c.yawRateP, c.yawRateI, c.yawRateD, c.maxYawRateDps, c.yawHoldOn,
    c.gyroLpfHz, c.dLpfHz, c.compTauSec, c.rcDeadbandUs, c.yawDeadbandUs, c.rcExpo,
    c.tpaBreakUs, c.tpaRate,
    (unsigned)c.gyroCalValid, c.gyroBias[0], c.gyroBias[1], c.gyroBias[2],
    (unsigned)c.levelCalValid, c.levelRollDeg, c.levelPitchDeg,
    (unsigned)c.magCalValid, c.magOffset[0], c.magOffset[1], c.magOffset[2],
    c.magScale[0], c.magScale[1], c.magScale[2], c.magDeclDeg, c.magBlendRate, (unsigned)c.magOrient,
    (unsigned)c.rcMap, (unsigned)c.sbusInvert,
    c.imuSign[0], c.imuSign[1], c.imuSign[2],
    c.rcSign[0], c.rcSign[1], c.rcSign[2],
    c.posP, c.posVelP, c.posVelI, c.posVelD, c.posMaxTiltDeg, (unsigned)c.gpsMinSats, c.gpsMaxHdop, c.rthSpeedMs,
    (unsigned)c.bbHz
  );
}

void applyConfigKeyVal(FcConfig &c, const char *k, const char *v) {
  if (!k || !v) return;
  const float fv = (float)atof(v);
  const int iv   = atoi(v);
  if      (strcmp(k, "ar_p") == 0)  c.angRollP = fv;
  else if (strcmp(k, "ap_p") == 0)  c.angPitchP = fv;
  else if (strcmp(k, "m_ang") == 0) c.maxAngleDeg = fv;
  else if (strcmp(k, "m_rt") == 0)  c.maxRateRpDps = fv;
  else if (strcmp(k, "rp_p") == 0)  c.rateRpP = fv;
  else if (strcmp(k, "rp_i") == 0)  c.rateRpI = fv;
  else if (strcmp(k, "rp_d") == 0)  c.rateRpD = fv;
  else if (strcmp(k, "rp_im") == 0) c.rateRpImax = fv;
  else if (strcmp(k, "ya_p") == 0)  c.yawAngleP = fv;
  else if (strcmp(k, "yr_p") == 0)  c.yawRateP = fv;
  else if (strcmp(k, "yr_i") == 0)  c.yawRateI = fv;
  else if (strcmp(k, "yr_d") == 0)  c.yawRateD = fv;
  else if (strcmp(k, "m_yrt") == 0) c.maxYawRateDps = fv;
  else if (strcmp(k, "y_hh") == 0)  c.yawHoldOn = fv;
  else if (strcmp(k, "g_lpf") == 0) c.gyroLpfHz = fv;
  else if (strcmp(k, "d_lpf") == 0) c.dLpfHz = fv;
  else if (strcmp(k, "c_tau") == 0) c.compTauSec = fv;
  else if (strcmp(k, "rc_db") == 0) c.rcDeadbandUs = fv;
  else if (strcmp(k, "y_db") == 0)  c.yawDeadbandUs = fv;
  else if (strcmp(k, "rc_ex") == 0) c.rcExpo = fv;
  else if (strcmp(k, "tpa_b") == 0) c.tpaBreakUs = fv;
  else if (strcmp(k, "tpa_r") == 0) c.tpaRate = fv;
  else if (strcmp(k, "m_dec") == 0) c.magDeclDeg = fv;
  else if (strcmp(k, "m_bld") == 0) c.magBlendRate = fv;
  else if (strcmp(k, "m_ori") == 0) c.magOrient = (uint8_t)iv;
  else if (strcmp(k, "rcMap") == 0) c.rcMap = (uint8_t)iv;
  else if (strcmp(k, "sbInv") == 0) c.sbusInvert = (iv != 0) ? 1 : 0;
  else if (strcmp(k, "is0") == 0)   c.imuSign[0] = fv;
  else if (strcmp(k, "is1") == 0)   c.imuSign[1] = fv;
  else if (strcmp(k, "is2") == 0)   c.imuSign[2] = fv;
  else if (strcmp(k, "rs0") == 0)   c.rcSign[0] = fv;
  else if (strcmp(k, "rs1") == 0)   c.rcSign[1] = fv;
  else if (strcmp(k, "rs2") == 0)   c.rcSign[2] = fv;
  else if (strcmp(k, "pos_p") == 0) c.posP = fv;
  else if (strcmp(k, "pv_p") == 0)  c.posVelP = fv;
  else if (strcmp(k, "pv_i") == 0)  c.posVelI = fv;
  else if (strcmp(k, "pv_d") == 0)  c.posVelD = fv;
  else if (strcmp(k, "pm_t") == 0)  c.posMaxTiltDeg = fv;
  else if (strcmp(k, "rth_sp") == 0) c.rthSpeedMs = fv;
  else if (strcmp(k, "gp_s") == 0)  c.gpsMinSats = (uint8_t)iv;
  else if (strcmp(k, "gp_h") == 0)  c.gpsMaxHdop = fv;
  else if (strcmp(k, "bb_hz") == 0) c.bbHz = (uint16_t)iv;
}

bool executeFcAction(const char *cmd, const char *arg1, const char *arg2, char *outMsg, size_t msgCap) {
  const uint32_t nowMs = millis();
  auto ret = [&](bool ok, const char *m) -> bool {
    if (outMsg && msgCap > 0) snprintf(outMsg, msgCap, "%s", m);
    return ok;
  };

  if (strcmp(cmd, "cal_gyro") == 0) {
    if (fcControlRequestGyroCal()) { g_gyroRunning = true; g_gyroPct = 0; g_oledDirty = true; return ret(true, "Dang can Gyro (giu yen)..."); }
    return ret(false, "Bi chan (ARMED hoac loi MPU)");
  }
  if (strcmp(cmd, "cal_level") == 0) {
    if (fcControlRequestLevelCal()) { g_levelRunning = true; g_levelPct = 0; g_oledDirty = true; return ret(true, "Dang can Mat phang (giu yen)..."); }
    return ret(false, "Bi chan (ARMED hoac loi MPU)");
  }
  if (strcmp(cmd, "cal_mag") == 0) {
    if (startMagCalSession()) { g_oledDirty = true; return ret(true, "Bat dau can La ban 30s (xoay 3 truc 360)"); }
    return ret(false, "Bi chan (ARMED hoac loi QMC5883P)");
  }
  if (strcmp(cmd, "cal_combo") == 0) {
    if (startComboCalSequence(nowMs)) { g_oledDirty = true; return ret(true, "Bat dau chuoi Combo (Gyro->La ban->Mat phang)"); }
    return ret(false, "Khong the khoi chay Combo");
  }
  if (strcmp(cmd, "cal_cancel") == 0) {
    cancelAllCalibrations(nowMs);
    return ret(true, "Da huy hieu chuan");
  }
  if (strcmp(cmd, "zero_yaw") == 0) {
    fcControlZeroYaw();
    return ret(true, "Da dat goc Yaw = 0");
  }
  if (strcmp(cmd, "zero_baro") == 0) {
    g_bmp.zeroRelativeAltitude();
    g_baroVelInit = false;
    return ret(true, "Da dat do cao Baro = 0m");
  }
  if (strcmp(cmd, "set_home") == 0) {
    if (fcControlSetHomeHere()) return ret(true, "Da dat vi tri hien tai lam HOME!");
    return ret(false, "Chua co GPS Fix hop le de dat HOME!");
  }
  if (strcmp(cmd, "clear_track") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Khong the xoa duong bay khi dang ARMED!");
    fcControlClearTrack();
    return ret(true, "Da xoa quy dao duong bay GPS trong RAM");
  }
  if (strcmp(cmd, "save_nvs") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Khong the luu NVS khi dang ARMED!");
    FcConfig c; fcControlGetConfig(c);
    const bool ok = fcStorageSave(c);
    return ret(ok, ok ? "Da luu vao Flash NVS!" : "Loi ghi Flash NVS!");
  }
  if (strcmp(cmd, "reset_nvs") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Bi chan khi dang ARMED!");
    FcConfig defCfg; setDefaultFcConfig(defCfg);
    fcControlSetConfig(defCfg);
    fcStorageClear();
    setOledToast("DA XOA NVS!", "Ve thong so mac dinh", 2400UL, nowMs);
    return ret(true, "Da xoa NVS & khoi phuc mac dinh");
  }
  if (strcmp(cmd, "motor_test") == 0) {
    const uint8_t mask = arg1 ? (uint8_t)atoi(arg1) : 0;
    const uint16_t us  = arg2 ? (uint16_t)atoi(arg2) : ESC_MIN_US;
    if (fcControlRequestMotorTest(mask, us)) return ret(true, "Dang chay test motor (tu ngat sau 3s)");
    return ret(false, "Bi chan (chi test khi DISARMED & khong Calib)");
  }
  if (strcmp(cmd, "stop_motors") == 0) {
    fcStorageSetBootEscCal(false);
    g_bootEscArmed = false;
    fcControlStopAllMotors();
    return ret(true, "Da dung tat ca motor & huy ESC Calib");
  }
  if (strcmp(cmd, "esc_cal") == 0) {
    const uint8_t step = arg1 ? (uint8_t)atoi(arg1) : 0;
    if (!fcControlRequestEscCal(step)) {
      return ret(false, "Bi chan (chi calib ESC khi DISARMED & khong calib IMU)");
    }
    g_oledDirty = true;
    if (step == 3) return ret(true, "Auto ESC Cal: Phat MAX 2000us (8s) -> Cam pin ngay!");
    if (step == 1) return ret(true, "Dang phat MAX 2000us -> Cam pin cho ESC keu beep");
    if (step == 2) return ret(true, "Da ha MIN 1000us -> Cho ESC xac nhan beep");
    return ret(true, "Da thoat che do ESC Calib (1000us)");
  }
  if (strcmp(cmd, "esc_cal_boot") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Bi chan khi dang ARMED!");
    const bool en = (arg1 && atoi(arg1) != 0);
    fcStorageSetBootEscCal(en);
    g_bootEscArmed = en;
    return ret(true, en ? "Da hen Boot ESC Cal (1 lan khi cam pin)!" : "Da huy hen Boot ESC Cal");
  }
  if (strcmp(cmd, "log_del") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Khong the xoa log khi dang ARMED!");
    const uint32_t id = arg1 ? (uint32_t)strtoul(arg1, nullptr, 10) : 0;
    const bool ok = (id > 0) && fcControlBlackbox().deleteFileById(id);
    return ret(ok, ok ? "Da xoa file log Blackbox" : "Khong tim thay ID log");
  }
  if (strcmp(cmd, "log_clear") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    if (t.armed) return ret(false, "Khong the xoa log khi dang ARMED!");
    fcControlBlackbox().clearAllFiles();
    return ret(true, "Da xoa toan bo log Blackbox");
  }
  if (strcmp(cmd, "nav_led") == 0) {
    FcTelemetry t; fcControlGetTelemetry(t);
    const int m = arg1 ? atoi(arg1) : 0;
    if (t.armed && (m == NAV_LED_ON || m == NAV_LED_TEST_STROBE)) {
      return ret(false, "Chi test den sang/strobe khi DISARMED!");
    }
    if (m == NAV_LED_ON)          { g_navLedMode = NAV_LED_ON;          return ret(true, "Den ngoai: BAT CA 3 KENH (Test)"); }
    if (m == NAV_LED_OFF)         { g_navLedMode = NAV_LED_OFF;         return ret(true, "Den ngoai: TAT (Van nhay khi Failsafe)"); }
    if (m == NAV_LED_TEST_STROBE) { g_navLedMode = NAV_LED_TEST_STROBE; return ret(true, "Den ngoai: TEST STROBE"); }
    g_navLedMode = NAV_LED_AUTO;
    return ret(true, "Den ngoai: Che do AUTO theo trang thai bay");
  }
  return ret(false, "Lenh khong hop le");
}

void sendUartJsonCfg() {
  char buf[820];
  const int n = formatConfigJson(buf, sizeof(buf), true);
  if (n > 0 && n < (int)sizeof(buf)) MON_SERIAL.println(buf);
}

void sendUartJsonLogs() {
  MON_SERIAL.print("{\"type\":\"logs\",\"data\":");
  MON_SERIAL.print(fcControlBlackbox().buildLogsJson());
  MON_SERIAL.println("}");
}

void sendUartJsonStatus(bool ok, const char *msg) {
  char buf[160];
  snprintf(buf, sizeof(buf), "{\"type\":\"status\",\"ok\":%d,\"msg\":\"%s\"}",
           ok ? 1 : 0, msg ? msg : "");
  MON_SERIAL.println(buf);
}

// ----------------------------------------------------------------------------
// Serial CLI (UART0 @ 115200 baud)
// ----------------------------------------------------------------------------
void printHelp() {
  MON_SERIAL.println(F("\n=== QuadX_FC Serial CLI (115200 baud) ==="));
  MON_SERIAL.println(F("  status / cfg          : Xem trang thai & PID/TPA/Calib"));
  MON_SERIAL.println(F("  t 1 / t 0             : Bat/Tat telemetry dang text (5Hz)"));
  MON_SERIAL.println(F("  j 1 / j 0             : Bat/Tat telemetry JSON qua UART (20Hz)"));
  MON_SERIAL.println(F("  logs                  : Xem danh sach file Blackbox da luu"));
  MON_SERIAL.println(F("  logcsv [id|ram]       : In file CSV Blackbox ra UART"));
  MON_SERIAL.println(F("  logb64 [id|ram]       : Xuat nhi phan Base64+CRC32 cho PC"));
  MON_SERIAL.println(F("  logdel <id> / logclr  : Xoa 1 file log / Xoa tat ca log"));
  MON_SERIAL.println(F("  bbhz <10|20|25|50|100|200|400> : Tan so ghi Blackbox (Hz)"));
  MON_SERIAL.println(F("  cal gyro|level|mag|all|cancel"));
  MON_SERIAL.println(F("  esccal <0|1|2|3|boot 0|1> : Calib ESC (1=2000, 2=1000, 3=auto)"));
  MON_SERIAL.println(F("  zero yaw / zero baro  : Dat goc Yaw / do cao tuong doi = 0"));
  MON_SERIAL.println(F("  pid ang <rP> <pP> <maxDeg> <maxDps>"));
  MON_SERIAL.println(F("  pid rp <P> <I> <D> <Imax>"));
  MON_SERIAL.println(F("  pid yaw <angP> <rP> <rI> <rD> <maxDps> <hold01>"));
  MON_SERIAL.println(F("  pid pos <posP> <velP> <velI> <velD> <maxTilt> <minSats> <maxHdop>"));
  MON_SERIAL.println(F("  deadband <rpUs> <yawUs> : Chinh Deadband R/P & Yaw (0..100 us)"));
  MON_SERIAL.println(F("  tpa <breakUs> <rate>  : Chinh TPA (vd: tpa 1350 0.40)"));
  MON_SERIAL.println(F("  mag orient <0..11> | rc invert <0|1> | rc map <0..3>"));
  MON_SERIAL.println(F("  led <auto|on|off|strobe> : Che do / test den ngoai (GPIO10/11/14)"));
  MON_SERIAL.println(F("  i2c scan              : Quet bus I2C0 & I2C1"));
  MON_SERIAL.println(F("  save / reset          : Luu Flash NVS / Xoa NVS mac dinh"));
}

void printStatusAndCfg() {
  FcTelemetry t;
  FcConfig c;
  fcControlGetTelemetry(t);
  fcControlGetConfig(c);

  MON_SERIAL.printf("\n[STATUS] Loop=%.1fHz Ovr=%lu | Arm=%d Blk=0x%02X | BB=%uHz (%u files)\n",
                    t.loopHz, (unsigned long)t.loopOverrunCount, t.armed ? 1 : 0, t.armBlockMask,
                    (unsigned)c.bbHz, (unsigned)fcControlBlackbox().fileCount());
  MON_SERIAL.printf("  Sensors: MPU=%d MAG=%d BARO=%d GPS=%d(fix=%d,sat=%u) RX=%d\n",
                    t.mpuOk, t.magOk, t.baroOk, t.gpsOk, t.gpsFix, (unsigned)t.gpsSats, t.rxOk);
  MON_SERIAL.printf("  Att    : R=%+.2f P=%+.2f Y=%+.1f | MagHdg=%.1f | Alt=%.2fm\n",
                    t.rollDeg, t.pitchDeg, t.yawDeg, t.magHeadingDeg, t.baroAltM);
  MON_SERIAL.printf("  NVS Cal: Gyro=%s [%.3f, %.3f, %.3f] | Level=%s [%.2f, %.2f]\n",
                    c.gyroCalValid ? "SAVED" : "NONE", c.gyroBias[0], c.gyroBias[1], c.gyroBias[2],
                    c.levelCalValid ? "SAVED" : "NONE", c.levelRollDeg, c.levelPitchDeg);
  MON_SERIAL.printf("           Mag=%s Off=[%.1f, %.1f, %.1f] Sc=[%.3f, %.3f, %.3f] Ori=%u\n",
                    c.magCalValid ? "SAVED" : "NONE",
                    c.magOffset[0], c.magOffset[1], c.magOffset[2],
                    c.magScale[0], c.magScale[1], c.magScale[2], (unsigned)c.magOrient);
  MON_SERIAL.printf("  PID Ang: RollP=%.2f PitchP=%.2f MaxAng=%.1f MaxRate=%.0f\n",
                    c.angRollP, c.angPitchP, c.maxAngleDeg, c.maxRateRpDps);
  MON_SERIAL.printf("  PID R/P: P=%.3f I=%.3f D=%.4f Imax=%.1f\n",
                    c.rateRpP, c.rateRpI, c.rateRpD, c.rateRpImax);
  MON_SERIAL.printf("  PID Yaw: AngP=%.2f P=%.3f I=%.3f D=%.4f Max=%.0f Hold=%.0f\n",
                    c.yawAngleP, c.yawRateP, c.yawRateI, c.yawRateD, c.maxYawRateDps, c.yawHoldOn);
  MON_SERIAL.printf("  GPS Pos: posP=%.2f velPID=[%.2f, %.2f, %.2f] MaxTilt=%.1f RthSpd=%.1f Sats>=%u HDOP<=%.1f\n",
                    c.posP, c.posVelP, c.posVelI, c.posVelD, c.posMaxTiltDeg, c.rthSpeedMs, (unsigned)c.gpsMinSats, c.gpsMaxHdop);
  MON_SERIAL.printf("  TPA    : Break=%.0f us | Rate=%.2f | RC Map=%u SbusInv=%u\n",
                    c.tpaBreakUs, c.tpaRate, (unsigned)c.rcMap, (unsigned)c.sbusInvert);
}

void handleSerialCommand(const char *raw) {
  char buf[512];
  strncpy(buf, raw, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  char *s = buf;
  while (*s == ' ' || *s == '\t') ++s;
  size_t len = strlen(s);
  while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\r' || s[len - 1] == '\n' || s[len - 1] == '\t')) {
    s[--len] = '\0';
  }
  if (len == 0) return;

  // Lenh giao thuc JSON cho Web Serial / Tool PC
  if (strcmp(s, "j 1") == 0 || strcmp(s, "UART_JSON 1") == 0) {
    g_uartJsonOn = true;
    g_serialStreamOn = false;
    sendUartJsonCfg();
    sendUartJsonLogs();
    sendUartJsonStatus(true, "Da bat stream JSON qua UART");
    return;
  }
  if (strcmp(s, "j 0") == 0 || strcmp(s, "UART_JSON 0") == 0) {
    g_uartJsonOn = false;
    sendUartJsonStatus(true, "Da tat stream JSON UART");
    return;
  }
  if (strcmp(s, "GET_CFG") == 0) {
    sendUartJsonCfg();
    return;
  }
  if (strcmp(s, "GET_LOGS") == 0) {
    sendUartJsonLogs();
    return;
  }
  if (strncmp(s, "SET_CFG ", 8) == 0) {
    char *body = s + 8;
    bool saveNvs = false;
    FcConfig cfg; fcControlGetConfig(cfg);
    const uint8_t prevInv = cfg.sbusInvert;

    char *tok = strtok(body, "&");
    while (tok != nullptr) {
      char *eq = strchr(tok, '=');
      if (eq != nullptr) {
        *eq = '\0';
        const char *k = tok;
        const char *v = eq + 1;
        if (strcmp(k, "save") == 0) saveNvs = (atoi(v) != 0);
        else applyConfigKeyVal(cfg, k, v);
      }
      tok = strtok(nullptr, "&");
    }

    FcTelemetry t; fcControlGetTelemetry(t);
    if (saveNvs && t.armed) {
      sendUartJsonStatus(false, "Khong the ghi NVS khi dang ARMED!");
      return;
    }
    sanitizeFcConfig(cfg);
    fcControlSetConfig(cfg);
    if (cfg.sbusInvert != prevInv) fcControlUpdateSbusInvert(cfg.sbusInvert);
    if (saveNvs) {
      const bool ok = fcStorageSave(cfg);
      sendUartJsonCfg();
      sendUartJsonStatus(ok, ok ? "Da luu cau hinh vao Flash NVS!" : "Loi ghi Flash NVS!");
    } else {
      sendUartJsonStatus(true, "Da ap dung cau hinh vao RAM.");
    }
    return;
  }
  if (strcmp(s, "I2C_SCAN") == 0) {
    uint8_t a0[16] = {0}, a1[16] = {0};
    uint8_t c0 = 0, c1 = 0;
    if (fcI2c0Lock(20)) {
      for (uint8_t addr = 0x03; addr <= 0x77 && c0 < 16; ++addr) if (i2cProbeAddress(Wire, addr)) a0[c0++] = addr;
      fcI2c0Unlock();
    }
    for (uint8_t addr = 0x03; addr <= 0x77 && c1 < 16; ++addr) if (i2cProbeAddress(Wire1, addr)) a1[c1++] = addr;
    char jbuf[280];
    int pos = snprintf(jbuf, sizeof(jbuf), "{\"type\":\"i2c\",\"i2c0\":[");
    for (uint8_t i = 0; i < c0 && pos < (int)sizeof(jbuf) - 24; ++i) pos += snprintf(jbuf + pos, sizeof(jbuf) - pos, "%s\"0x%02X\"", (i > 0) ? "," : "", a0[i]);
    pos += snprintf(jbuf + pos, sizeof(jbuf) - pos, "],\"i2c1\":[");
    for (uint8_t i = 0; i < c1 && pos < (int)sizeof(jbuf) - 10; ++i) pos += snprintf(jbuf + pos, sizeof(jbuf) - pos, "%s\"0x%02X\"", (i > 0) ? "," : "", a1[i]);
    snprintf(jbuf + pos, sizeof(jbuf) - pos, "]}");
    MON_SERIAL.println(jbuf);
    return;
  }
  if (strncmp(s, "CMD ", 4) == 0) {
    char *p1 = s + 4;
    char *sp1 = strchr(p1, ' ');
    char *a1 = nullptr;
    char *a2 = nullptr;
    if (sp1) {
      *sp1 = '\0';
      a1 = sp1 + 1;
      char *sp2 = strchr(a1, ' ');
      if (sp2) { *sp2 = '\0'; a2 = sp2 + 1; }
    }
    char msg[100];
    const bool ok = executeFcAction(p1, a1, a2, msg, sizeof(msg));
    sendUartJsonStatus(ok, msg);
    if (strcmp(p1, "reset_nvs") == 0 || strcmp(p1, "save_nvs") == 0) sendUartJsonCfg();
    if (strcmp(p1, "log_del") == 0 || strcmp(p1, "log_clear") == 0) sendUartJsonLogs();
    return;
  }

  // Lenh Blackbox qua UART (tam tat stream telemetry khi dump file)
  if (strcmp(s, "logs") == 0) {
    fcControlBlackbox().printSerialList(MON_SERIAL);
    return;
  }
  if (strncmp(s, "logcsv", 6) == 0 && (s[6] == '\0' || s[6] == ' ')) {
    const char *arg = (s[6] == ' ') ? (s + 7) : "";
    const bool prevJ = g_uartJsonOn, prevT = g_serialStreamOn;
    g_uartJsonOn = g_serialStreamOn = false;
    fcControlBlackbox().dumpSerialCsv(MON_SERIAL, String(arg));
    g_uartJsonOn = prevJ; g_serialStreamOn = prevT;
    return;
  }
  if (strncmp(s, "logb64", 6) == 0 && (s[6] == '\0' || s[6] == ' ')) {
    const char *arg = (s[6] == ' ') ? (s + 7) : "";
    const bool prevJ = g_uartJsonOn, prevT = g_serialStreamOn;
    g_uartJsonOn = g_serialStreamOn = false;
    fcControlBlackbox().dumpSerialB64(MON_SERIAL, String(arg));
    g_uartJsonOn = prevJ; g_serialStreamOn = prevT;
    return;
  }
  if (strncmp(s, "logdel ", 7) == 0) {
    char msg[100];
    executeFcAction("log_del", s + 7, nullptr, msg, sizeof(msg));
    MON_SERIAL.println(msg);
    return;
  }
  if (strcmp(s, "logclr") == 0) {
    char msg[100];
    executeFcAction("log_clear", nullptr, nullptr, msg, sizeof(msg));
    MON_SERIAL.println(msg);
    return;
  }
  if (strncmp(s, "bbhz ", 5) == 0) {
    FcConfig cfg; fcControlGetConfig(cfg);
    cfg.bbHz = (uint16_t)atoi(s + 5);
    sanitizeFcConfig(cfg);
    fcControlSetConfig(cfg);
    MON_SERIAL.printf("[CLI] Blackbox sample rate = %u Hz (go 'save' de luu NVS).\n", (unsigned)cfg.bbHz);
    return;
  }

  // Lenh CLI dang text than thien cho Serial Monitor
  if (strcmp(s, "help") == 0 || strcmp(s, "?") == 0) {
    printHelp();
  } else if (strcmp(s, "status") == 0 || strcmp(s, "cfg") == 0) {
    printStatusAndCfg();
  } else if (strcmp(s, "t 1") == 0) {
    g_serialStreamOn = true;
    g_uartJsonOn = false;
    MON_SERIAL.println("[CLI] Telemetry stream ON (5Hz).");
  } else if (strcmp(s, "t 0") == 0) {
    g_serialStreamOn = false;
    MON_SERIAL.println("[CLI] Telemetry stream OFF.");
  } else if (strcmp(s, "cal gyro") == 0) {
    char msg[96]; executeFcAction("cal_gyro", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "cal level") == 0) {
    char msg[96]; executeFcAction("cal_level", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "cal mag") == 0) {
    char msg[96]; executeFcAction("cal_mag", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "cal all") == 0) {
    char msg[96]; executeFcAction("cal_combo", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "cal cancel") == 0) {
    char msg[96]; executeFcAction("cal_cancel", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strncmp(s, "esccal boot ", 12) == 0) {
    char msg[110]; executeFcAction("esc_cal_boot", s + 12, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strncmp(s, "esccal ", 7) == 0) {
    char msg[110]; executeFcAction("esc_cal", s + 7, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "zero yaw") == 0) {
    fcControlZeroYaw();
    MON_SERIAL.println("[CLI] Yaw zeroed.");
  } else if (strcmp(s, "zero baro") == 0) {
    g_bmp.zeroRelativeAltitude();
    g_baroVelInit = false;
    MON_SERIAL.println("[CLI] Baro relative altitude zeroed.");
  } else if (strncmp(s, "pid ang ", 8) == 0) {
    float a, b, c1, d1;
    if (sscanf(s + 8, "%f %f %f %f", &a, &b, &c1, &d1) == 4) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.angRollP = a; cfg.angPitchP = b; cfg.maxAngleDeg = c1; cfg.maxRateRpDps = d1;
      fcControlSetConfig(cfg);
      MON_SERIAL.println("[CLI] Angle PID updated in RAM (go 'save' de luu NVS).");
    }
  } else if (strncmp(s, "pid rp ", 7) == 0) {
    float p, i, d, im;
    if (sscanf(s + 7, "%f %f %f %f", &p, &i, &d, &im) == 4) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.rateRpP = p; cfg.rateRpI = i; cfg.rateRpD = d; cfg.rateRpImax = im;
      fcControlSetConfig(cfg);
      MON_SERIAL.println("[CLI] Rate R/P PID updated in RAM (go 'save' de luu NVS).");
    }
  } else if (strncmp(s, "pid yaw ", 8) == 0) {
    float ap, rp, ri, rd, mx, hh;
    if (sscanf(s + 8, "%f %f %f %f %f %f", &ap, &rp, &ri, &rd, &mx, &hh) == 6) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.yawAngleP = ap; cfg.yawRateP = rp; cfg.yawRateI = ri;
      cfg.yawRateD = rd; cfg.maxYawRateDps = mx; cfg.yawHoldOn = hh;
      fcControlSetConfig(cfg);
      MON_SERIAL.println("[CLI] Yaw PID updated in RAM (go 'save' de luu NVS).");
    }
  } else if (strncmp(s, "pid pos ", 8) == 0) {
    float pp, vp, vi, vd, mt, mh;
    int ms;
    if (sscanf(s + 8, "%f %f %f %f %f %d %f", &pp, &vp, &vi, &vd, &mt, &ms, &mh) == 7) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.posP = pp; cfg.posVelP = vp; cfg.posVelI = vi; cfg.posVelD = vd;
      cfg.posMaxTiltDeg = mt; cfg.gpsMinSats = (uint8_t)constrain(ms, 4, 12); cfg.gpsMaxHdop = mh;
      fcControlSetConfig(cfg);
      MON_SERIAL.println("[CLI] GPS PosHold config updated in RAM (go 'save' de luu NVS).");
    }
  } else if (strncmp(s, "deadband ", 9) == 0) {
    float rpDb, yDb;
    if (sscanf(s + 9, "%f %f", &rpDb, &yDb) == 2) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.rcDeadbandUs = rpDb; cfg.yawDeadbandUs = yDb;
      fcControlSetConfig(cfg);
      MON_SERIAL.printf("[CLI] Deadband updated in RAM: R/P=%.0fus Yaw=%.0fus (go 'save' de luu NVS).\n",
                        cfg.rcDeadbandUs, cfg.yawDeadbandUs);
    }
  } else if (strncmp(s, "tpa ", 4) == 0) {
    float brk, rt;
    if (sscanf(s + 4, "%f %f", &brk, &rt) == 2) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.tpaBreakUs = brk; cfg.tpaRate = rt;
      fcControlSetConfig(cfg);
      MON_SERIAL.println("[CLI] TPA updated in RAM (go 'save' de luu NVS).");
    }
  } else if (strncmp(s, "mag orient ", 11) == 0) {
    int ori = 0;
    if (sscanf(s + 11, "%d", &ori) == 1) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.magOrient = (uint8_t)constrain(ori, 0, 11);
      fcControlSetConfig(cfg);
      MON_SERIAL.printf("[CLI] Mag orient = %u (go 'save' de luu NVS).\n", (unsigned)cfg.magOrient);
    }
  } else if (strncmp(s, "rc invert ", 10) == 0) {
    int inv = 1;
    if (sscanf(s + 10, "%d", &inv) == 1) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.sbusInvert = (inv != 0) ? 1 : 0;
      fcControlSetConfig(cfg);
      fcControlUpdateSbusInvert(cfg.sbusInvert);
      MON_SERIAL.printf("[CLI] SBUS invert = %u (go 'save' de luu NVS).\n", (unsigned)cfg.sbusInvert);
    }
  } else if (strncmp(s, "rc map ", 7) == 0) {
    int mp = 0;
    if (sscanf(s + 7, "%d", &mp) == 1) {
      FcConfig cfg; fcControlGetConfig(cfg);
      cfg.rcMap = (uint8_t)constrain(mp, 0, 3);
      fcControlSetConfig(cfg);
      MON_SERIAL.printf("[CLI] RC map = %u (go 'save' de luu NVS).\n", (unsigned)cfg.rcMap);
    }
  } else if (strncmp(s, "led ", 4) == 0) {
    const char *a = s + 4;
    const char *mArg = "0";
    if (strcmp(a, "on") == 0 || strcmp(a, "1") == 0) mArg = "1";
    else if (strcmp(a, "off") == 0 || strcmp(a, "2") == 0) mArg = "2";
    else if (strcmp(a, "strobe") == 0 || strcmp(a, "3") == 0) mArg = "3";
    char msg[96]; executeFcAction("nav_led", mArg, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else if (strcmp(s, "i2c scan") == 0) {
    if (fcI2c0Lock(20)) {
      i2cScanBus(Wire, MON_SERIAL, "I2C0", I2C0_SDA_PIN, I2C0_SCL_PIN);
      fcI2c0Unlock();
    }
    i2cScanBus(Wire1, MON_SERIAL, "I2C1 (OLED)", OLED_SDA_PIN, OLED_SCL_PIN);
  } else if (strcmp(s, "save") == 0) {
    FcConfig cfg; fcControlGetConfig(cfg);
    MON_SERIAL.println(fcStorageSave(cfg) ? "[NVS] Saved OK!" : "[NVS] Save FAILED!");
  } else if (strcmp(s, "reset") == 0) {
    char msg[96]; executeFcAction("reset_nvs", nullptr, nullptr, msg, sizeof(msg)); MON_SERIAL.println(msg);
  } else {
    MON_SERIAL.printf("[CLI] Lenh khong hop le: '%s' (go 'help').\n", s);
  }
}

void pollSerialCli() {
  static char line[512];
  static size_t lineLen = 0;
  while (MON_SERIAL.available() > 0) {
    const char c = (char)MON_SERIAL.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = '\0';
      handleSerialCommand(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

// ----------------------------------------------------------------------------
// Web Server HTTP REST API (Core 0)
// ----------------------------------------------------------------------------
void sendJsonReply(int code, bool ok, const char *msg) {
  char buf[160];
  snprintf(buf, sizeof(buf), "{\"ok\":%d,\"msg\":\"%s\"}", ok ? 1 : 0, msg ? msg : "");
  g_httpServer.send(code, "application/json", buf);
}

void handleApiTelemetry() {
  static char buf[1280];
  const int n = formatTelemetryJson(buf, sizeof(buf), false);
  if (n > 0 && n < (int)sizeof(buf)) g_httpServer.send(200, "application/json", buf);
  else g_httpServer.send(500, "application/json", "{\"ok\":0}");
}

void handleApiGetConfig() {
  static char buf[820];
  const int n = formatConfigJson(buf, sizeof(buf), false);
  if (n > 0 && n < (int)sizeof(buf)) g_httpServer.send(200, "application/json", buf);
  else g_httpServer.send(500, "application/json", "{\"ok\":0}");
}

void handleApiSetConfig() {
  const bool saveNvs = g_httpServer.hasArg("save") && (g_httpServer.arg("save").toInt() != 0);
  FcTelemetry t;
  fcControlGetTelemetry(t);
  if (saveNvs && t.armed) {
    sendJsonReply(200, false, "Khong the ghi NVS khi dang ARMED!");
    return;
  }

  FcConfig c;
  fcControlGetConfig(c);
  const uint8_t prevInv = c.sbusInvert;

  for (int i = 0; i < g_httpServer.args(); ++i) {
    const String k = g_httpServer.argName(i);
    if (k == "save" || k == "plain") continue;
    applyConfigKeyVal(c, k.c_str(), g_httpServer.arg(i).c_str());
  }

  sanitizeFcConfig(c);
  fcControlSetConfig(c);
  if (c.sbusInvert != prevInv) fcControlUpdateSbusInvert(c.sbusInvert);

  if (saveNvs) {
    const bool ok = fcStorageSave(c);
    sendJsonReply(200, ok, ok ? "Da luu cau hinh vao Flash NVS!" : "Loi ghi Flash NVS!");
  } else {
    sendJsonReply(200, true, "Da ap dung vao RAM.");
  }
}

void handleApiCmd() {
  if (!g_httpServer.hasArg("cmd")) {
    sendJsonReply(400, false, "Thieu lenh");
    return;
  }
  const String cmd = g_httpServer.arg("cmd");
  const String arg1 = g_httpServer.hasArg("mask") ? g_httpServer.arg("mask")
                     : (g_httpServer.hasArg("step") ? g_httpServer.arg("step")
                     : (g_httpServer.hasArg("en") ? g_httpServer.arg("en")
                     : (g_httpServer.hasArg("id") ? g_httpServer.arg("id") : "")));
  const String arg2 = g_httpServer.hasArg("us") ? g_httpServer.arg("us") : "";

  char msg[110];
  const bool ok = executeFcAction(cmd.c_str(),
                                  arg1.length() ? arg1.c_str() : nullptr,
                                  arg2.length() ? arg2.c_str() : nullptr,
                                  msg, sizeof(msg));
  sendJsonReply(200, ok, msg);
}

void handleApiI2cScan() {
  uint8_t a0[16] = {0}, a1[16] = {0};
  uint8_t c0 = 0, c1 = 0;
  if (fcI2c0Lock(20)) {
    for (uint8_t addr = 0x03; addr <= 0x77 && c0 < 16; ++addr) if (i2cProbeAddress(Wire, addr)) a0[c0++] = addr;
    fcI2c0Unlock();
  }
  for (uint8_t addr = 0x03; addr <= 0x77 && c1 < 16; ++addr) if (i2cProbeAddress(Wire1, addr)) a1[c1++] = addr;

  char buf[260];
  int pos = snprintf(buf, sizeof(buf), "{\"i2c0\":[");
  for (uint8_t i = 0; i < c0 && pos < (int)sizeof(buf) - 24; ++i) pos += snprintf(buf + pos, sizeof(buf) - pos, "%s\"0x%02X\"", (i > 0) ? "," : "", a0[i]);
  pos += snprintf(buf + pos, sizeof(buf) - pos, "],\"i2c1\":[");
  for (uint8_t i = 0; i < c1 && pos < (int)sizeof(buf) - 10; ++i) pos += snprintf(buf + pos, sizeof(buf) - pos, "%s\"0x%02X\"", (i > 0) ? "," : "", a1[i]);
  snprintf(buf + pos, sizeof(buf) - pos, "]}");
  g_httpServer.send(200, "application/json", buf);
}

void handleApiLogs() {
  g_httpServer.send(200, "application/json", fcControlBlackbox().buildLogsJson());
}

void handleApiLogCsv() {
  const String idArg = g_httpServer.hasArg("id") ? g_httpServer.arg("id") : "";
  fcControlBlackbox().streamCsvHttp(g_httpServer, idArg);
}

void handleApiTrack() {
  const uint32_t sinceSeq = g_httpServer.hasArg("since") ? (uint32_t)strtoul(g_httpServer.arg("since").c_str(), nullptr, 10) : 0UL;
  static constexpr size_t CHUNK_MAX = 96;
  static GpsTrackPoint pts[CHUNK_MAX];
  uint32_t headSeq = 0, oldestSeq = 0;
  bool homeValid = false, rthArrived = false;
  double homeLat = 0.0, homeLon = 0.0;
  const size_t n = fcControlCopyTrackSince(sinceSeq, pts, CHUNK_MAX, headSeq, oldestSeq,
                                           homeValid, homeLat, homeLon, rthArrived);

  String out;
  out.reserve(n * 54 + 128);
  char hdr[160];
  snprintf(hdr, sizeof(hdr),
           "{\"h\":[%d,%.7f,%.7f,%d],\"seq\":%lu,\"minSeq\":%lu,\"pts\":[",
           homeValid ? 1 : 0, homeLat, homeLon, rthArrived ? 1 : 0,
           (unsigned long)headSeq, (unsigned long)oldestSeq);
  out += hdr;
  for (size_t i = 0; i < n; ++i) {
    const GpsTrackPoint &p = pts[i];
    char item[72];
    snprintf(item, sizeof(item),
             "%s[%lu,%lu,%.7f,%.7f,%.1f,%.1f,%d,%u]",
             (i > 0) ? "," : "",
             (unsigned long)p.seq, (unsigned long)p.ms,
             (double)p.lat1e7 * 1e-7, (double)p.lon1e7 * 1e-7,
             (double)p.altDm * 0.1, (double)p.spdDkmh * 0.1,
             (int)p.hdgDeg, (unsigned)p.mode);
    out += item;
  }
  out += "]}";
  g_httpServer.send(200, "application/json", out);
}

void registerWebRoutes() {
  g_httpServer.enableCORS(true);
  g_httpServer.on("/", HTTP_GET, []() {
    g_httpServer.send(
      200,
      "text/html; charset=utf-8",
      "<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<body style='font-family:sans-serif;background:#111418;color:#e6edf3;padding:20px'>"
      "<h2>QuadX FC ESP32-S3 — Wi-Fi API San Sang</h2>"
      "<p>HTML giao dien da duoc tach ra ngoai ESP32.</p>"
      "<p>Hay mo file <b>quadx_mobile.html</b> tren dien thoai (hoac <b>web_monitor/index.html</b> tren PC) va ket noi toi <b>http://192.168.4.1</b>.</p>"
      "</body>");
  });
  g_httpServer.on("/api/t", HTTP_GET, handleApiTelemetry);
  g_httpServer.on("/api/cfg", HTTP_GET, handleApiGetConfig);
  g_httpServer.on("/api/cfg", HTTP_POST, handleApiSetConfig);
  g_httpServer.on("/api/cmd", HTTP_POST, handleApiCmd);
  g_httpServer.on("/api/i2c", HTTP_GET, handleApiI2cScan);
  g_httpServer.on("/api/logs", HTTP_GET, handleApiLogs);
  g_httpServer.on("/api/log.csv", HTTP_GET, handleApiLogCsv);
  g_httpServer.on("/api/track", HTTP_GET, handleApiTrack);
}

void systemTask(void *param) {
  (void)param;
  uint32_t lastMagMs    = 0;
  uint32_t lastBaroMs   = 0;
  uint32_t lastFastMs   = 0;
  uint32_t lastLedMs    = 0;
  uint32_t lastOledMs   = 0;
  uint32_t lastStreamMs = 0;
  uint32_t lastJsonMs   = 0;

  for (;;) {
    g_httpServer.handleClient();
    const uint32_t nowMs = millis();
    pollSerialCli();
    updateGpsSensor(nowMs);

    if ((nowMs - lastMagMs) >= 20UL) {    // 50 Hz QMC5883P
      lastMagMs = nowMs;
      updateMagSensor(nowMs);
    }
    if ((nowMs - lastBaroMs) >= 25UL) {   // 40 Hz BMP280
      lastBaroMs = nowMs;
      updateBaroSensor(nowMs);
    }
    if ((nowMs - lastFastMs) >= 25UL) {   // 40 Hz Calib + Blackbox auto-save + LED + Buttons
      lastFastMs = nowMs;
      pollCalibrationProgress(nowMs);

      FcTelemetry tNow;
      fcControlGetTelemetry(tNow);
      BlackboxLogger &bb = fcControlBlackbox();
      if (!tNow.armed && bb.isSavingPending()) {
        if (bb.savePendingToFs()) {
          char ev[60];
          snprintf(ev, sizeof(ev), "Blackbox da luu chuyen #%lu!", (unsigned long)bb.lastSavedId());
          setWebEvent(ev);
          char sub[24];
          snprintf(sub, sizeof(sub), "Chuyen #%lu -> Flash", (unsigned long)bb.lastSavedId());
          setOledToast("BLACKBOX DA LUU!", sub, 2400UL, nowMs);
          MON_SERIAL.printf("[BLACKBOX] Da luu log #%lu vao Flash sau khi DISARM.\n",
                            (unsigned long)bb.lastSavedId());
          if (g_uartJsonOn) sendUartJsonLogs();
        } else {
          setWebEvent("Loi luu Blackbox vao Flash!");
        }
      }

      const uint8_t eEv = fcControlPollEscCalEvent();
      if (eEv == 1) {
        setWebEvent("Auto ESC Cal: Da ha MIN 1000us (3.5s)!");
        MON_SERIAL.println("[ESC CAL] Auto: Da ha MIN 1000us...");
      } else if (eEv == 2) {
        setWebEvent("Auto ESC Cal HOAN TAT! (Ve 1000us)");
        MON_SERIAL.println("[ESC CAL] Auto HOAN TAT!");
      }

      updateRgbLed(nowMs);
      pollOledButtons(nowMs);
    }
    if ((nowMs - lastLedMs) >= 10UL) {    // 100 Hz Cap nhat xung den chinh xac
      lastLedMs = nowMs;
      updateNavLights(nowMs);
    }
    if (g_oledDirty || (nowMs - lastOledMs) >= 120UL) { // ~8 Hz OLED refresh
      lastOledMs = nowMs;
      g_oledDirty = false;
      updateOledUi(nowMs);
    }
    if (g_uartJsonOn && (nowMs - lastJsonMs) >= 50UL) { // 20 Hz UART JSON cho Web Serial
      lastJsonMs = nowMs;
      static char jbuf[1280];
      const int n = formatTelemetryJson(jbuf, sizeof(jbuf), true);
      if (n > 0 && n < (int)sizeof(jbuf)) MON_SERIAL.println(jbuf);
    } else if (g_serialStreamOn && (nowMs - lastStreamMs) >= 200UL) { // 5 Hz text monitor
      lastStreamMs = nowMs;
      FcTelemetry t; fcControlGetTelemetry(t);
      MON_SERIAL.printf("R:%+6.2f P:%+6.2f Y:%+6.1f | Mag:%05.1f | TPA:%.2f | RC[%u,%u,%u,%u,%u,%u] | ESC[%u,%u,%u,%u]\n",
                        t.rollDeg, t.pitchDeg, t.yawDeg, t.magHeadingDeg, t.tpaScale,
                        t.rcUs[0], t.rcUs[1], t.rcUs[2], t.rcUs[3], t.rcUs[4], t.rcUs[5],
                        t.escUs[0], t.escUs[1], t.escUs[2], t.escUs[3]);
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}  // namespace

void fcSystemInitEarlyOled(Stream &logOut) {
  initNavLights();
  pinMode(BTN_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_DOWN_PIN, INPUT_PULLUP);
  pinMode(BTN_OK_PIN, INPUT_PULLUP);

  Wire1.begin(OLED_SDA_PIN, OLED_SCL_PIN, OLED_I2C_FREQ_HZ);
  Wire1.setTimeOut(15);
  if (g_oled.begin(Wire1, logOut, OLED_I2C_ADDR, OLED_COL_OFFSET)) {
    g_oled.clear();
    g_oled.drawHeader("QUADX FC ESP32-S3");
    g_oled.drawText(0, 18, "Dang khoi dong...");
    g_oled.drawText(0, 32, "Doc NVS & Cam bien");
    g_oled.drawText(0, 50, "UP:4  DN:5  OK:21");
    g_oled.display();
  }
}

void fcSystemStart(Stream &logOut) {
  if (fcI2c0Lock(20)) {
    i2cScanBus(Wire, logOut, "I2C0", I2C0_SDA_PIN, I2C0_SCL_PIN);
    g_qmc.begin(Wire, logOut);
    g_bmp.begin(Wire, logOut, SEA_LEVEL_PRESSURE_HPA);
    fcI2c0Unlock();
  }
  g_gps.begin(Serial1, GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD_RATE, logOut);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(FC_AP_SSID, FC_AP_PASS, 1, 0, 4);
  WiFi.setSleep(false);
  registerWebRoutes();
  g_httpServer.begin();
  logOut.printf("[Web UI] Wi-Fi AP: %s | Pass: %s | URL: http://%s/\n",
                FC_AP_SSID, FC_AP_PASS, WiFi.softAPIP().toString().c_str());

  fcControlBlackbox().initRamBuffer(logOut);
  logOut.printf("[NAV_LED] Ready: Front=GPIO%d Rear=GPIO%d Strobe=GPIO%d (Active=%s)\n",
                EXT_LED_FRONT_PIN, EXT_LED_REAR_PIN, EXT_LED_STROBE_PIN,
                (EXT_LED_ACTIVE_LOW != 0) ? "LOW" : "HIGH");
  logOut.println("[CLI] San sang lenh Serial @ 115200 baud (go 'help' de xem).");
  xTaskCreatePinnedToCore(systemTask, "fc_sys", 12288, nullptr, 1, nullptr, 0);
}

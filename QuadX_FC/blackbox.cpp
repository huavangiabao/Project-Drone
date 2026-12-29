#include "blackbox.h"
#include <LittleFS.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
inline int8_t clampI8(float v, float scale) {
  if (!isfinite(v)) return 0;
  const long q = lroundf(v * scale);
  if (q > 127L) return 127;
  if (q < -128L) return -128;
  return (int8_t)q;
}

inline int16_t clampI16(float v, float scale) {
  if (!isfinite(v)) return 0;
  const long q = lroundf(v * scale);
  if (q > 32767L) return 32767;
  if (q < -32768L) return -32768;
  return (int16_t)q;
}

inline uint16_t clampU16(float v, float scale) {
  if (!isfinite(v) || v <= 0.0f) return 0;
  const long q = lroundf(v * scale);
  if (q > 65535L) return 65535U;
  return (uint16_t)q;
}

inline int32_t clampLatLon1e7(double deg) {
  if (!isfinite(deg)) return 0;
  const double scaled = deg * 1.0e7;
  if (scaled > 2147483000.0) return 2147483000L;
  if (scaled < -2147483000.0) return -2147483000L;
  return (int32_t)llround(scaled);
}

uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return ~crc;
}

size_t b64EncodeChunk(const uint8_t *in, size_t len, char *out) {
  static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  for (size_t i = 0; i < len; i += 3) {
    const uint32_t b0 = in[i];
    const uint32_t b1 = (i + 1 < len) ? in[i + 1] : 0;
    const uint32_t b2 = (i + 2 < len) ? in[i + 2] : 0;
    const uint32_t v  = (b0 << 16) | (b1 << 8) | b2;
    out[o++] = tbl[(v >> 18) & 0x3F];
    out[o++] = tbl[(v >> 12) & 0x3F];
    out[o++] = (i + 1 < len) ? tbl[(v >> 6) & 0x3F] : '=';
    out[o++] = (i + 2 < len) ? tbl[v & 0x3F] : '=';
  }
  out[o] = '\0';
  return o;
}

const char *csvHeaderLine() {
  return "t_ms,loop_us,roll_deg,pitch_deg,yaw_deg,tgt_roll_deg,tgt_pitch_deg,"
         "gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,pid_r,pid_p,pid_y,tpa,"
         "mag_hdg_deg,mag_x_ut,mag_y_ut,mag_z_ut,"
         "baro_alt_m,baro_vel_ms,baro_hpa,baro_temp_c,"
         "gps_lat,gps_lon,gps_spd_kmh,gps_sats,"
         "rc_r,rc_p,rc_thr,rc_y,ch5,ch6,"
         "esc_fl,esc_fr,esc_bl,esc_br,"
         "rx_ok,mpu_ok,mag_ok,baro_ok,gps_fix,mix_sat,failsafe,pos_hold,pos_flags\n";
}

size_t formatSampleCsvLine(const BlackboxSample &s, char *out, size_t cap) {
  const uint8_t f = s.flags;
  const uint8_t pf = s.posFlags;
  return (size_t)snprintf(
    out, cap,
    "%.2f,%u,%.2f,%.2f,%.2f,%.2f,%.2f,"
    "%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.2f,"
    "%.1f,%.1f,%.1f,%.1f,"
    "%.2f,%.2f,%.1f,%.1f,"
    "%.7f,%.7f,%.1f,%u,"
    "%u,%u,%u,%u,%u,%u,"
    "%u,%u,%u,%u,"
    "%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
    (double)s.tUs * 0.001, (unsigned)s.loopUs,
    s.roll100 * 0.01f, s.pitch100 * 0.01f, s.yaw100 * 0.01f,
    s.tgtRoll100 * 0.01f, s.tgtPitch100 * 0.01f,
    s.gx10 * 0.1f, s.gy10 * 0.1f, s.gz10 * 0.1f,
    s.ax1000 * 0.001f, s.ay1000 * 0.001f, s.az1000 * 0.001f,
    s.pidR10 * 0.1f, s.pidP10 * 0.1f, s.pidY10 * 0.1f, s.tpaPct * 0.01f,
    s.magHdg10 * 0.1f, s.magX10 * 0.1f, s.magY10 * 0.1f, s.magZ10 * 0.1f,
    s.baroAlt100 * 0.01f, s.baroVel100 * 0.01f, s.baroHpa10 * 0.1f, s.baroTemp10 * 0.1f,
    (double)s.gpsLat1e7 * 1e-7, (double)s.gpsLon1e7 * 1e-7, s.gpsSpd10 * 0.1f, (unsigned)s.gpsSats,
    (unsigned)s.rc[0], (unsigned)s.rc[1], (unsigned)s.rc[2],
    (unsigned)s.rc[3], (unsigned)s.rc[4], (unsigned)s.rc[5],
    (unsigned)s.esc[0], (unsigned)s.esc[1], (unsigned)s.esc[2], (unsigned)s.esc[3],
    (unsigned)(f & 1U), (unsigned)((f >> 1) & 1U), (unsigned)((f >> 2) & 1U),
    (unsigned)((f >> 3) & 1U), (unsigned)((f >> 4) & 1U), (unsigned)((f >> 5) & 1U),
    (unsigned)((f >> 6) & 3U), (unsigned)((pf >> 1) & 1U), (unsigned)pf
  );
}

int parseFlightIdFromPath(const char *path) {
  if (!path) return -1;
  const char *slash = strrchr(path, '/');
  const char *name = slash ? (slash + 1) : path;
  if (strncmp(name, "bb_", 3) != 0) return -1;
  const size_t len = strlen(name);
  if (len < 8 || strcmp(name + len - 4, ".bin") != 0) return -1;
  return atoi(name + 3);
}

void unpackCompactSample(const BlackboxCompactSample &src, BlackboxSample &dst) {
  dst.tUs         = src.tUs;
  dst.gpsLat1e7   = src.gpsLat1e7;
  dst.gpsLon1e7   = src.gpsLon1e7;
  dst.loopUs      = (uint16_t)src.loopUs25 * 25U;
  dst.roll100     = src.roll100;
  dst.pitch100    = src.pitch100;
  dst.yaw100      = src.yaw100;
  dst.tgtRoll100  = src.tgtRoll100;
  dst.tgtPitch100 = src.tgtPitch100;
  dst.gx10        = src.gx10;
  dst.gy10        = src.gy10;
  dst.gz10        = src.gz10;
  dst.ax1000      = (int16_t)src.ax25 * 40;
  dst.ay1000      = (int16_t)src.ay25 * 40;
  dst.az1000      = (int16_t)src.az25 * 40;
  dst.pidR10      = src.pidR10;
  dst.pidP10      = src.pidP10;
  dst.pidY10      = src.pidY10;
  dst.magHdg10    = src.magHdg10;
  dst.magX10      = 0;
  dst.magY10      = 0;
  dst.magZ10      = 0;
  dst.baroAlt100  = src.baroAlt100;
  dst.baroVel100  = src.baroVel100;
  dst.baroHpa10   = 0;
  dst.baroTemp10  = 0;
  dst.gpsSpd10    = src.gpsSpd10;

  uint64_t rcWord = 0;
  memcpy(&rcWord, src.rcPacked, 8);
  dst.rc[0] = (uint16_t)(800U + (uint32_t)((rcWord >> 0)  & 0x7FFULL));
  dst.rc[1] = (uint16_t)(800U + (uint32_t)((rcWord >> 11) & 0x7FFULL));
  dst.rc[2] = (uint16_t)(800U + (uint32_t)((rcWord >> 22) & 0x7FFULL));
  dst.rc[3] = (uint16_t)(800U + (uint32_t)((rcWord >> 33) & 0x7FFULL));
  dst.rc[4] = (uint16_t)(800U + (uint32_t)((rcWord >> 44) & 0x7FFULL));
  dst.rc[5] = (uint16_t)(800U + (uint32_t)(((rcWord >> 55) & 0x1FFULL) | ((uint64_t)(src.rcPacked[8] & 0x03U) << 9)));

  uint64_t escWord = 0;
  memcpy(&escWord, src.escPacked, 5);
  for (int i = 0; i < 4; ++i) {
    dst.esc[i] = (uint16_t)(1000U + (uint32_t)((escWord >> (i * 10)) & 0x3FFULL));
  }

  dst.tpaPct   = src.tpaPct;
  dst.gpsSats  = src.gpsSats;
  dst.flags    = src.flags;
  dst.posFlags = src.posFlags;
}
}  // namespace

void BlackboxLogger::begin(Stream &logOut) {
  buf_        = nullptr;
  compactBuf_ = nullptr;
  cap_        = 0;
  psramOk_    = false;

  if (psramFound() && ESP.getFreePsram() > 512000UL) {
    const uint32_t target = 24000UL; // ~2.0 MB PSRAM (4 phut @ 100Hz, 1 phut @ 400Hz)
    buf_ = (BlackboxSample *)heap_caps_malloc(target * sizeof(BlackboxSample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf_ != nullptr) {
      cap_ = target;
      psramOk_ = true;
    }
  }

  fsReady_ = LittleFS.begin(true);
  if (fsReady_) {
    scanFiles();
    if (psramOk_) {
      logOut.printf("[BLACKBOX] OK | PSRAM %lu mau (~%lu KB) | LittleFS %llu/%llu KB (%u file)\n",
                    (unsigned long)cap_,
                    (unsigned long)((cap_ * sizeof(BlackboxSample)) / 1024UL),
                    (unsigned long long)(fsUsedBytes() / 1024ULL),
                    (unsigned long long)(fsTotalBytes() / 1024ULL),
                    (unsigned)fileCount_);
    } else {
      logOut.printf("[BLACKBOX] LittleFS %llu/%llu KB (%u file) | Cho Wi-Fi xong de cap phat RAM Full-Log\n",
                    (unsigned long long)(fsUsedBytes() / 1024ULL),
                    (unsigned long long)(fsTotalBytes() / 1024ULL),
                    (unsigned)fileCount_);
    }
  } else {
    logOut.println("[BLACKBOX] CANH BAO: LittleFS mount loi | Chi luu tam trong RAM/PSRAM.");
  }
}

void BlackboxLogger::initRamBuffer(Stream &logOut) {
  if (psramOk_ || buf_ != nullptr || compactBuf_ != nullptr) return;

  const uint32_t freeHeap = (uint32_t)ESP.getFreeHeap();
  const uint32_t largest  = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  // Giu lai >= 72 KB (gom 12 KB stack systemTask + ~60 KB cho HTTP/CSV/LittleFS)
  const uint32_t availHeap = (freeHeap > 73728UL) ? (freeHeap - 73728UL) : 0UL;
  const uint32_t availBlk  = (largest > 16384UL) ? (largest - 16384UL) : 0UL;
  const uint32_t budget    = (availHeap < availBlk) ? availHeap : availBlk;

  uint32_t target = (budget / sizeof(BlackboxCompactSample)) & ~1UL;
  if (target < 768UL)  target = 768UL;
  if (target > 4096UL) target = 4096UL;

  while (target >= 512UL) {
    compactBuf_ = (BlackboxCompactSample *)malloc(target * sizeof(BlackboxCompactSample));
    if (compactBuf_ != nullptr) {
      cap_ = target;
      break;
    }
    target = (target > 512UL) ? ((target - 128UL) & ~1UL) : 0UL;
  }
  if (compactBuf_ == nullptr) {
    compactBuf_ = (BlackboxCompactSample *)malloc(256UL * sizeof(BlackboxCompactSample));
    if (compactBuf_ != nullptr) cap_ = 256UL;
  }

  logOut.printf("[BLACKBOX] RAM Full-Flight: %lu mau x %uB (~%lu KB) | FreeHeap=%lu KB | Auto-Decimate=ON\n",
                (unsigned long)cap_,
                (unsigned)sizeof(BlackboxCompactSample),
                (unsigned long)((cap_ * sizeof(BlackboxCompactSample)) / 1024UL),
                (unsigned long)(ESP.getFreeHeap() / 1024UL));
}

bool BlackboxLogger::acquireIoGuard() {
  if (armedRec_ || ioBusy_) return false;
  ioBusy_ = true;
  if (armedRec_) { ioBusy_ = false; return false; }
  return true;
}

void BlackboxLogger::releaseIoGuard() {
  ioBusy_ = false;
}

uint64_t BlackboxLogger::fsTotalBytes() const {
  return fsReady_ ? (uint64_t)LittleFS.totalBytes() : 0ULL;
}

uint64_t BlackboxLogger::fsUsedBytes() const {
  return fsReady_ ? (uint64_t)LittleFS.usedBytes() : 0ULL;
}

void BlackboxLogger::scanFiles() {
  fileCount_ = 0;
  uint32_t maxId = 0;
  if (!fsReady_) return;

  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) return;

  File f = root.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      const char *rawName = f.name();
      char normPath[24];
      if (rawName[0] == '/') snprintf(normPath, sizeof(normPath), "%s", rawName);
      else                   snprintf(normPath, sizeof(normPath), "/%s", rawName);

      const int fid = parseFlightIdFromPath(normPath);
      if (fid > 0) {
        BlackboxFileHeader hdr{};
        const size_t sz = (size_t)f.size();
        const bool okHdr = (sz >= sizeof(hdr)) &&
                           (f.read((uint8_t *)&hdr, sizeof(hdr)) == sizeof(hdr)) &&
                           (hdr.magic == MAGIC) &&
                           (hdr.sampleSize == sizeof(BlackboxSample));
        if (okHdr && hdr.sampleCount > 0) {
          if ((uint32_t)fid > maxId) maxId = (uint32_t)fid;
          if (fileCount_ < MAX_FILES) {
            BlackboxFileEntry &e = files_[fileCount_++];
            e.id         = (uint32_t)fid;
            e.samples    = hdr.sampleCount;
            e.durationMs = hdr.durationMs;
            e.bytes      = (uint32_t)sz;
            e.sampleHz   = hdr.sampleHz;
            e.flags      = hdr.flags;
            e.angRollP   = hdr.angRollP;
            e.rateRpP    = hdr.rateRpP;
            e.rateRpI    = hdr.rateRpI;
            e.rateRpD    = hdr.rateRpD;
            snprintf(e.path, sizeof(e.path), "%s", normPath);
          }
        } else {
          f.close();
          LittleFS.remove(normPath);
          f = root.openNextFile();
          continue;
        }
      }
    }
    f.close();
    f = root.openNextFile();
  }
  root.close();

  // Sap xep tang dan theo ID (files_[0] la file cu nhat)
  for (uint8_t i = 0; i < fileCount_; ++i) {
    for (uint8_t j = (uint8_t)(i + 1); j < fileCount_; ++j) {
      if (files_[j].id < files_[i].id) {
        const BlackboxFileEntry tmp = files_[i];
        files_[i] = files_[j];
        files_[j] = tmp;
      }
    }
  }
  nextFlightId_ = maxId + 1UL;
}

int BlackboxLogger::findFileIndex(uint32_t id) const {
  for (uint8_t i = 0; i < fileCount_; ++i) {
    if (files_[i].id == id) return (int)i;
  }
  return -1;
}

bool BlackboxLogger::removeFileAtIndex(uint8_t idx) {
  if (!fsReady_ || idx >= fileCount_) return false;
  const bool ok = LittleFS.remove(files_[idx].path);
  if (ok) {
    for (uint8_t j = idx; j + 1 < fileCount_; ++j) {
      files_[j] = files_[j + 1];
    }
    --fileCount_;
  }
  return ok;
}

void BlackboxLogger::makeHeader(BlackboxFileHeader &hdr, uint32_t count, uint32_t durationMs,
                                uint32_t flightId, uint16_t flags) const {
  hdr.magic       = MAGIC;
  hdr.version     = VERSION;
  hdr.sampleSize  = sizeof(BlackboxSample);
  hdr.sampleHz    = sampleHz_;
  hdr.flags       = flags;
  hdr.sampleCount = count;
  hdr.durationMs  = durationMs;
  hdr.flightId    = flightId;
  hdr.angRollP    = pidSnap_.angRollP;
  hdr.angPitchP   = pidSnap_.angPitchP;
  hdr.rateRpP     = pidSnap_.rateRpP;
  hdr.rateRpI     = pidSnap_.rateRpI;
  hdr.rateRpD     = pidSnap_.rateRpD;
  hdr.yawAngleP   = pidSnap_.yawAngleP;
  hdr.yawRateP    = pidSnap_.yawRateP;
  hdr.yawRateI    = pidSnap_.yawRateI;
  hdr.tpaBreakUs  = pidSnap_.tpaBreakUs;
  hdr.tpaRate     = pidSnap_.tpaRate;
}

// ----------------------------------------------------------------------------
// Core 1 Recording (RAM / PSRAM only)
// ----------------------------------------------------------------------------
void BlackboxLogger::startFlight(uint32_t nowUs, uint16_t sampleHz, const BlackboxPidSnapshot &pid) {
  if ((buf_ == nullptr && compactBuf_ == nullptr) || cap_ == 0 || ioBusy_) return;
  savingPending_ = false;

  uint16_t hz = sampleHz;
  if      (hz >= 300) { hz = 400; divTarget_ = 1;  }
  else if (hz >= 150) { hz = 200; divTarget_ = 2;  }
  else if (hz >= 75)  { hz = 100; divTarget_ = 4;  }
  else if (hz >= 38)  { hz = 50;  divTarget_ = 8;  }
  else if (hz >= 22)  { hz = 25;  divTarget_ = 16; }
  else if (hz >= 15)  { hz = 20;  divTarget_ = 20; }
  else                { hz = 10;  divTarget_ = 40; }

  sampleHz_     = hz;
  divCnt_       = (uint16_t)(divTarget_ - 1U);
  armStartUs_   = nowUs;
  lastRelUs_    = 0;
  totalPushed_  = 0;
  writeIdx_     = 0;
  ramCount_     = 0;
  ramDurMs_     = 0;
  oldestIdx_    = 0;
  ramWrapped_   = false;
  adaptiveFull_ = (compactBuf_ != nullptr);
  ramDecimated_ = false;
  pidSnap_      = pid;
  armedRec_     = true;
}

void BlackboxLogger::pushTick(uint32_t nowUs, uint16_t loopUs,
                              float rollDeg, float pitchDeg, float yawDeg,
                              float tgtRollDeg, float tgtPitchDeg,
                              const float gyroFilt[3], const float accFilt[3], const float pidOut[3],
                              float magHdgDeg, const float magUt[3],
                              float baroAltM, float baroVelMs, float baroHpa, float baroTempC,
                              double gpsLat, double gpsLon, float gpsSpdKmh, uint8_t gpsSats,
                              const uint16_t rcUs[6], const uint16_t escUs[4], float tpaScale,
                              bool rxOk, bool mpuOk, bool magOk, bool baroOk, bool gpsFix,
                              bool mixSat, uint8_t failsafe, uint8_t posFlags) {
  if (!armedRec_ || (buf_ == nullptr && compactBuf_ == nullptr) || cap_ == 0) return;
  if (++divCnt_ < divTarget_) return;
  divCnt_ = 0;

  const uint32_t relUs = nowUs - armStartUs_;
  lastRelUs_ = relUs;
  const uint8_t tpaPct = (uint8_t)constrain((int)lroundf(tpaScale * 100.0f), 0, 255);
  const uint8_t flags  = (uint8_t)((rxOk ? 1U : 0U) |
                                   (mpuOk ? (1U << 1) : 0U) |
                                   (magOk ? (1U << 2) : 0U) |
                                   (baroOk ? (1U << 3) : 0U) |
                                   (gpsFix ? (1U << 4) : 0U) |
                                   (mixSat ? (1U << 5) : 0U) |
                                   (((uint8_t)(failsafe & 0x03U)) << 6));

  if (adaptiveFull_ && compactBuf_ != nullptr) {
    if (writeIdx_ >= cap_) {
      if (cap_ >= 4UL) {
        const uint32_t half = cap_ / 2UL;
        for (uint32_t i = 0; i < half; ++i) {
          compactBuf_[i] = compactBuf_[i * 2UL];
        }
        writeIdx_ = half;
        const uint16_t oldDiv = divTarget_;
        divTarget_ = (divTarget_ <= 1024U) ? (uint16_t)(divTarget_ * 2U) : 2048U;
        divCnt_    = oldDiv;
        sampleHz_  = (uint16_t)((400U + (divTarget_ / 2U)) / divTarget_);
        if (sampleHz_ == 0) sampleHz_ = 1;
        ramDecimated_ = true;
      } else {
        writeIdx_ = 0;
        ramWrapped_ = true;
      }
    }

    BlackboxCompactSample &c = compactBuf_[writeIdx_];
    c.tUs         = relUs;
    c.gpsLat1e7   = clampLatLon1e7(gpsLat);
    c.gpsLon1e7   = clampLatLon1e7(gpsLon);
    c.roll100     = clampI16(rollDeg, 100.0f);
    c.pitch100    = clampI16(pitchDeg, 100.0f);
    c.yaw100      = clampI16(yawDeg, 100.0f);
    c.tgtRoll100  = clampI16(tgtRollDeg, 100.0f);
    c.tgtPitch100 = clampI16(tgtPitchDeg, 100.0f);
    c.gx10        = clampI16(gyroFilt[0], 10.0f);
    c.gy10        = clampI16(gyroFilt[1], 10.0f);
    c.gz10        = clampI16(gyroFilt[2], 10.0f);
    c.pidR10      = clampI16(pidOut[0], 10.0f);
    c.pidP10      = clampI16(pidOut[1], 10.0f);
    c.pidY10      = clampI16(pidOut[2], 10.0f);
    c.magHdg10    = clampI16(magHdgDeg, 10.0f);
    c.baroAlt100  = clampI16(baroAltM, 100.0f);
    c.baroVel100  = clampI16(baroVelMs, 100.0f);
    c.gpsSpd10    = clampU16(gpsSpdKmh, 10.0f);

    uint64_t rcWord = 0;
    uint32_t rc5 = 0;
    for (int i = 0; i < 6; ++i) {
      const uint32_t v = (uint32_t)constrain((int)rcUs[i] - 800, 0, 2047);
      if (i < 5) rcWord |= ((uint64_t)v << (i * 11));
      else {
        rcWord |= ((uint64_t)(v & 0x1FFUL) << 55);
        rc5 = (v >> 9) & 0x03UL;
      }
    }
    memcpy(c.rcPacked, &rcWord, 8);
    c.rcPacked[8] = (uint8_t)rc5;

    uint64_t escWord = 0;
    for (int i = 0; i < 4; ++i) {
      const uint32_t v = (uint32_t)constrain((int)escUs[i] - 1000, 0, 1023);
      escWord |= ((uint64_t)v << (i * 10));
    }
    memcpy(c.escPacked, &escWord, 5);

    c.ax25     = clampI8(accFilt[0], 25.0f);
    c.ay25     = clampI8(accFilt[1], 25.0f);
    c.az25     = clampI8(accFilt[2], 25.0f);
    c.loopUs25 = (uint8_t)constrain((int)((loopUs + 12U) / 25U), 0, 255);
    c.tpaPct   = tpaPct;
    c.gpsSats  = gpsSats;
    c.flags    = flags;
    c.posFlags = posFlags;

    ++totalPushed_;
    ++writeIdx_;
    return;
  }

  BlackboxSample &s = buf_[writeIdx_];
  s.tUs         = relUs;
  s.gpsLat1e7   = clampLatLon1e7(gpsLat);
  s.gpsLon1e7   = clampLatLon1e7(gpsLon);
  s.loopUs      = loopUs;
  s.roll100     = clampI16(rollDeg, 100.0f);
  s.pitch100    = clampI16(pitchDeg, 100.0f);
  s.yaw100      = clampI16(yawDeg, 100.0f);
  s.tgtRoll100  = clampI16(tgtRollDeg, 100.0f);
  s.tgtPitch100 = clampI16(tgtPitchDeg, 100.0f);
  s.gx10        = clampI16(gyroFilt[0], 10.0f);
  s.gy10        = clampI16(gyroFilt[1], 10.0f);
  s.gz10        = clampI16(gyroFilt[2], 10.0f);
  s.ax1000      = clampI16(accFilt[0], 1000.0f);
  s.ay1000      = clampI16(accFilt[1], 1000.0f);
  s.az1000      = clampI16(accFilt[2], 1000.0f);
  s.pidR10      = clampI16(pidOut[0], 10.0f);
  s.pidP10      = clampI16(pidOut[1], 10.0f);
  s.pidY10      = clampI16(pidOut[2], 10.0f);
  s.magHdg10    = clampI16(magHdgDeg, 10.0f);
  s.magX10      = clampI16(magUt[0], 10.0f);
  s.magY10      = clampI16(magUt[1], 10.0f);
  s.magZ10      = clampI16(magUt[2], 10.0f);
  s.baroAlt100  = clampI16(baroAltM, 100.0f);
  s.baroVel100  = clampI16(baroVelMs, 100.0f);
  s.baroHpa10   = clampU16(baroHpa, 10.0f);
  s.baroTemp10  = clampI16(baroTempC, 10.0f);
  s.gpsSpd10    = clampU16(gpsSpdKmh, 10.0f);
  for (int i = 0; i < 6; ++i) s.rc[i]  = rcUs[i];
  for (int i = 0; i < 4; ++i) s.esc[i] = escUs[i];
  s.tpaPct   = tpaPct;
  s.gpsSats  = gpsSats;
  s.flags    = flags;
  s.posFlags = posFlags;

  ++totalPushed_;
  ++writeIdx_;
  if (writeIdx_ >= cap_) {
    writeIdx_ = 0;
    ramWrapped_ = true;
  }
}

bool BlackboxLogger::finishFlight() {
  if (!armedRec_) return false;
  armedRec_ = false;
  if (adaptiveFull_) {
    ramCount_   = (writeIdx_ <= cap_) ? writeIdx_ : cap_;
    oldestIdx_  = 0;
    ramWrapped_ = false;
  } else {
    ramCount_  = (totalPushed_ >= cap_) ? cap_ : totalPushed_;
    oldestIdx_ = ramWrapped_ ? writeIdx_ : 0;
  }
  ramDurMs_  = lastRelUs_ / 1000UL;
  if (ramCount_ >= MIN_SAVE_SAMPLES) {
    savingPending_ = true;
    return true;
  }
  return false;
}

// ----------------------------------------------------------------------------
// Core 0 LittleFS Save & Management (only when !armed)
// ----------------------------------------------------------------------------
bool BlackboxLogger::savePendingToFs() {
  if (!savingPending_) return false;
  if (!fsReady_ || (buf_ == nullptr && compactBuf_ == nullptr) || ramCount_ < MIN_SAVE_SAMPLES) {
    savingPending_ = false;
    return false;
  }
  if (!acquireIoGuard()) return false;

  const uint32_t count = ramCount_;
  const uint32_t durMs = ramDurMs_;
  uint16_t flags = (ramWrapped_ ? 1U : 0U) | (ramDecimated_ ? 4U : 0U);

  const uint64_t totalB = fsTotalBytes();
  uint64_t maxSingleFile = (totalB > 131072ULL) ? (totalB / 2ULL) : totalB;
  uint32_t saveCount = count;
  if (maxSingleFile > sizeof(BlackboxFileHeader) &&
      (uint64_t)sizeof(BlackboxFileHeader) + (uint64_t)saveCount * sizeof(BlackboxSample) > maxSingleFile) {
    saveCount = (uint32_t)((maxSingleFile - sizeof(BlackboxFileHeader)) / sizeof(BlackboxSample));
    flags |= 2U;
  }
  const uint64_t needBytes = (uint64_t)sizeof(BlackboxFileHeader) + (uint64_t)saveCount * sizeof(BlackboxSample) + 16384ULL;

  // Xoa bot file cu nhat neu day dung luong hoac qua MAX_FILES
  while (fileCount_ >= MAX_FILES || (fileCount_ > 0 && (fsUsedBytes() + needBytes > totalB))) {
    if (!removeFileAtIndex(0)) break;
  }

  const uint32_t fid = nextFlightId_++;
  char path[24];
  snprintf(path, sizeof(path), "/bb_%04lu.bin", (unsigned long)fid);

  File f = LittleFS.open(path, FILE_WRITE);
  if (!f) {
    savingPending_ = false;
    releaseIoGuard();
    return false;
  }

  const uint32_t startOff = (saveCount < count) ? (count - saveCount) : 0;
  uint32_t saveDurMs = durMs;
  if (startOff > 0 && saveCount > 1) {
    const uint32_t i0 = (oldestIdx_ + startOff) % cap_;
    const uint32_t i1 = (oldestIdx_ + count - 1) % cap_;
    const uint32_t t0 = (buf_ != nullptr) ? buf_[i0].tUs : compactBuf_[i0].tUs;
    const uint32_t t1 = (buf_ != nullptr) ? buf_[i1].tUs : compactBuf_[i1].tUs;
    saveDurMs = (t1 >= t0) ? ((t1 - t0) / 1000UL) : durMs;
  }

  BlackboxFileHeader hdr{};
  makeHeader(hdr, saveCount, saveDurMs, fid, flags);
  bool ok = (f.write((const uint8_t *)&hdr, sizeof(hdr)) == sizeof(hdr));

  uint32_t written = 0;
  if (buf_ != nullptr) {
    static constexpr uint32_t CHUNK_SMP = 64;
    while (ok && written < saveCount) {
      const uint32_t idx = (oldestIdx_ + startOff + written) % cap_;
      const uint32_t availContig = cap_ - idx;
      uint32_t n = saveCount - written;
      if (n > availContig) n = availContig;
      if (n > CHUNK_SMP) n = CHUNK_SMP;
      const size_t bytesToWrite = (size_t)n * sizeof(BlackboxSample);
      if (f.write((const uint8_t *)&buf_[idx], bytesToWrite) != bytesToWrite) {
        ok = false;
        break;
      }
      written += n;
      if ((written & 255U) == 0U) delay(1);
    }
  } else {
    static constexpr uint32_t CHUNK_COMPACT = 16;
    BlackboxSample tmp[CHUNK_COMPACT];
    while (ok && written < saveCount) {
      uint32_t n = saveCount - written;
      if (n > CHUNK_COMPACT) n = CHUNK_COMPACT;
      for (uint32_t k = 0; k < n; ++k) {
        const uint32_t idx = (oldestIdx_ + startOff + written + k) % cap_;
        unpackCompactSample(compactBuf_[idx], tmp[k]);
      }
      const size_t bytesToWrite = (size_t)n * sizeof(BlackboxSample);
      if (f.write((const uint8_t *)tmp, bytesToWrite) != bytesToWrite) {
        ok = false;
        break;
      }
      written += n;
      if ((written & 127U) == 0U) delay(1);
    }
  }
  f.close();

  if (!ok) {
    LittleFS.remove(path);
    savingPending_ = false;
    releaseIoGuard();
    return false;
  }

  if (fileCount_ < MAX_FILES) {
    BlackboxFileEntry &e = files_[fileCount_++];
    e.id         = fid;
    e.samples    = saveCount;
    e.durationMs = saveDurMs;
    e.bytes      = (uint32_t)(sizeof(BlackboxFileHeader) + (size_t)saveCount * sizeof(BlackboxSample));
    e.sampleHz   = sampleHz_;
    e.flags      = flags;
    e.angRollP   = pidSnap_.angRollP;
    e.rateRpP    = pidSnap_.rateRpP;
    e.rateRpI    = pidSnap_.rateRpI;
    e.rateRpD    = pidSnap_.rateRpD;
    snprintf(e.path, sizeof(e.path), "%s", path);
  }
  lastSavedId_ = fid;
  savingPending_ = false;
  releaseIoGuard();
  return true;
}

String BlackboxLogger::buildLogsJson() {
  String json;
  json.reserve(900);
  const uint32_t totKb  = (uint32_t)(fsTotalBytes() / 1024ULL);
  const uint32_t usedKb = (uint32_t)(fsUsedBytes() / 1024ULL);
  json += "{\"fs\":";
  json += fsReady_ ? "1" : "0";
  json += ",\"psram\":";
  json += psramOk_ ? "1" : "0";
  json += ",\"rec\":";
  json += armedRec_ ? "1" : "0";
  json += ",\"saving\":";
  json += savingPending_ ? "1" : "0";
  json += ",\"totKb\":";
  json += String(totKb);
  json += ",\"usedKb\":";
  json += String(usedKb);
  json += ",\"ramCap\":";
  json += String(cap_);
  json += ",\"ramCnt\":";
  json += String(activeSamples());
  json += ",\"ramDur\":";
  json += String(ramDurMs_);
  json += ",\"ramHz\":";
  json += String(sampleHz_);
  json += ",\"files\":[";

  for (int i = (int)fileCount_ - 1; i >= 0; --i) {
    const BlackboxFileEntry &e = files_[i];
    if (i < (int)fileCount_ - 1) json += ',';
    char item[220];
    snprintf(item, sizeof(item),
             "{\"id\":%lu,\"hz\":%u,\"n\":%lu,\"dur\":%lu,\"kb\":%.1f,"
             "\"ap\":%.2f,\"p\":%.2f,\"i\":%.2f,\"d\":%.3f}",
             (unsigned long)e.id, (unsigned)e.sampleHz, (unsigned long)e.samples,
             (unsigned long)e.durationMs, (double)e.bytes / 1024.0,
             e.angRollP, e.rateRpP, e.rateRpI, e.rateRpD);
    json += item;
  }
  json += "]}";
  return json;
}

bool BlackboxLogger::openSourceByArg(const String &idArg, bool &useRam, File &f,
                                     BlackboxFileHeader &hdr, char *outCsvName, size_t nameCap) {
  useRam = false;
  String arg = idArg;
  arg.trim();

  if (arg.equalsIgnoreCase("ram") || (arg.length() == 0 && fileCount_ == 0)) {
    if ((buf_ == nullptr && compactBuf_ == nullptr) || ramCount_ == 0) return false;
    useRam = true;
    const uint16_t flg = (ramWrapped_ ? 1U : 0U) | (ramDecimated_ ? 4U : 0U);
    makeHeader(hdr, ramCount_, ramDurMs_, 0, flg);
    snprintf(outCsvName, nameCap, "quadx_ram_%uHz.csv", (unsigned)sampleHz_);
    return true;
  }

  if (!fsReady_ || fileCount_ == 0) return false;
  int idx = -1;
  if (arg.length() == 0) {
    idx = (int)fileCount_ - 1;
  } else {
    idx = findFileIndex((uint32_t)arg.toInt());
  }
  if (idx < 0) return false;

  f = LittleFS.open(files_[idx].path, FILE_READ);
  if (!f) return false;
  if (f.read((uint8_t *)&hdr, sizeof(hdr)) != sizeof(hdr) ||
      hdr.magic != MAGIC || hdr.sampleSize != sizeof(BlackboxSample)) {
    f.close();
    return false;
  }
  snprintf(outCsvName, nameCap, "quadx_flight_%04lu_%uHz.csv",
           (unsigned long)files_[idx].id, (unsigned)hdr.sampleHz);
  return true;
}

bool BlackboxLogger::readSourceSample(bool useRam, File &f, uint32_t idx, BlackboxSample &out) const {
  if (useRam) {
    if (idx >= ramCount_) return false;
    if (buf_ != nullptr) {
      out = buf_[(oldestIdx_ + idx) % cap_];
      return true;
    }
    if (compactBuf_ != nullptr) {
      unpackCompactSample(compactBuf_[(oldestIdx_ + idx) % cap_], out);
      return true;
    }
    return false;
  }
  return (f.read((uint8_t *)&out, sizeof(out)) == sizeof(out));
}

bool BlackboxLogger::streamCsvHttp(WebServer &srv, const String &idArg) {
  if (!acquireIoGuard()) {
    srv.send(503, "text/plain", "Blackbox dang ban");
    return false;
  }

  bool useRam = false;
  File f;
  BlackboxFileHeader hdr{};
  char csvName[40];
  if (!openSourceByArg(idArg, useRam, f, hdr, csvName, sizeof(csvName))) {
    releaseIoGuard();
    srv.send(404, "text/plain", "Khong tim thay log Blackbox");
    return false;
  }

  char disp[64];
  snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", csvName);
  srv.sendHeader("Content-Disposition", disp);
  srv.setContentLength(CONTENT_LENGTH_UNKNOWN);
  srv.send(200, "text/csv; charset=utf-8", "");

  char meta[220];
  snprintf(meta, sizeof(meta),
           "# QuadX_FC Blackbox | Flight=%lu | Hz=%u | Samples=%lu | Dur=%.2fs | Flags=%u | "
           "AngR=%.2f AngP=%.2f RateP=%.3f RateI=%.3f RateD=%.4f TPA=%.0f/%.2f\n",
           (unsigned long)hdr.flightId, (unsigned)hdr.sampleHz,
           (unsigned long)hdr.sampleCount, hdr.durationMs * 0.001f, (unsigned)hdr.flags,
           hdr.angRollP, hdr.angPitchP, hdr.rateRpP, hdr.rateRpI, hdr.rateRpD,
           hdr.tpaBreakUs, hdr.tpaRate);
  srv.sendContent(meta);
  srv.sendContent(csvHeaderLine());

  String chunk;
  chunk.reserve(2048);
  char line[280];
  BlackboxSample s{};

  for (uint32_t i = 0; i < hdr.sampleCount; ++i) {
    if (!readSourceSample(useRam, f, i, s)) break;
    const size_t n = formatSampleCsvLine(s, line, sizeof(line));
    if (chunk.length() + n > 1900) {
      srv.sendContent(chunk);
      chunk = "";
      yield();
    }
    chunk += line;
  }
  if (chunk.length() > 0) srv.sendContent(chunk);
  srv.sendContent("");

  if (!useRam) f.close();
  releaseIoGuard();
  return true;
}

bool BlackboxLogger::deleteFileById(uint32_t id) {
  if (!acquireIoGuard()) return false;
  const int idx = findFileIndex(id);
  const bool ok = (idx >= 0) && removeFileAtIndex((uint8_t)idx);
  releaseIoGuard();
  return ok;
}

void BlackboxLogger::clearAllFiles() {
  if (!acquireIoGuard()) return;
  while (fileCount_ > 0) {
    if (!removeFileAtIndex((uint8_t)(fileCount_ - 1))) break;
  }
  releaseIoGuard();
}

void BlackboxLogger::printSerialList(Stream &out) {
  out.printf("\n=== BLACKBOX LOGS (%s | LittleFS: %llu/%llu KB | RAM: %lu/%lu mau @ %uHz) ===\n",
             psramOk_ ? "PSRAM" : "RAM",
             (unsigned long long)(fsUsedBytes() / 1024ULL),
             (unsigned long long)(fsTotalBytes() / 1024ULL),
             (unsigned long)activeSamples(), (unsigned long)cap_, (unsigned)sampleHz_);
  if (fileCount_ == 0) {
    out.println("  (Chua co file nao luu trong Flash)");
  } else {
    for (int i = (int)fileCount_ - 1; i >= 0; --i) {
      const BlackboxFileEntry &e = files_[i];
      out.printf("  #%lu | %uHz | %lu mau (%.1fs) | %.1f KB | %s\n",
                 (unsigned long)e.id, (unsigned)e.sampleHz,
                 (unsigned long)e.samples, e.durationMs * 0.001f,
                 (double)e.bytes / 1024.0, e.path);
    }
  }
  out.println("Dung 'logcsv [id|ram]' hoac tool PC 'get_log_usb.py' / 'web_monitor' de lay CSV.\n");
}

bool BlackboxLogger::dumpSerialCsv(Stream &out, const String &idArg) {
  if (!acquireIoGuard()) {
    out.println("[LOG] Blackbox dang ban.");
    return false;
  }
  bool useRam = false;
  File f;
  BlackboxFileHeader hdr{};
  char csvName[40];
  if (!openSourceByArg(idArg, useRam, f, hdr, csvName, sizeof(csvName))) {
    releaseIoGuard();
    out.println("[LOG] Khong tim thay file log!");
    return false;
  }

  out.printf("#LOG_CSV_BEGIN %s %lu\n", csvName, (unsigned long)hdr.sampleCount);
  out.print(csvHeaderLine());

  char line[280];
  BlackboxSample s{};
  for (uint32_t i = 0; i < hdr.sampleCount; ++i) {
    if (!readSourceSample(useRam, f, i, s)) break;
    formatSampleCsvLine(s, line, sizeof(line));
    out.print(line);
    if ((i & 31U) == 0U) delay(1);
  }
  out.println("#LOG_CSV_END");

  if (!useRam) f.close();
  releaseIoGuard();
  return true;
}

bool BlackboxLogger::dumpSerialB64(Stream &out, const String &idArg) {
  if (!acquireIoGuard()) {
    out.println("[LOG] Blackbox dang ban.");
    return false;
  }
  bool useRam = false;
  File f;
  BlackboxFileHeader hdr{};
  char csvName[40];
  if (!openSourceByArg(idArg, useRam, f, hdr, csvName, sizeof(csvName))) {
    releaseIoGuard();
    out.println("[LOG] Khong tim thay file log!");
    return false;
  }

  const uint32_t totalBytes = (uint32_t)(sizeof(hdr) + (size_t)hdr.sampleCount * sizeof(BlackboxSample));
  out.printf("#LOG_B64_BEGIN %s %lu\n", csvName, (unsigned long)totalBytes);

  uint32_t crc = 0;
  char b64Line[100];
  const uint8_t *hdrPtr = (const uint8_t *)&hdr;
  crc = crc32Update(crc, hdrPtr, sizeof(hdr));
  for (size_t off = 0; off < sizeof(hdr); off += 60) {
    const size_t len = (sizeof(hdr) - off > 60) ? 60 : (sizeof(hdr) - off);
    b64EncodeChunk(hdrPtr + off, len, b64Line);
    out.println(b64Line);
  }

  uint8_t rawChunk[60];
  size_t rawFill = 0;
  BlackboxSample s{};
  for (uint32_t i = 0; i < hdr.sampleCount; ++i) {
    if (!readSourceSample(useRam, f, i, s)) break;
    const uint8_t *sp = (const uint8_t *)&s;
    crc = crc32Update(crc, sp, sizeof(s));
    size_t sOff = 0;
    while (sOff < sizeof(s)) {
      const size_t take = ((sizeof(s) - sOff) < (60 - rawFill)) ? (sizeof(s) - sOff) : (60 - rawFill);
      memcpy(rawChunk + rawFill, sp + sOff, take);
      rawFill += take;
      sOff += take;
      if (rawFill == 60) {
        b64EncodeChunk(rawChunk, 60, b64Line);
        out.println(b64Line);
        rawFill = 0;
      }
    }
    if ((i & 31U) == 0U) delay(1);
  }
  if (rawFill > 0) {
    b64EncodeChunk(rawChunk, rawFill, b64Line);
    out.println(b64Line);
  }

  out.printf("#LOG_B64_END %08lX\n", (unsigned long)crc);
  if (!useRam) f.close();
  releaseIoGuard();
  return true;
}

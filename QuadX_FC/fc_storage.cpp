#include "fc_storage.h"
#include <Preferences.h>
#include <stdio.h>

namespace {
constexpr char     NVS_NS[]         = "quadx_pd";
constexpr uint32_t NVS_SCHEMA_VER   = 8;

bool putFloatIfChanged(Preferences &p, const char *key, float v) {
  if (p.isKey(key) && fabsf(p.getFloat(key, v + 1.0f) - v) <= 1e-6f) {
    return true;
  }
  return p.putFloat(key, v) > 0;
}

bool putUCharIfChanged(Preferences &p, const char *key, uint8_t v) {
  if (p.isKey(key) && p.getUChar(key, (uint8_t)(v ^ 0xFFU)) == v) {
    return true;
  }
  return p.putUChar(key, v) > 0;
}

bool putUShortIfChanged(Preferences &p, const char *key, uint16_t v) {
  if (p.isKey(key) && p.getUShort(key, (uint16_t)(v ^ 0xFFFFU)) == v) {
    return true;
  }
  return p.putUShort(key, v) > 0;
}
}  // namespace

bool fcStorageLoad(FcConfig &cfg) {
  setDefaultFcConfig(cfg);
  Preferences p;
  if (!p.begin(NVS_NS, true)) {
    return false;
  }

  const uint32_t ver = p.getUInt("ver", 0);
  if (ver == 0) {
    p.end();
    return false;
  }

  // Khi nang cap tu schema cu (< v7), giu nguyen Calib/RC/Deadband/Blackbox & Yaw limits,
  // cap nhat lai cac tham so PID/LPF/PosHold mac dinh da tinh chinh theo Log bay.
  if (ver >= 3) {
    // 1. PID 2 vong + Yaw
    if (ver >= 6) {
      cfg.angRollP      = p.getFloat("ar_p",  cfg.angRollP);
      cfg.rateRpP       = p.getFloat("rp_p",  cfg.rateRpP);
      cfg.rateRpD       = p.getFloat("rp_d",  cfg.rateRpD);
      cfg.rateRpImax    = p.getFloat("rp_im", cfg.rateRpImax);
      cfg.yawRateI      = p.getFloat("yr_i",  cfg.yawRateI);
    }
    if (ver >= 7) {
      cfg.angPitchP     = p.getFloat("ap_p",  cfg.angPitchP);
      cfg.rateRpI       = p.getFloat("rp_i",  cfg.rateRpI);
    }
    cfg.maxAngleDeg   = p.getFloat("m_ang", cfg.maxAngleDeg);
    cfg.maxRateRpDps  = p.getFloat("m_rt",  cfg.maxRateRpDps);

    cfg.yawAngleP     = p.getFloat("ya_p",  cfg.yawAngleP);
    cfg.yawRateP      = p.getFloat("yr_p",  cfg.yawRateP);
    cfg.yawRateD      = p.getFloat("yr_d",  cfg.yawRateD);
    cfg.maxYawRateDps = p.getFloat("m_yrt", cfg.maxYawRateDps);
    cfg.yawHoldOn     = p.getFloat("y_hh",  cfg.yawHoldOn);

    // 2. Filter & RC & TPA
    if (ver >= 6) {
      cfg.gyroLpfHz     = p.getFloat("g_lpf", cfg.gyroLpfHz);
      cfg.dLpfHz        = p.getFloat("d_lpf", cfg.dLpfHz);
    }
    cfg.compTauSec    = p.getFloat("c_tau", cfg.compTauSec);
    if (ver >= 5) {
      cfg.rcDeadbandUs  = p.getFloat("rc_db", cfg.rcDeadbandUs);
      cfg.yawDeadbandUs = p.getFloat("y_db",  cfg.yawDeadbandUs);
    }
    cfg.rcExpo        = p.getFloat("rc_ex", cfg.rcExpo);
    cfg.tpaBreakUs    = p.getFloat("tpa_b", cfg.tpaBreakUs);
    cfg.tpaRate       = p.getFloat("tpa_r", cfg.tpaRate);
  }

  // 3. Hieu chuan Gyro (Bias deg/s)
  cfg.gyroCalValid  = p.getUChar("g_ok",  cfg.gyroCalValid);
  cfg.gyroBias[0]   = p.getFloat("gbx",   cfg.gyroBias[0]);
  cfg.gyroBias[1]   = p.getFloat("gby",   cfg.gyroBias[1]);
  cfg.gyroBias[2]   = p.getFloat("gbz",   cfg.gyroBias[2]);

  // 4. Hieu chuan Mat phang (Level Trim deg)
  cfg.levelCalValid = p.getUChar("l_ok",  cfg.levelCalValid);
  cfg.levelRollDeg  = p.getFloat("lvl_r", cfg.levelRollDeg);
  cfg.levelPitchDeg = p.getFloat("lvl_p", cfg.levelPitchDeg);

  // 5. Hieu chuan La ban QMC5883P (Hard-Iron Offset & Soft-Iron Scale)
  cfg.magCalValid   = p.getUChar("m_ok",  cfg.magCalValid);
  cfg.magOffset[0]  = p.getFloat("mox",   cfg.magOffset[0]);
  cfg.magOffset[1]  = p.getFloat("moy",   cfg.magOffset[1]);
  cfg.magOffset[2]  = p.getFloat("moz",   cfg.magOffset[2]);
  cfg.magScale[0]   = p.getFloat("msx",   cfg.magScale[0]);
  cfg.magScale[1]   = p.getFloat("msy",   cfg.magScale[1]);
  cfg.magScale[2]   = p.getFloat("msz",   cfg.magScale[2]);
  cfg.magDeclDeg    = p.getFloat("m_dec", cfg.magDeclDeg);
  cfg.magBlendRate  = p.getFloat("m_bld", cfg.magBlendRate);
  cfg.magOrient     = p.getUChar("m_ori", cfg.magOrient);

  // 6. RC SBUS & Dau truc
  for (int i = 0; i < RX_NUM_CH; ++i) {
    char kl[8], km[8], kh[8];
    snprintf(kl, sizeof(kl), "rl%d", i);
    snprintf(km, sizeof(km), "rm%d", i);
    snprintf(kh, sizeof(kh), "rh%d", i);
    cfg.rcLo[i]  = p.getUShort(kl, cfg.rcLo[i]);
    cfg.rcMid[i] = p.getUShort(km, cfg.rcMid[i]);
    cfg.rcHi[i]  = p.getUShort(kh, cfg.rcHi[i]);
  }
  cfg.rcStickLowUs  = p.getUShort("st_lo", cfg.rcStickLowUs);
  cfg.rcMap         = p.getUChar("rc_map", cfg.rcMap);
  cfg.sbusInvert    = p.getUChar("sb_inv", cfg.sbusInvert);

  for (int i = 0; i < 3; ++i) {
    char ki[8], kr[8];
    snprintf(ki, sizeof(ki), "is%d", i);
    snprintf(kr, sizeof(kr), "rs%d", i);
    cfg.imuSign[i] = p.getFloat(ki, cfg.imuSign[i]);
    cfg.rcSign[i]  = p.getFloat(kr, cfg.rcSign[i]);
  }
  cfg.bbHz = p.getUShort("bb_hz", cfg.bbHz);

  if (ver >= 6) {
    cfg.posP          = p.getFloat("pos_p", cfg.posP);
    cfg.posVelP       = p.getFloat("pv_p",  cfg.posVelP);
    cfg.posVelI       = p.getFloat("pv_i",  cfg.posVelI);
    cfg.posVelD       = p.getFloat("pv_d",  cfg.posVelD);
  }
  if (ver >= 4) {
    cfg.posMaxTiltDeg = p.getFloat("pm_t",  cfg.posMaxTiltDeg);
    cfg.gpsMinSats    = p.getUChar("gp_s",  cfg.gpsMinSats);
    cfg.gpsMaxHdop    = p.getFloat("gp_h",  cfg.gpsMaxHdop);
  }
  if (ver >= 8) {
    cfg.rthSpeedMs    = p.getFloat("rth_sp", cfg.rthSpeedMs);
  }

  p.end();
  sanitizeFcConfig(cfg);
  if (ver < NVS_SCHEMA_VER) {
    (void)fcStorageSave(cfg);
  }
  return true;
}

bool fcStorageSave(const FcConfig &inCfg) {
  FcConfig cfg = inCfg;
  sanitizeFcConfig(cfg);

  Preferences p;
  if (!p.begin(NVS_NS, false)) {
    return false;
  }

  bool ok = true;
  ok &= putFloatIfChanged(p, "ar_p",  cfg.angRollP);
  ok &= putFloatIfChanged(p, "ap_p",  cfg.angPitchP);
  ok &= putFloatIfChanged(p, "m_ang", cfg.maxAngleDeg);
  ok &= putFloatIfChanged(p, "m_rt",  cfg.maxRateRpDps);

  ok &= putFloatIfChanged(p, "rp_p",  cfg.rateRpP);
  ok &= putFloatIfChanged(p, "rp_i",  cfg.rateRpI);
  ok &= putFloatIfChanged(p, "rp_d",  cfg.rateRpD);
  ok &= putFloatIfChanged(p, "rp_im", cfg.rateRpImax);

  ok &= putFloatIfChanged(p, "ya_p",  cfg.yawAngleP);
  ok &= putFloatIfChanged(p, "yr_p",  cfg.yawRateP);
  ok &= putFloatIfChanged(p, "yr_i",  cfg.yawRateI);
  ok &= putFloatIfChanged(p, "yr_d",  cfg.yawRateD);
  ok &= putFloatIfChanged(p, "m_yrt", cfg.maxYawRateDps);
  ok &= putFloatIfChanged(p, "y_hh",  cfg.yawHoldOn);

  ok &= putFloatIfChanged(p, "g_lpf", cfg.gyroLpfHz);
  ok &= putFloatIfChanged(p, "d_lpf", cfg.dLpfHz);
  ok &= putFloatIfChanged(p, "c_tau", cfg.compTauSec);
  ok &= putFloatIfChanged(p, "rc_db", cfg.rcDeadbandUs);
  ok &= putFloatIfChanged(p, "y_db",  cfg.yawDeadbandUs);
  ok &= putFloatIfChanged(p, "rc_ex", cfg.rcExpo);
  ok &= putFloatIfChanged(p, "tpa_b", cfg.tpaBreakUs);
  ok &= putFloatIfChanged(p, "tpa_r", cfg.tpaRate);

  ok &= putUCharIfChanged(p, "g_ok",  cfg.gyroCalValid);
  ok &= putFloatIfChanged(p, "gbx",   cfg.gyroBias[0]);
  ok &= putFloatIfChanged(p, "gby",   cfg.gyroBias[1]);
  ok &= putFloatIfChanged(p, "gbz",   cfg.gyroBias[2]);

  ok &= putUCharIfChanged(p, "l_ok",  cfg.levelCalValid);
  ok &= putFloatIfChanged(p, "lvl_r", cfg.levelRollDeg);
  ok &= putFloatIfChanged(p, "lvl_p", cfg.levelPitchDeg);

  ok &= putUCharIfChanged(p, "m_ok",  cfg.magCalValid);
  ok &= putFloatIfChanged(p, "mox",   cfg.magOffset[0]);
  ok &= putFloatIfChanged(p, "moy",   cfg.magOffset[1]);
  ok &= putFloatIfChanged(p, "moz",   cfg.magOffset[2]);
  ok &= putFloatIfChanged(p, "msx",   cfg.magScale[0]);
  ok &= putFloatIfChanged(p, "msy",   cfg.magScale[1]);
  ok &= putFloatIfChanged(p, "msz",   cfg.magScale[2]);
  ok &= putFloatIfChanged(p, "m_dec", cfg.magDeclDeg);
  ok &= putFloatIfChanged(p, "m_bld", cfg.magBlendRate);
  ok &= putUCharIfChanged(p, "m_ori", cfg.magOrient);

  for (int i = 0; i < RX_NUM_CH; ++i) {
    char kl[8], km[8], kh[8];
    snprintf(kl, sizeof(kl), "rl%d", i);
    snprintf(km, sizeof(km), "rm%d", i);
    snprintf(kh, sizeof(kh), "rh%d", i);
    ok &= putUShortIfChanged(p, kl, cfg.rcLo[i]);
    ok &= putUShortIfChanged(p, km, cfg.rcMid[i]);
    ok &= putUShortIfChanged(p, kh, cfg.rcHi[i]);
  }
  ok &= putUShortIfChanged(p, "st_lo",  cfg.rcStickLowUs);
  ok &= putUCharIfChanged(p,  "rc_map", cfg.rcMap);
  ok &= putUCharIfChanged(p,  "sb_inv", cfg.sbusInvert);

  for (int i = 0; i < 3; ++i) {
    char ki[8], kr[8];
    snprintf(ki, sizeof(ki), "is%d", i);
    snprintf(kr, sizeof(kr), "rs%d", i);
    ok &= putFloatIfChanged(p, ki, cfg.imuSign[i]);
    ok &= putFloatIfChanged(p, kr, cfg.rcSign[i]);
  }
  ok &= putUShortIfChanged(p, "bb_hz", cfg.bbHz);

  ok &= putFloatIfChanged(p, "pos_p", cfg.posP);
  ok &= putFloatIfChanged(p, "pv_p",  cfg.posVelP);
  ok &= putFloatIfChanged(p, "pv_i",  cfg.posVelI);
  ok &= putFloatIfChanged(p, "pv_d",  cfg.posVelD);
  ok &= putFloatIfChanged(p, "pm_t",  cfg.posMaxTiltDeg);
  ok &= putFloatIfChanged(p, "rth_sp", cfg.rthSpeedMs);
  ok &= putUCharIfChanged(p, "gp_s",  cfg.gpsMinSats);
  ok &= putFloatIfChanged(p, "gp_h",  cfg.gpsMaxHdop);

  if (p.getUInt("ver", 0) != NVS_SCHEMA_VER) {
    ok &= (p.putUInt("ver", NVS_SCHEMA_VER) > 0);
  }
  p.end();
  return ok;
}

void fcStorageClear() {
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.clear();
    p.end();
  }
}

void fcStorageSetBootEscCal(bool enable) {
  const uint8_t target = enable ? 1 : 0;
  Preferences p;
  if (!p.begin(NVS_NS, true)) return;
  const uint8_t cur = p.getUChar("esc_b", 0);
  p.end();
  if (cur == target) return;
  if (p.begin(NVS_NS, false)) {
    p.putUChar("esc_b", target);
    p.end();
  }
}

bool fcStorageConsumeBootEscCal() {
  Preferences p;
  if (!p.begin(NVS_NS, true)) return false;
  const uint8_t flag = p.getUChar("esc_b", 0);
  p.end();
  if (flag != 1) return false;
  if (p.begin(NVS_NS, false)) {
    p.putUChar("esc_b", 0);
    p.end();
  }
  return true;
}

bool fcStorageIsBootEscCalArmed() {
  Preferences p;
  if (!p.begin(NVS_NS, true)) return false;
  const uint8_t flag = p.getUChar("esc_b", 0);
  p.end();
  return (flag == 1);
}

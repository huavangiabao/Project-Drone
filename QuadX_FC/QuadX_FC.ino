// ============================================================================
// QuadX_FC - Flight Controller ESP32-S3
// - PID 2 vong (Outer Angle -> Inner Rate + Yaw Heading Hold) + TPA
// - I2C0 (GPIO1 SDA / GPIO2 SCL, Mutex 400kHz): MPU6050 (0x68) + QMC5883P + BMP280
// - GPS NEO-6M UART1 (GPIO16 RX / GPIO15 TX @ 9600)
// - RX MC7RE V2 SBUS UART2 (GPIO17 RX @ 100000 8E2, dao cuc phan cung)
// - 4 ESC QuadX PWM 400Hz (GPIO7 FL CW, GPIO12 FR CCW, GPIO6 BL CCW, GPIO13 BR CW)
// - OLED 0.96" 128x64 Wire1 (GPIO9 SDA / GPIO8 SCL) + 3 Nut Menu (GPIO4/5/21)
// - LED RGB WS2812 onboard (GPIO48)
// - Hieu chuan Gyro, Mat phang, La ban luu vao Flash qua NVS (Preferences)
// ============================================================================
#include <Arduino.h>
#include "config.h"
#include "fc_types.h"
#include "fc_storage.h"
#include "fc_control.h"
#include "fc_system.h"

static uint32_t g_lastLoopUs = 0;
static uint32_t g_nextLoopUs = 0;

void setup() {
  MON_SERIAL.begin(SERIAL_BAUD_RATE);
  if (fcStorageConsumeBootEscCal()) {
    fcControlRunBootEscCal(MON_SERIAL);
  } else {
    fcControlPreInitSafeEsc();
  }
  delay(300);

  MON_SERIAL.println("\n====================================================");
  MON_SERIAL.println("  QuadX_FC (ESP32-S3) - 400Hz PID 2-Loop + TPA");
  MON_SERIAL.println("  [AN TOAN] LUON THAO CANH KHI TEST TREN BAN!");
  MON_SERIAL.println("====================================================");

  fcSystemInitEarlyOled(MON_SERIAL);

  FcConfig cfg;
  if (!fcStorageLoad(cfg)) {
    MON_SERIAL.println("[NVS] Chua co du lieu -> Dung thong so mac dinh (can Calib & luu NVS).");
  } else {
    MON_SERIAL.printf("[NVS] Da tai tu Flash | Gyro=%s Level=%s Mag=%s\n",
                      cfg.gyroCalValid ? "OK" : "Chua",
                      cfg.levelCalValid ? "OK" : "Chua",
                      cfg.magCalValid ? "OK" : "Chua");
  }

  fcControlInit(cfg, MON_SERIAL);
  fcSystemStart(MON_SERIAL);

  g_lastLoopUs = micros();
  g_nextLoopUs = g_lastLoopUs + LOOP_PERIOD_US;
}

void loop() {
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - g_nextLoopUs) < 0) return;

  uint32_t dtUs = nowUs - g_lastLoopUs;
  if (dtUs < 500UL) dtUs = LOOP_PERIOD_US;
  if (dtUs > 20000UL) dtUs = 20000UL;
  const float dt = (float)dtUs * 1e-6f;

  g_lastLoopUs = nowUs;
  g_nextLoopUs += LOOP_PERIOD_US;
  if ((int32_t)(nowUs - g_nextLoopUs) >= 0) {
    g_nextLoopUs = nowUs + LOOP_PERIOD_US;
  }

  fcControlStep(nowUs, dt);
}

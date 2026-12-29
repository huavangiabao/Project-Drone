#pragma once
#include <Arduino.h>

// ============================================================================
// QuadX_FC - Cau hinh phan cung & hang so an toan (ESP32-S3)
// ============================================================================

// Cong Serial debug & CLI (UART0 qua chip USB-UART o 115200 baud)
// Trong Arduino IDE: Tools -> USB CDC On Boot: Disabled
#define MON_SERIAL              Serial
#define SERIAL_BAUD_RATE        115200

// ----------------------------------------------------------------------------
// 0. WI-FI ACCESS POINT & WEB UI
// ----------------------------------------------------------------------------
#define FC_AP_SSID              "QuadX-FC-S3"
#define FC_AP_PASS              "12345678"
#define FC_HTTP_PORT            80
#define ESC_TEST_MAX_US         1550    // Gioi han an toan khi thu motor tren ban
#define ESC_TEST_TIMEOUT_MS     3000UL  // Tu tat motor sau 3s neu mat lenh giu

// ----------------------------------------------------------------------------
// 1. I2C0 CHUNG (Wire @ 400 kHz + Mutex): MPU6050 + QMC5883P + BMP280 (3V3)
// ----------------------------------------------------------------------------
#define I2C0_SDA_PIN            1       // SDA chung
#define I2C0_SCL_PIN            2       // SCL chung
#define I2C0_FREQ_HZ            400000  // 400 kHz Fast Mode
#define MPU6050_I2C_ADDR        0x68    // AD0 -> GND (tu fallback 0x69 neu AD0=VCC)
#define QMC5883P_I2C_ADDR       0x2C
#define BMP280_I2C_ADDR_PRIMARY 0x76
#define BMP280_I2C_ADDR_ALT     0x77
#define SEA_LEVEL_PRESSURE_HPA  1013.25f

// ----------------------------------------------------------------------------
// 2. GPS NEO-6M (UART1 @ 9600 baud, dau cheo)
// ----------------------------------------------------------------------------
#define GPS_RX_PIN              16      // ESP32 RX <- GPS TX
#define GPS_TX_PIN              15      // ESP32 TX -> GPS RX
#define GPS_BAUD_RATE           9600

// ----------------------------------------------------------------------------
// 3. RX MC7RE V2 (SBUS tren UART2 @ 100000 baud, 8E2, dao cuc phan cung)
// ----------------------------------------------------------------------------
#define RX_SBUS_PIN             17      // Nhan tin hieu SBUS vao GPIO17
#define RX_SBUS_INVERT          1       // 1 = Dao cuc phan cung ben trong UART2 ESP32-S3
#define RX_NUM_CH               6       // 6 kenh dieu khien chinh: R, P, T, Y, CH5(Mode/Aux), CH6(ARM)
#define RX_TIMEOUT_US           250000UL
#define RX_MIN_VALID_US         800
#define RX_MAX_VALID_US         2200

// ----------------------------------------------------------------------------
// 4. 4 ESC QuadX (PWM 400 Hz, 1000..2000 us)
//    FL/BR quay CW, FR/BL quay CCW
// ----------------------------------------------------------------------------
#define ESC_FL_PIN              7       // Truoc Trai (CW)
#define ESC_FR_PIN              12      // Truoc Phai (CCW)
#define ESC_BL_PIN              6       // Sau Trai (CCW)
#define ESC_BR_PIN              13      // Sau Phai (CW)

#define ESC_PWM_FREQ_HZ         400
#define ESC_PWM_RES_BITS        14
#define ESC_MIN_US              1000
#define ESC_MAX_US              2000
#define ESC_ARM_IDLE_US         1050    // Ga cam chung toi thieu khi ARM
#define ESC_CAL_BOOT_HIGH_MS    3500UL  // Thoi gian giu MAX (2000us) khi Boot Calib ESC
#define ESC_CAL_BOOT_LOW_MS     3000UL  // Thoi gian giu MIN (1000us) khi Boot Calib ESC
#define ESC_CAL_LIVE_HIGH_MS    8000UL  // Thoi gian cho cam pin o Auto ESC Cal tren Web
#define ESC_CAL_LIVE_LOW_MS     3500UL  // Thoi gian giu MIN o Auto ESC Cal tren Web

// ----------------------------------------------------------------------------
// 5. OLED 0.96" 128x64 (Wire1 rieng @ 400 kHz, nguon 3V3 - KHONG dung 5V)
// ----------------------------------------------------------------------------
#define OLED_SDA_PIN            9       // Wire1 SDA
#define OLED_SCL_PIN            8       // Wire1 SCL
#define OLED_I2C_FREQ_HZ        400000
#define OLED_I2C_ADDR           0x3C    // Tu fallback sang 0x3D neu can
#define OLED_COL_OFFSET         0       // 0 cho SSD1306 0.96"; doi 2 neu dung SH1106 1.3"

// ----------------------------------------------------------------------------
// 6. 3 NUT NHAN MENU CALIBRATION (INPUT_PULLUP, chan con lai noi GND)
// ----------------------------------------------------------------------------
#define BTN_UP_PIN              4       // UP / Trang truoc / Huy calib
#define BTN_DOWN_PIN            5       // DOWN / Trang sau
#define BTN_OK_PIN              21      // OK / Mo Menu / Chon muc

// ----------------------------------------------------------------------------
// 7. LED RGB WS2812 ONBOARD
// ----------------------------------------------------------------------------
#define FC_RGB_LED_PIN          48      // WS2812 onboard ESP32-S3
#define FC_RGB_BRIGHTNESS       45      // Do sang an toan (0..255)

// ----------------------------------------------------------------------------
// 7B. DEN BAO HIEU NGOAI (DINH HUONG TRUOC/SAU + STROBE/BEACON)
//     GPIO 10, 11, 14 tren ESP32-S3 an toan (khong dung Strapping/USB/Flash).
//     Ho tro cam thang LED don 3mm/5mm (+ dien tro han dong <15mA) hoac qua MOSFET.
// ----------------------------------------------------------------------------
#define EXT_LED_FRONT_PIN       10      // Den dinh huong Truoc (Trang/Xanh)
#define EXT_LED_REAR_PIN        11      // Den dinh huong Sau (Do)
#define EXT_LED_STROBE_PIN      14      // Den Strobe / Beacon chong va cham
#define EXT_LED_ACTIVE_LOW      0       // 0 = HIGH sang (Anode -> Tro -> GPIO, Cathode -> GND)

// ----------------------------------------------------------------------------
// 8. VONG LAP BAY 400 Hz & NGUONG AN TOAN
// ----------------------------------------------------------------------------
#define LOOP_PERIOD_US          2500UL  // 2500 us = 400 Hz tren Core 1
#define ARM_MAX_TILT_DEG        25.0f   // Khoa ARM neu nghieng qua 25 do
#define I_TERM_MIN_THR_US       1200    // Chi tich luy I-term khi gan muc cat canh

// Dau truc mac dinh (co the chinh & luu qua NVS)
#define ROLL_IMU_SIGN           1.0f
#define PITCH_IMU_SIGN         -1.0f    // Nose-Up (+)
#define YAW_IMU_SIGN           -1.0f    // +CW theo chieu la ban
#define MAG_DEFAULT_ORIENT      8       // Dao Y 0 deg (QMC5883P mat ngua, +Y sang phai)
#define ROLL_RC_SIGN            1.0f
#define PITCH_RC_SIGN          -1.0f
#define YAW_RC_SIGN             1.0f

// Thoi gian cac buoc Calib
#define MAG_CAL_DURATION_MS     30000UL // 30s xoay la ban 3D (10s/truc)
#define GYRO_CAL_SAMPLES        400     // 400 mau @ 400Hz (~1.0s)
#define LEVEL_CAL_SAMPLES       250     // 250 mau @ 400Hz (~0.625s)

// ============================================================================
// LED_Test - Chuong trinh kiem tra rieng 3 kenh den ngoai cho ESP32-S3
// - Mo bang Arduino IDE hoac PlatformIO de nap doc lap (khong chay motor/ESC).
// - Mac dinh tu dong bat lan luot tung kenh de kiem tra dau day (Am chung - Duong rieng):
//     GPIO 10 = Den Truoc (FRONT)
//     GPIO 11 = Den Sau   (REAR)
//     GPIO 14 = Den Strobe / Beacon (STROBE)
//     GPIO 48 = LED RGB onboard (hien thi buoc dang test de biet code da chay)
// ============================================================================
#include <Arduino.h>
#include <driver/gpio.h>

#define TEST_FRONT_PIN    10
#define TEST_REAR_PIN     11
#define TEST_STROBE_PIN   14
#define TEST_RGB_PIN      48
#define TEST_ACTIVE_LOW   0   // 0 = HIGH sang (Am chung GND, Duong vao GPIO)

enum TestMode : uint8_t {
  MODE_AUTO = 0,
  MODE_HOLD_FRONT,
  MODE_HOLD_REAR,
  MODE_HOLD_STROBE,
  MODE_HOLD_ALL,
  MODE_OFF
};

static TestMode g_mode = MODE_AUTO;

static void writeLed(uint8_t pin, bool on) {
  const uint8_t lvl = (TEST_ACTIVE_LOW != 0) ? (on ? LOW : HIGH) : (on ? HIGH : LOW);
  digitalWrite(pin, lvl);
}

static void setAll(bool frontOn, bool rearOn, bool strobeOn) {
  writeLed(TEST_FRONT_PIN,  frontOn);
  writeLed(TEST_REAR_PIN,   rearOn);
  writeLed(TEST_STROBE_PIN, strobeOn);
}

static void setRgb(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(TEST_RGB_PIN, r, g, b);
#else
  neopixelWrite(TEST_RGB_PIN, r, g, b);
#endif
}

static void printHelp() {
  Serial.println(F("\n=== LED_TEST ESP32-S3 (115200 baud) ==="));
  Serial.println(F("  auto : Tu dong test lan luot GPIO 10 -> 11 -> 14 -> Ca 3"));
  Serial.println(F("  1    : Giu sang rieng GPIO 10 (Truoc)"));
  Serial.println(F("  2    : Giu sang rieng GPIO 11 (Sau)"));
  Serial.println(F("  3    : Giu sang rieng GPIO 14 (Strobe)"));
  Serial.println(F("  a    : Giu sang CA 3 kenh cung luc"));
  Serial.println(F("  0    : Tat ca 3 kenh"));
}

static void pollSerial() {
  static String line;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line.trim();
      line.toLowerCase();
      if (line == "1") {
        g_mode = MODE_HOLD_FRONT;
        setAll(true, false, false);
        setRgb(0, 40, 40);
        Serial.println("[HOLD] GPIO 10 (FRONT) = ON");
      } else if (line == "2") {
        g_mode = MODE_HOLD_REAR;
        setAll(false, true, false);
        setRgb(45, 0, 0);
        Serial.println("[HOLD] GPIO 11 (REAR) = ON");
      } else if (line == "3") {
        g_mode = MODE_HOLD_STROBE;
        setAll(false, false, true);
        setRgb(35, 0, 45);
        Serial.println("[HOLD] GPIO 14 (STROBE) = ON");
      } else if (line == "a" || line == "all") {
        g_mode = MODE_HOLD_ALL;
        setAll(true, true, true);
        setRgb(0, 45, 0);
        Serial.println("[HOLD] CA 3 KENH (10, 11, 14) = ON");
      } else if (line == "0" || line == "off") {
        g_mode = MODE_OFF;
        setAll(false, false, false);
        setRgb(0, 0, 0);
        Serial.println("[HOLD] TAT CA 3 KENH");
      } else if (line == "auto") {
        g_mode = MODE_AUTO;
        Serial.println("[MODE] AUTO LOOP");
      } else if (line.length() > 0) {
        printHelp();
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.begin(115200);

  const uint8_t pins[3] = { TEST_FRONT_PIN, TEST_REAR_PIN, TEST_STROBE_PIN };
  for (int i = 0; i < 3; ++i) {
    pinMode(pins[i], OUTPUT);
    gpio_set_drive_capability((gpio_num_t)pins[i], GPIO_DRIVE_CAP_3);
  }
  setAll(false, false, false);

  delay(400);
  printHelp();
}

void loop() {
  pollSerial();
  if (g_mode != MODE_AUTO) {
    delay(20);
    return;
  }

  static int lastStep = -1;
  const uint32_t t = millis() % 6500UL;
  int step = 0;
  if (t < 1500UL)      step = 0;  // 0.0 - 1.5s: Chi Truoc (GPIO 10)
  else if (t < 3000UL) step = 1;  // 1.5 - 3.0s: Chi Sau   (GPIO 11)
  else if (t < 4500UL) step = 2;  // 3.0 - 4.5s: Chi Strobe(GPIO 14)
  else                 step = 3;  // 4.5 - 6.5s: Ca 3 sang + Strobe chop kep

  if (step != lastStep) {
    lastStep = step;
    if (step == 0) {
      setAll(true, false, false);
      setRgb(0, 40, 40);  // Cyan = GPIO 10 (Truoc)
      Serial.println("[AUTO] Step 1: FRONT GPIO 10 = HIGH");
    } else if (step == 1) {
      setAll(false, true, false);
      setRgb(45, 0, 0);   // Do = GPIO 11 (Sau)
      Serial.println("[AUTO] Step 2: REAR GPIO 11 = HIGH");
    } else if (step == 2) {
      setAll(false, false, true);
      setRgb(35, 0, 45);  // Tim = GPIO 14 (Strobe)
      Serial.println("[AUTO] Step 3: STROBE GPIO 14 = HIGH");
    } else {
      setRgb(0, 45, 0);   // Xanh la = Mo phong dang bay
      Serial.println("[AUTO] Step 4: FRONT + REAR ON, STROBE DOUBLE FLASH");
    }
  }

  if (step == 3) {
    const uint32_t p = (t - 4500UL) % 1000UL;
    const bool strobe = (p < 90UL) || (p >= 190UL && p < 280UL);
    setAll(true, true, strobe);
  }

  delay(10);
}

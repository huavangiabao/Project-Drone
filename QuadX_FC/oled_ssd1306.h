#pragma once
#include <Arduino.h>
#include <Wire.h>

// Driver OLED 0.96" 128x64 I2C (SSD1306 / SH1106) khong can thu vien ngoai.
// Chay tren Core 0 qua Wire1 (GPIO9 SDA / GPIO8 SCL).
class OledSsd1306 {
public:
  bool begin(TwoWire &bus, Stream &logOut, uint8_t addr = 0x3C, uint8_t colOffset = 0);
  bool isReady() const { return initialized_; }

  void clear();
  void setPixel(int16_t x, int16_t y, bool on = true);
  void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on = true);
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on = true);
  void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, bool on = true);
  void drawCircle(int16_t xc, int16_t yc, int16_t r, bool on = true);
  void drawHeader(const char *txt);
  void drawProgressBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t pct);
  void drawChar(int16_t x, int16_t y, char c, uint8_t scale = 1, bool on = true);
  void drawText(int16_t x, int16_t y, const char *txt, uint8_t scale = 1, bool on = true);
  void drawTextF(int16_t x, int16_t y, uint8_t scale, bool on, const char *fmt, ...);
  bool display();

private:
  bool sendCmd(uint8_t cmd);
  bool sendCmdList(const uint8_t *cmds, size_t len);

  TwoWire *bus_         = nullptr;
  uint8_t  addr_        = 0x3C;
  uint8_t  colOffset_   = 0;
  bool     initialized_ = false;
  uint8_t  buf_[1024]   = {0};
};

#include "i2c_helpers.h"

bool i2cWriteByte(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t val) {
  bus.beginTransmission(addr);
  bus.write(reg);
  bus.write(val);
  return (bus.endTransmission(true) == 0);
}

bool i2cReadByte(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t &val) {
  return i2cReadBytes(bus, addr, reg, &val, 1);
}

bool i2cReadBytes(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  if (len == 0 || buf == nullptr) return false;

  bus.beginTransmission(addr);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) {
    return false;
  }

  size_t received = bus.requestFrom((uint8_t)addr, (uint8_t)len);
  if (received != len) {
    while (bus.available()) {
      (void)bus.read();
    }
    return false;
  }

  for (size_t i = 0; i < len; ++i) {
    buf[i] = (uint8_t)bus.read();
  }
  return true;
}

bool i2cProbeAddress(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission(true) == 0);
}

static const char *identifyI2cAddr(uint8_t addr) {
  switch (addr) {
    case 0x68: return "MPU6050 (AD0=GND)";
    case 0x69: return "MPU6050 (AD0=VCC)";
    case 0x2C: return "QMC5883P (La ban)";
    case 0x0D: return "QMC5883L (KHAC QMC5883P!)";
    case 0x1E: return "HMC5883L (KHAC QMC5883P!)";
    case 0x76: return "BMP280 / BME280 (SDO=GND)";
    case 0x77: return "BMP280 / BME280 (SDO=VCC)";
    case 0x3C:
    case 0x3D: return "OLED SSD1306 / SH1106";
    default:   return "Thiet bi I2C khac";
  }
}

uint8_t i2cScanBus(TwoWire &bus, Stream &out, const char *busName, int sdaPin, int sclPin,
                   uint8_t *foundAddrs, size_t maxAddrs) {
  out.printf("[I2C SCAN] %s (SDA=GPIO%d, SCL=GPIO%d):\n", busName, sdaPin, sclPin);
  uint8_t count = 0;
  for (uint8_t addr = 0x03; addr <= 0x77; ++addr) {
    if (i2cProbeAddress(bus, addr)) {
      out.printf("  -> 0x%02X (%s)\n", addr, identifyI2cAddr(addr));
      if (foundAddrs != nullptr && count < maxAddrs) {
        foundAddrs[count] = addr;
      }
      ++count;
    }
  }
  if (count == 0) {
    out.println("  -> Khong tim thay thiet bi nao! Kiem tra nguon 3V3 & day SDA/SCL.");
  }
  return count;
}

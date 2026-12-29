#pragma once
#include <Arduino.h>
#include <Wire.h>

bool i2cWriteByte(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t val);
bool i2cReadByte(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t &val);
bool i2cReadBytes(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len);
bool i2cProbeAddress(TwoWire &bus, uint8_t addr);
uint8_t i2cScanBus(TwoWire &bus, Stream &out, const char *busName, int sdaPin, int sclPin,
                   uint8_t *foundAddrs = nullptr, size_t maxAddrs = 0);

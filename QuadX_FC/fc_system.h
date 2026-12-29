#pragma once
#include <Arduino.h>

// Khoi tao OLED (Wire1), 3 nut Menu, I2C0 (QMC5883P + BMP280), GPS UART1, LED RGB & Serial CLI
void fcSystemInitEarlyOled(Stream &logOut);
void fcSystemStart(Stream &logOut);

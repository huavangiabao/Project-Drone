#pragma once
#include <Arduino.h>
#include "fc_types.h"

// Luu & doc cau hinh PID, TPA, RC va du lieu hieu chuan (Gyro, Mat phang, La ban) trong NVS Flash
bool fcStorageLoad(FcConfig &cfg);
bool fcStorageSave(const FcConfig &cfg);
void fcStorageClear();

// Co hen 1 lan tu calib ESC (2000us -> 1000us) ngay luc cam pin
void fcStorageSetBootEscCal(bool enable);
bool fcStorageConsumeBootEscCal();
bool fcStorageIsBootEscCalArmed();

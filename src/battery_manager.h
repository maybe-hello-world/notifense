#pragma once

#include <stdint.h>

namespace batteryManager {

void begin();
float readVoltage();
float lastVoltage();
uint8_t estimatePercentage(float voltage);
uint8_t readPercentage();
bool isCharging();
bool isUsbPowered();
void reportStatus();

} // namespace batteryManager

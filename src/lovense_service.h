#pragma once

#include <stdint.h>

#include <bluefruit.h>

namespace lovenseService {

// Set to false to revert advertised name to "Notifense" and disable Lovense
// Remote BLE service registration.
constexpr bool ENABLE_LOVENSE_EMULATION = true;
constexpr char ADVERTISED_NAME[] = "LVS-S35";

// ScanResponse budget: 18 B (128-bit service UUID) + (2 + nameLen) <= 31 B.
static_assert(
    18U + 2U + (sizeof(ADVERTISED_NAME) - 1U) <= 31U,
    "Lovense advertised name exceeds 31-byte BLE scan response budget"
);

bool begin();
bool addToScanResponse(BLEAdvertisingData &scanResponse);
const char *advertisedName();
void onConnect();
void onDisconnect();
void setCachedBatteryPercent(uint8_t percent);
void setLinkSecured(bool secured);

} // namespace lovenseService

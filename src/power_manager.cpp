#include "power_manager.h"

#include <Arduino.h>
#include <Adafruit_SPIFlash.h>

namespace powerManager {
namespace {

#if defined(EXTERNAL_FLASH_USE_QSPI)
Adafruit_FlashTransport_QSPI flashTransport;
#endif

void powerDownImu()
{
#ifdef PIN_LSM6DS3TR_C_POWER
    // Preload LOW before switching to output so the IMU never gets
    // accidentally powered during the transition.
    digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);

#ifdef PIN_LSM6DS3TR_C_INT1
    // The IMU is unpowered, so keep its interrupt line from floating.
    pinMode(PIN_LSM6DS3TR_C_INT1, INPUT_PULLDOWN);
#endif

    Serial.println(F("[POWER] Sense IMU powered off"));
#endif
}

void powerDownMicrophone()
{
#ifdef PIN_PDM_PWR
    // The Seeed PDM library uses HIGH = microphone powered,
    // LOW = microphone off.
    digitalWrite(PIN_PDM_PWR, LOW);
    pinMode(PIN_PDM_PWR, OUTPUT);
#endif

#ifdef PIN_PDM_CLK
    // Never drive a clock into an unpowered microphone.
    digitalWrite(PIN_PDM_CLK, LOW);
    pinMode(PIN_PDM_CLK, OUTPUT);
#endif

#ifdef PIN_PDM_DIN
    // Avoid a floating digital input.
    pinMode(PIN_PDM_DIN, INPUT_PULLDOWN);
#endif

    Serial.println(F("[POWER] Sense microphone powered off"));
}

bool powerDownExternalFlash()
{
#if defined(EXTERNAL_FLASH_USE_QSPI)
    // Bypass Adafruit_SPIFlash::begin() to avoid:
    // 1. P25Q16H JEDEC rejection leaving NRF_QSPI permanently active;
    // 2. Warm-reset DPD rejection (flash ignores 0x9F while already in DPD);
    // 3. Unbounded WIP status polling loops during setup().
    flashTransport.begin();

    // Deep Power-Down (0xB9) works on both GD25Q16C and P25Q16H.
    const bool dpdSent = flashTransport.runCommand(0xB9);
    delayMicroseconds(50);

    // Unconditionally uninitialize NRF_QSPI (applies Nordic Errata 122).
    flashTransport.end();

#ifdef PIN_QSPI_CS
    // Hold CS# cleanly HIGH after nrfx_qspi_uninit() releases QSPI PSEL so the
    // external flash remains in deep power-down without floating-pin leakage.
    digitalWrite(PIN_QSPI_CS, HIGH);
    pinMode(PIN_QSPI_CS, OUTPUT);
#endif

    if (dpdSent) {
        Serial.println(F("[POWER] External QSPI flash sent to deep power-down"));
    } else {
        Serial.println(
            F("[POWER] External QSPI disabled (flash already in DPD or offline)")
        );
    }
    return dpdSent;

#else
    Serial.println(F("[POWER] No external QSPI flash configured"));
    return true;
#endif
}

} // namespace

void begin()
{
    powerDownImu();
    powerDownMicrophone();
    powerDownExternalFlash();
}

} // namespace powerManager
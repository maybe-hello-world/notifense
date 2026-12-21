#include "battery_manager.h"

#include <atomic>

#include <Arduino.h>
#include <nrf_sdm.h>
#include <nrf_soc.h>

#include "crash_log.h"

namespace batteryManager {
namespace {

// The installed Seeed/Adafruit variant maps these Arduino pin numbers to the
// BQ25101 charger signals P0.13 (HICHG) and P0.17 (~CHG).
constexpr uint8_t CHARGING_CURRENT_PIN = 22;
constexpr uint8_t CHARGE_STATUS_PIN = 23;

constexpr uint8_t ADC_BITS = 12;
constexpr uint16_t ADC_LEVELS = 1U << ADC_BITS;
constexpr float ADC_REFERENCE_V = 3.6F;
constexpr float VBAT_DIVIDER_RATIO = 1510.0F / 510.0F;
constexpr uint8_t VOLTAGE_SAMPLE_COUNT = 4;
constexpr unsigned int VOLTAGE_SAMPLE_DELAY_US = 100;

struct ChargeCurvePoint {
    float voltage;
    uint8_t percentage;
};

// Approximation for the installed 1-cell LiPo. With SAADC acquisition set to
// 40 us (matching the ~338 kOhm Thevenin impedance of the 1M/510k divider),
// this board measures ~4.11 V at full BQ25101 termination (including divider
// and ADC/charger tolerance), so >= 4.10 V is treated as 100%.
constexpr ChargeCurvePoint CHARGE_CURVE[] = {
    {4.10F, 100},
    {4.06F, 90},
    {4.02F, 80},
    {3.95F, 70},
    {3.88F, 60},
    {3.84F, 50},
    {3.80F, 40},
    {3.77F, 30},
    {3.73F, 20},
    {3.69F, 10},
    {3.61F, 5},
    {3.30F, 0},
};

uint16_t lastRawReading = 0;
std::atomic<float> lastVoltageV(0.0F);

uint16_t readRawVoltage()
{
    uint32_t sampleTotal = 0;
    for (uint8_t sample = 0; sample < VOLTAGE_SAMPLE_COUNT; ++sample) {
        sampleTotal += analogRead(PIN_VBAT);
        if (sample + 1 < VOLTAGE_SAMPLE_COUNT) {
            delayMicroseconds(VOLTAGE_SAMPLE_DELAY_US);
        }
    }

    return static_cast<uint16_t>(sampleTotal / VOLTAGE_SAMPLE_COUNT);
}

} // namespace

void begin()
{
    // Leaving HICHG open selects the charger's low-current 50 mA mode.
    pinMode(CHARGING_CURRENT_PIN, INPUT);
    pinMode(CHARGE_STATUS_PIN, INPUT);

    pinMode(PIN_VBAT, INPUT);

    // Preload LOW before switching VBAT_ENABLE to OUTPUT so warm resets never
    // glitch it HIGH while charging (Seeed hardware constraint).
    digitalWrite(VBAT_ENABLE, LOW);
    pinMode(VBAT_ENABLE, OUTPUT);

    analogReference(AR_DEFAULT);
    analogReadResolution(ADC_BITS);
    // Adafruit's analogSampleTime() takes literal microseconds (3, 5, 10, 15,
    // 20, 40), NOT Nordic SAADC_CH_CONFIG_TACQ_* register enums (the 40 us
    // enum value is 5, which would select 5 us). 40 us eliminates the ~100 mV
    // settling under-read across the 1M/510k (~338 kOhm) VBAT voltage divider.
    analogSampleTime(40);

    (void)readVoltage();

    Serial.println(F("[BATTERY] Charger configured for 50 mA"));
    Serial.println(F("[BATTERY] Send B then Enter to report status"));
}

float readVoltage()
{
    lastRawReading = readRawVoltage();
    const float adcVoltage = (
        static_cast<float>(lastRawReading) * ADC_REFERENCE_V
    ) / ADC_LEVELS;

    const float voltage = adcVoltage * VBAT_DIVIDER_RATIO;
    lastVoltageV.store(voltage, std::memory_order_release);
    crashLog::setBatteryMillivolts(
        static_cast<uint16_t>(voltage * 1000.0F + 0.5F)
    );
    return voltage;
}

float lastVoltage()
{
    return lastVoltageV.load(std::memory_order_acquire);
}

uint8_t estimatePercentage(float voltage)
{
    if (voltage >= CHARGE_CURVE[0].voltage) {
        return 100;
    }

    constexpr size_t pointCount = sizeof(CHARGE_CURVE) / sizeof(CHARGE_CURVE[0]);
    for (size_t index = 1; index < pointCount; ++index) {
        const ChargeCurvePoint &upper = CHARGE_CURVE[index - 1];
        const ChargeCurvePoint &lower = CHARGE_CURVE[index];

        if (voltage >= lower.voltage) {
            const float position = (
                voltage - lower.voltage
            ) / (
                upper.voltage - lower.voltage
            );
            const float percentage = lower.percentage + position * (
                upper.percentage - lower.percentage
            );
            return static_cast<uint8_t>(percentage + 0.5F);
        }
    }

    return 0;
}

uint8_t readPercentage()
{
    return estimatePercentage(readVoltage());
}

bool isCharging()
{
    return digitalRead(CHARGE_STATUS_PIN) == LOW;
}

bool isUsbPowered()
{
    uint8_t sdEnabled = 0;
    (void)sd_softdevice_is_enabled(&sdEnabled);
    if (sdEnabled != 0) {
        uint32_t usbStatus = 0;
        if (sd_power_usbregstatus_get(&usbStatus) != NRF_SUCCESS) {
            // Fail safe: if SoftDevice cannot report USB state, treat VBUS as
            // present so charger-elevated VBAT does not pollute battery logs.
            return true;
        }
        return (usbStatus & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
    }

    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

void reportStatus()
{
    const float voltage = readVoltage();
    const uint8_t percentage = estimatePercentage(voltage);

    Serial.println();
    Serial.println(F("========== Battery status =========="));
    Serial.print(F("[BATTERY] Voltage: "));
    Serial.print(voltage, 3);
    Serial.println(F(" V"));
    Serial.print(F("[BATTERY] Estimated charge: "));
    Serial.print(percentage);
    Serial.println('%');
    Serial.print(F("[BATTERY] ADC: "));
    Serial.print(lastRawReading);
    Serial.print(F(" / "));
    Serial.println(ADC_LEVELS - 1);
    Serial.println(F("[BATTERY] Charging current: 50 mA"));
    Serial.print(F("[BATTERY] USB VBUS: "));
    Serial.println(isUsbPowered() ? F("present") : F("absent"));
    Serial.print(F("[BATTERY] Charger state: "));
    Serial.println(isCharging() ? F("charging") : F("not charging or full"));
    Serial.println(F("===================================="));
}

} // namespace batteryManager

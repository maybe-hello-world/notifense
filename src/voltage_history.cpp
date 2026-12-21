#include "voltage_history.h"

#include <Arduino.h>

#include "battery_manager.h"
#include "crash_log.h"
#include "haptic_manager.h"

namespace voltageHistory {
namespace {

constexpr unsigned long USB_POLL_INTERVAL_MS = 1000UL;
constexpr unsigned long HAPTIC_DEFER_RETRY_MS = 100UL;

// One voltage measurement every 15 minutes.
constexpr unsigned long SAMPLE_INTERVAL_MINUTES = 15UL;
constexpr unsigned long SAMPLE_INTERVAL_MS =
    SAMPLE_INTERVAL_MINUTES * 60UL * 1000UL;

// 576 * 15 minutes = 8640 minutes = 144 hours (6 days).
//
// Each sample is only 4 bytes, so this costs ~2.3 KB RAM.
constexpr size_t SAMPLE_CAPACITY = 576;
constexpr unsigned long HISTORY_HOURS =
    (SAMPLE_CAPACITY * SAMPLE_INTERVAL_MINUTES) / 60UL;

struct VoltageSample {
    uint16_t elapsedMinutes;
    uint16_t millivolts;
};

VoltageSample samples[SAMPLE_CAPACITY] = {};

size_t sampleHead = 0;
size_t sampleCount = 0;

unsigned long sessionStartedAt = 0;
unsigned long nextSampleAt = 0;
unsigned long nextUsbPollAt = 0;

bool batterySessionActive = false;
bool lastUsbPowered = true;
bool sampleDeferredForHaptic = false;

void clearSamples()
{
    sampleHead = 0;
    sampleCount = 0;
}

void addSample(unsigned long now)
{
    const float voltage = batteryManager::readVoltage();

    const unsigned long elapsedMs = now - sessionStartedAt;
    const unsigned long elapsedMinutes =
        elapsedMs / (60UL * 1000UL);

    VoltageSample &sample = samples[sampleHead];

    sample.elapsedMinutes = static_cast<uint16_t>(
        min(elapsedMinutes, 65535UL)
    );

    sample.millivolts = static_cast<uint16_t>(
        voltage * 1000.0F + 0.5F
    );

    sampleHead = (sampleHead + 1) % SAMPLE_CAPACITY;

    if (sampleCount < SAMPLE_CAPACITY) {
        ++sampleCount;
    }
}

void advanceSampleSchedule(unsigned long now)
{
    nextSampleAt += SAMPLE_INTERVAL_MS;
    while (static_cast<long>(now - nextSampleAt) >= 0) {
        nextSampleAt += SAMPLE_INTERVAL_MS;
    }
}

void startBatterySession(unsigned long now)
{
    clearSamples();

    batterySessionActive = true;
    sessionStartedAt = now;

    if (hapticManager::isActive()) {
        // Avoid sampling during LRA current sag; take the opening sample on
        // the next idle wake.
        sampleDeferredForHaptic = true;
        nextSampleAt = now;
        return;
    }

    sampleDeferredForHaptic = false;
    // Record the voltage immediately after USB disappears.
    addSample(now);
    nextSampleAt = now + SAMPLE_INTERVAL_MS;
}

} // namespace

void begin()
{
    const unsigned long now = millis();

    lastUsbPowered = batteryManager::isUsbPowered();
    nextUsbPollAt = now + USB_POLL_INTERVAL_MS;
    sampleDeferredForHaptic = false;

    if (!lastUsbPowered) {
        startBatterySession(now);
    }

    Serial.print(F("[VLOG] Battery-only voltage logger ready ("));
    Serial.print(SAMPLE_INTERVAL_MINUTES);
    Serial.print(F(" min interval, "));
    Serial.print(HISTORY_HOURS);
    Serial.println(F(" h history)"));
}

void update()
{
    const unsigned long now = millis();
    const bool usbPowered = batteryManager::isUsbPowered();

    if (usbPowered != lastUsbPowered) {
        lastUsbPowered = usbPowered;
        crashLog::recordEvent(
            crashLog::EventType::UsbStateChange,
            crashLog::TaskTag::Loop,
            usbPowered ? 1 : 0,
            0
        );

        if (usbPowered) {
            // Freeze the history. Do NOT measure after USB insertion:
            // charging immediately alters battery terminal voltage.
            batterySessionActive = false;
            sampleDeferredForHaptic = false;
        } else {
            // Every fresh USB disconnect begins a new experiment.
            startBatterySession(now);
        }
    }

    if (usbPowered) {
        if (static_cast<long>(now - nextUsbPollAt) >= 0) {
            nextUsbPollAt = now + USB_POLL_INTERVAL_MS;
        }
        return;
    }

    if (
        !batterySessionActive
        || static_cast<long>(now - nextSampleAt) < 0
    ) {
        return;
    }

    if (hapticManager::isActive()) {
        // Defer ADC reading until the 200 mA LRA is idle so sag does not
        // corrupt the discharge curve.
        sampleDeferredForHaptic = true;
        return;
    }

    sampleDeferredForHaptic = false;
    addSample(now);
    advanceSampleSchedule(now);
}

unsigned long nextWakeMs(unsigned long now)
{
    if (lastUsbPowered) {
        const long remaining = static_cast<long>(nextUsbPollAt - now);
        return remaining <= 0
            ? USB_POLL_INTERVAL_MS
            : static_cast<unsigned long>(remaining);
    }

    if (!batterySessionActive) {
        return SAMPLE_INTERVAL_MS;
    }

    if (sampleDeferredForHaptic) {
        return HAPTIC_DEFER_RETRY_MS;
    }

    const long remaining = static_cast<long>(nextSampleAt - now);
    return remaining <= 0 ? 0UL : static_cast<unsigned long>(remaining);
}

void report()
{
    Serial.println();
    Serial.println(F("========== Battery voltage history =========="));

    if (sampleCount == 0) {
        Serial.println(F("[VLOG] No battery-only samples recorded"));
        Serial.println(F("============================================="));
        return;
    }

    Serial.print(F("[VLOG] Samples: "));
    Serial.println(sampleCount);

    Serial.print(F("[VLOG] State: "));
    Serial.println(
        batterySessionActive
            ? F("currently running on battery")
            : F("frozen after USB connection")
    );

    if (sampleCount == SAMPLE_CAPACITY) {
        Serial.print(F("[VLOG] Buffer full; contains latest "));
        Serial.print(HISTORY_HOURS);
        Serial.println(F(" hours"));
    }

    Serial.println();
    Serial.println(F("elapsed_min,voltage_v"));

    const size_t oldestIndex =
        (sampleHead + SAMPLE_CAPACITY - sampleCount)
        % SAMPLE_CAPACITY;

    for (size_t i = 0; i < sampleCount; ++i) {
        if ((i & 0x0FU) == 0) {
            crashLog::feedWatchdogIfRunning();
        }

        const size_t index =
            (oldestIndex + i) % SAMPLE_CAPACITY;

        const VoltageSample &sample = samples[index];

        Serial.print(sample.elapsedMinutes);
        Serial.print(',');

        Serial.println(
            static_cast<float>(sample.millivolts) / 1000.0F,
            3
        );
    }

    crashLog::feedWatchdogIfRunning();

    if (sampleCount >= 2) {
        const VoltageSample &first =
            samples[oldestIndex];

        const size_t lastIndex =
            (oldestIndex + sampleCount - 1)
            % SAMPLE_CAPACITY;

        const VoltageSample &last =
            samples[lastIndex];

        Serial.println();
        Serial.print(F("[VLOG] Duration: "));
        Serial.print(
            static_cast<unsigned long>(last.elapsedMinutes)
            - first.elapsedMinutes
        );
        Serial.println(F(" min"));

        Serial.print(F("[VLOG] Voltage change: "));
        Serial.print(
            (
                static_cast<int32_t>(last.millivolts)
                - static_cast<int32_t>(first.millivolts)
            ) / 1000.0F,
            3
        );
        Serial.println(F(" V"));
    }

    Serial.println(F("============================================="));
}

} // namespace voltageHistory
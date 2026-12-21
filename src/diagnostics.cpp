#include "diagnostics.h"

#include <atomic>

#include <nrf_nvic.h>
#include <nrf_sdm.h>

#include "crash_log.h"

namespace diagnostics {
namespace {

constexpr uint32_t LED_MUTEX_SHORT_TIMEOUT_MS = 50;
constexpr uint32_t LED_MUTEX_BLINK_TIMEOUT_MS = 500;

bool optionalLedFeedbackEnabled = false;
SemaphoreHandle_t ledMutex = nullptr;
std::atomic<TaskHandle_t> loopTaskHandle(nullptr);

void writeLed(uint8_t pin, bool on)
{
    // The XIAO RGB LED channels are active-low.
    digitalWrite(pin, on ? LOW : HIGH);
}

bool feedbackEnabled(LedFeedback feedback)
{
    return feedback == LedFeedback::Essential || optionalLedFeedbackEnabled;
}

bool canUseLedMutex()
{
    return ledMutex != nullptr
        && !isInISR()
        && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

bool lockLeds(uint32_t timeoutMs)
{
    if (!canUseLedMutex()) {
        return false;
    }

    return xSemaphoreTake(ledMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void unlockLeds(bool locked)
{
    if (locked) {
        xSemaphoreGive(ledMutex);
    }
}

} // namespace

void initializeStatusLeds(bool optionalFeedbackEnabled)
{
    optionalLedFeedbackEnabled = optionalFeedbackEnabled;

    if (ledMutex == nullptr) {
        ledMutex = xSemaphoreCreateMutex();
    }

    // Preload the inactive level before switching the active-low pins to
    // outputs, avoiding a brief boot flash.
    writeLed(LED_RED, false);
    writeLed(LED_GREEN, false);
    writeLed(LED_BLUE, false);
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);
}

void bindLoopTask()
{
    loopTaskHandle.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
}

void wakeLoop()
{
    TaskHandle_t handle = loopTaskHandle.load(std::memory_order_acquire);
    if (handle == nullptr) {
        return;
    }

    if (__get_IPSR() != 0) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        xTaskNotifyFromISR(
            handle,
            1UL,
            eSetBits,
            &higherPriorityTaskWoken
        );
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    } else {
        xTaskNotify(handle, 1UL, eSetBits);
    }
}

bool serialReadyFor(size_t bytes)
{
    // Use Serial.dtr() instead of operator bool() so disconnected checks never
    // call yield() from higher-priority tasks or tight battery loops.
    return Serial.dtr() != 0
        && Serial.availableForWrite() >= static_cast<int>(bytes);
}

void setLed(uint8_t pin, bool on, LedFeedback feedback)
{
    const bool locked = lockLeds(LED_MUTEX_SHORT_TIMEOUT_MS);
    // Turning a channel off is never suppressed, so no stale LED can remain on.
    writeLed(pin, on && feedbackEnabled(feedback));
    unlockLeds(locked);
}

void turnLedsOff()
{
    const bool locked = lockLeds(LED_MUTEX_SHORT_TIMEOUT_MS);
    writeLed(LED_RED, false);
    writeLed(LED_GREEN, false);
    writeLed(LED_BLUE, false);
    unlockLeds(locked);
}

void blinkLed(
    uint8_t pin,
    uint8_t pulseCount,
    LedFeedback feedback,
    uint16_t onMs,
    uint16_t offMs
)
{
    if (pulseCount == 0 || !feedbackEnabled(feedback)) {
        return;
    }

    const bool locked = lockLeds(LED_MUTEX_BLINK_TIMEOUT_MS);
    for (uint8_t pulse = 0; pulse < pulseCount; ++pulse) {
        writeLed(pin, true);
        if (onMs > 0) {
            delay(onMs);
        }
        writeLed(pin, false);

        if (pulse + 1 < pulseCount && offMs > 0) {
            delay(offMs);
        }
    }
    unlockLeds(locked);
}

[[noreturn]] void fatalError(const __FlashStringHelper *message)
{
    crashLog::recordFatalError(message);
    crashLog::feedWatchdogIfRunning();

    Serial.print(F("[FATAL] "));
    Serial.println(message);
    Serial.flush();
    blinkLed(LED_RED, 1, LedFeedback::Essential);

    // Never trap forever in a no-reset-pin enclosure: let LED/serial settle,
    // reload WDT if running, and reset without markCleanReset() so repeated
    // failures increment into Safe Recovery Mode.
    delay(250);
    crashLog::feedWatchdogIfRunning();

    uint8_t sdEnabled = 0;
    (void)sd_softdevice_is_enabled(&sdEnabled);
    if (sdEnabled != 0) {
        (void)sd_nvic_SystemReset();
    }

    NVIC_SystemReset();
}

} // namespace diagnostics

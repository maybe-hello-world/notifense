#include "haptic_manager.h"

#include <atomic>

#include <Arduino.h>
#include <HapticDrivers.hpp>

#include "crash_log.h"
#include "diagnostics.h"

namespace hapticManager {
namespace {

constexpr int SENSOR_SDA_PIN = 4;
constexpr int SENSOR_SCL_PIN = 5;
constexpr unsigned long PLAYBACK_TIMEOUT_MS = 1000;
constexpr unsigned long STANDBY_RETRY_MS = 100;
constexpr uint32_t HAPTIC_MUTEX_TIMEOUT_MS = 200;
constexpr uint8_t I2C_RECOVERY_CLOCK_PULSES = 9;
constexpr uint8_t PROGRAMMATIC_STOP_EFFECT_ID = 118;
constexpr uint8_t EFFECT_QUEUE_CAPACITY = 32;

enum class HapticState : uint8_t {
    Standby,
    Playing,
    AwaitingStandby,
};

HapticDriver_DRV2605 haptic;
SemaphoreHandle_t hapticMutex = nullptr;
HapticState hapticState = HapticState::Standby;
std::atomic<bool> hapticNeedsService(false);
unsigned long playbackStartedAt = 0;
unsigned long lastStandbyAttemptAt = 0;
uint8_t activeEffectId = 0;
bool standbyFailureReported = false;

// ANCS callbacks and loop() run in different FreeRTOS tasks. These queue
// fields are always accessed while hapticMutex is held.
uint8_t effectQueue[EFFECT_QUEUE_CAPACITY] = {};
uint8_t effectQueueHead = 0;
uint8_t effectQueueTail = 0;
uint8_t queuedEffectCount = 0;

void recoverI2cBus()
{
    // If a reset or brownout interrupted an I2C transaction mid-byte, the
    // DRV2605L can hold SDA low. Clock SCL up to 9 times to release the bus
    // and emit a clean STOP before Wire/TWIM claims the pins.
    pinMode(SENSOR_SDA_PIN, INPUT_PULLUP);
    pinMode(SENSOR_SCL_PIN, INPUT_PULLUP);
    delayMicroseconds(10);

    if (digitalRead(SENSOR_SDA_PIN) == HIGH) {
        return;
    }

    Serial.println(F("[HAPTIC] SDA held low; running I2C bus recovery"));
    digitalWrite(SENSOR_SCL_PIN, HIGH);
    pinMode(SENSOR_SCL_PIN, OUTPUT);

    for (uint8_t pulse = 0; pulse < I2C_RECOVERY_CLOCK_PULSES; ++pulse) {
        digitalWrite(SENSOR_SCL_PIN, LOW);
        delayMicroseconds(5);
        digitalWrite(SENSOR_SCL_PIN, HIGH);
        delayMicroseconds(5);
        if (digitalRead(SENSOR_SDA_PIN) == HIGH) {
            break;
        }
    }

    // Generate a STOP condition (SDA rising while SCL is high).
    digitalWrite(SENSOR_SDA_PIN, LOW);
    pinMode(SENSOR_SDA_PIN, OUTPUT);
    delayMicroseconds(5);
    digitalWrite(SENSOR_SCL_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(SENSOR_SDA_PIN, HIGH);
    delayMicroseconds(5);

    pinMode(SENSOR_SDA_PIN, INPUT_PULLUP);
    pinMode(SENSOR_SCL_PIN, INPUT_PULLUP);

    if (digitalRead(SENSOR_SDA_PIN) == HIGH) {
        Serial.println(F("[HAPTIC] I2C bus recovered"));
    } else {
        Serial.println(F("[HAPTIC] I2C bus still held low after recovery"));
    }
}

void signalHapticError()
{
    diagnostics::blinkLed(
        LED_RED,
        1,
        diagnostics::LedFeedback::Essential
    );
}

void awaitStandby(unsigned long now)
{
    activeEffectId = 0;
    hapticState = HapticState::AwaitingStandby;
    crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), activeEffectId);
    hapticNeedsService.store(true, std::memory_order_release);
    lastStandbyAttemptAt = now - STANDBY_RETRY_MS;
}

bool startNextEffect(unsigned long now)
{
    if (queuedEffectCount == 0) {
        return true;
    }

    const uint8_t effectId = effectQueue[effectQueueHead];

    if (hapticState == HapticState::Standby) {
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cWake);
        if (!haptic.setMode(HapticMode::INTERNAL_TRIGGER)) {
            Serial.println(F("[HAPTIC] Could not leave standby"));
            crashLog::recordEvent(
                crashLog::EventType::HapticPlay,
                crashLog::TaskTag::Loop,
                effectId,
                0
            );
            awaitStandby(now);
            return false;
        }
    }

    Serial.print(F("[HAPTIC] Playing effect "));
    Serial.println(effectId);

    crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cPlay);
    if (!haptic.playEffect(effectId)) {
        Serial.println(F("[HAPTIC] Effect playback failed"));
        crashLog::recordEvent(
            crashLog::EventType::HapticPlay,
            crashLog::TaskTag::Loop,
            effectId,
            0
        );
        awaitStandby(now);
        return false;
    }

    effectQueueHead = (effectQueueHead + 1) % EFFECT_QUEUE_CAPACITY;
    --queuedEffectCount;
    playbackStartedAt = now;
    activeEffectId = effectId;
    standbyFailureReported = false;
    hapticState = HapticState::Playing;
    crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), activeEffectId);
    crashLog::recordEvent(
        crashLog::EventType::HapticPlay,
        crashLog::TaskTag::Loop,
        effectId,
        1
    );
    hapticNeedsService.store(true, std::memory_order_release);
    return true;
}

} // namespace

void begin()
{
    recoverI2cBus();

    Serial.print(F("[HAPTIC] Initializing DRV2605... "));
    if (!haptic.begin(
        Wire,
        DRV2605_SLAVE_ADDRESS,
        SENSOR_SDA_PIN,
        SENSOR_SCL_PIN
    )) {
        Serial.println(F("failed"));
        diagnostics::fatalError(F("DRV2605 initialization failed"));
    }

    hapticMutex = xSemaphoreCreateMutex();
    if (hapticMutex == nullptr) {
        Serial.println(F("failed"));
        diagnostics::fatalError(F("DRV2605 mutex initialization failed"));
    }

    if (!haptic.setActuatorType(HapticActuatorType::LRA)) {
        Serial.println(F("failed"));
        diagnostics::fatalError(F("DRV2605 LRA configuration failed"));
    }

    if (!haptic.setMode(HapticMode::STANDBY)) {
        Serial.println(F("failed"));
        diagnostics::fatalError(F("DRV2605 standby initialization failed"));
    }

    hapticState = HapticState::Standby;
    effectQueueHead = 0;
    effectQueueTail = 0;
    queuedEffectCount = 0;
    hapticNeedsService.store(false, std::memory_order_release);
    Serial.println(F("ready (LRA, standby)"));
}

void playEffect(uint8_t effectId)
{
    if (
        xSemaphoreTake(
            hapticMutex,
            pdMS_TO_TICKS(HAPTIC_MUTEX_TIMEOUT_MS)
        ) != pdTRUE
    ) {
        Serial.println(F("[HAPTIC] Could not lock the driver (timeout)"));
        signalHapticError();
        return;
    }

    if (queuedEffectCount >= EFFECT_QUEUE_CAPACITY) {
        xSemaphoreGive(hapticMutex);
        Serial.print(F("[HAPTIC] Effect queue full; dropping effect "));
        Serial.println(effectId);
        crashLog::recordEvent(
            crashLog::EventType::HapticQueueFull,
            crashLog::TaskTag::AncsCb,
            effectId
        );
        signalHapticError();
        return;
    }

    effectQueue[effectQueueTail] = effectId;
    effectQueueTail = (effectQueueTail + 1) % EFFECT_QUEUE_CAPACITY;
    ++queuedEffectCount;
    const uint8_t pendingEffectCount = queuedEffectCount;
    hapticNeedsService.store(true, std::memory_order_release);
    xSemaphoreGive(hapticMutex);

    crashLog::recordEvent(
        crashLog::EventType::HapticQueue,
        crashLog::TaskTag::AncsCb,
        effectId,
        pendingEffectCount
    );

    Serial.print(F("[HAPTIC] Queued effect "));
    Serial.print(effectId);
    Serial.print(F("; pending "));
    Serial.println(pendingEffectCount);
}

void update()
{
    if (!hapticNeedsService.load(std::memory_order_acquire)) {
        return;
    }

    if (xSemaphoreTake(hapticMutex, 0) != pdTRUE) {
        return;
    }

    const unsigned long now = millis();
    bool signalError = false;

    if (hapticState == HapticState::Playing) {
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cIsDone);
        if (haptic.isDone()) {
            const uint8_t finishedEffect = activeEffectId;
            const unsigned long elapsed = now - playbackStartedAt;
            activeEffectId = 0;
            crashLog::recordEvent(
                crashLog::EventType::HapticDone,
                crashLog::TaskTag::Loop,
                finishedEffect,
                elapsed
            );
            if (queuedEffectCount > 0) {
                if (!startNextEffect(now)) {
                    signalError = true;
                }
            } else {
                awaitStandby(now);
            }
        } else if (now - playbackStartedAt >= PLAYBACK_TIMEOUT_MS) {
            Serial.println(F("[HAPTIC] Playback timed out; stopping"));
            const uint8_t timedOutEffect = activeEffectId;
            if (activeEffectId != PROGRAMMATIC_STOP_EFFECT_ID) {
                signalError = true;
            }
            crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cStop);
            const bool stopped = haptic.stop();
            if (!stopped) {
                Serial.println(F("[HAPTIC] Stop command failed"));
                signalError = true;
            }
            crashLog::recordEvent(
                crashLog::EventType::HapticTimeout,
                crashLog::TaskTag::Loop,
                timedOutEffect,
                stopped ? 1 : 0
            );
            awaitStandby(now);
        }
    }

    if (
        hapticState == HapticState::AwaitingStandby
        && now - lastStandbyAttemptAt >= STANDBY_RETRY_MS
    ) {
        lastStandbyAttemptAt = now;
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cStandby);
        if (haptic.setMode(HapticMode::STANDBY)) {
            hapticState = HapticState::Standby;
            crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);
            standbyFailureReported = false;
            crashLog::recordEvent(
                crashLog::EventType::HapticStandby,
                crashLog::TaskTag::Loop,
                1
            );
            Serial.println(F("[HAPTIC] Standby"));
        } else if (!standbyFailureReported) {
            Serial.println(F("[HAPTIC] Standby command failed; retrying"));
            standbyFailureReported = true;
            crashLog::recordEvent(
                crashLog::EventType::HapticStandby,
                crashLog::TaskTag::Loop,
                0
            );
            signalError = true;
        }
    }

    if (hapticState == HapticState::Standby) {
        if (queuedEffectCount > 0) {
            if (!startNextEffect(now)) {
                signalError = true;
            }
        } else {
            hapticNeedsService.store(false, std::memory_order_release);
        }
    }

    xSemaphoreGive(hapticMutex);

    if (signalError) {
        signalHapticError();
    }
}

} // namespace hapticManager

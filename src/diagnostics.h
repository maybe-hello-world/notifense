#pragma once

#include <stddef.h>
#include <stdint.h>

#include <Arduino.h>

namespace diagnostics {

enum class LedFeedback : uint8_t {
    Optional,
    Essential,
};

void initializeStatusLeds(bool optionalFeedbackEnabled);
void bindLoopTask();
void wakeLoop();
bool serialReadyFor(size_t bytes);
void setLed(
    uint8_t pin,
    bool on,
    LedFeedback feedback = LedFeedback::Optional
);
void turnLedsOff();
void blinkLed(
    uint8_t pin,
    uint8_t pulseCount,
    LedFeedback feedback = LedFeedback::Optional,
    uint16_t onMs = 90,
    uint16_t offMs = 90
);
[[noreturn]] void fatalError(const __FlashStringHelper *message);

} // namespace diagnostics

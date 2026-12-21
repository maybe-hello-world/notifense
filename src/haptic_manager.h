#pragma once

#include <stdint.h>

namespace hapticManager {

enum class HapticPattern : uint8_t {
    Default = 0,
    Important,
    Gmail,
    Calendar,
    ChatGpt,
    Discord,
    Telegram,
    IncomingCall,
    MissedCall,
    Nudge,
};

void begin();
void loadSavedCalibration();
void playEffect(uint8_t effectId);
void playPattern(HapticPattern pattern);
void update();
bool isActive();
bool runCalibration();
unsigned long nextWakeMs(unsigned long now);

} // namespace hapticManager

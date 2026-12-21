#pragma once

namespace voltageHistory {

void begin();
void update();
void report();
unsigned long nextWakeMs(unsigned long now);

} // namespace voltageHistory
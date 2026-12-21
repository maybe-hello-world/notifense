#pragma once

namespace bleManager {

bool begin();
void update();
void clearBonds();
void retryAncsConnection();
unsigned long nextWakeMs(unsigned long now);

} // namespace bleManager

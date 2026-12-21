#include <Arduino.h>

#include "battery_manager.h"
#include "ble_manager.h"
#include "crash_log.h"
#include "diagnostics.h"
#include "haptic_manager.h"
#include "power_manager.h"
#include "voltage_history.h"

namespace {

constexpr uint32_t SERIAL_BAUD = 9600;
constexpr unsigned long USB_GRACE_WINDOW_MS = 2500;
constexpr unsigned long HEALTHY_UPTIME_MS = 10000;
constexpr unsigned long RECOVERY_LED_TOGGLE_MS = 750;
constexpr unsigned long MAX_LOOP_SLEEP_MS = 15000;
constexpr unsigned long USB_LOOP_SLEEP_MS = 50;
constexpr unsigned long PRE_HEALTHY_LOOP_SLEEP_MS = 100;
constexpr size_t SERIAL_COMMAND_CAPACITY = 5;
constexpr size_t MAX_SERIAL_BYTES_PER_TICK = 64;

enum class SerialCommandMode : uint8_t {
    Normal,
    GraceWindow,
    SafeRecovery,
};

char serialCommand[SERIAL_COMMAND_CAPACITY] = {};
size_t serialCommandLength = 0;
bool discardSerialCommand = false;
unsigned long loopStartedAt = 0;
bool bootMarkedHealthy = false;

// Essential LEDs (searching, an error, and low battery) remain enabled.
// Set this to true to restore all connection and notification feedback.
constexpr bool ENABLE_OPTIONAL_LED_FEEDBACK = false;

bool isUsbVbusPresentPreSd()
{
    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

void printSerialCommands()
{
    Serial.println(
        F("[SERIAL] Commands (require Enter): "
          "B=battery, "
          "V=voltage history, "
          "L=live log, "
          "D=dump crashes, "
          "X=clear crashes, "
          "C=clear bonds, "
          "R=retry BLE, "
          "P[1-123]=play haptic, "
          "N=nudge, "
          "K=calibrate LRA, "
          "U=UF2 bootloader, "
          "F=Serial DFU, "
          "H=help")
    );
}

void printSafeRecoveryCommands()
{
    Serial.println(
        F("[RECOVERY] Commands (require Enter): "
          "U=UF2 bootloader, "
          "F=Serial DFU, "
          "L=live log, "
          "R=clear failures & reboot, "
          "H=help")
    );
}

void printGraceWindowCommands()
{
    Serial.println(
        F("[BOOT] Grace commands (require Enter): "
          "U=UF2 bootloader, "
          "F=Serial DFU, "
          "L=live log, "
          "H=help")
    );
}

void printSafeRecoveryBanner(const __FlashStringHelper *reason)
{
    Serial.println();
    Serial.println(F("========== Notifense SAFE RECOVERY MODE =========="));
    Serial.print(F("[RECOVERY] Reason: "));
    Serial.println(reason);
    Serial.print(F("[RECOVERY] Consecutive boot failures: "));
    Serial.println(crashLog::consecutiveBootFailureCount());
    Serial.println(
        F("[RECOVERY] Peripherals, BLE, QSPI, and WDT start were skipped.")
    );
    Serial.println(
        F("[RECOVERY] USB CDC 1200-baud flashing remains active.")
    );
    printSafeRecoveryCommands();
    Serial.println(F("=================================================="));
}

void dispatchSerialCommand(SerialCommandMode mode)
{
    if (serialCommandLength == 0) {
        return;
    }

    if (mode == SerialCommandMode::Normal) {
        // P, P1 ... P123
        if (serialCommand[0] == 'p' || serialCommand[0] == 'P') {
            uint8_t effectId = 1;

            if (serialCommandLength > 1) {
                // Maximum valid command is P123.
                if (serialCommandLength > 4) {
                    return;
                }

                unsigned int parsedEffectId = 0;

                for (size_t i = 1; i < serialCommandLength; ++i) {
                    const char c = serialCommand[i];

                    if (c < '0' || c > '9') {
                        return;
                    }

                    parsedEffectId =
                        parsedEffectId * 10
                        + static_cast<unsigned int>(c - '0');
                }

                if (parsedEffectId < 1 || parsedEffectId > 123) {
                    Serial.println(F("[SERIAL] Haptic effect must be 1-123"));
                    return;
                }

                effectId = static_cast<uint8_t>(parsedEffectId);
            }

            Serial.print(F("[SERIAL] Playing test haptic effect "));
            Serial.println(effectId);
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'P',
                effectId
            );
            hapticManager::playEffect(effectId);
            return;
        }
    }

    // All other commands are exactly one character.
    if (serialCommandLength != 1) {
        return;
    }

    const char cmd = serialCommand[0];

    // Commands available in every mode (including pre-init grace & recovery).
    switch (cmd) {
        case 'u':
        case 'U':
            Serial.println(F("[BOOT] Entering UF2 bootloader (0x57)..."));
            crashLog::enterBootloader(crashLog::DFU_MAGIC_UF2);

        case 'f':
        case 'F':
            Serial.println(F("[BOOT] Entering Serial DFU bootloader (0x4E)..."));
            crashLog::enterBootloader(crashLog::DFU_MAGIC_SERIAL);

        case 'l':
        case 'L':
            crashLog::reportLiveStatus();
            return;

        case 'h':
        case 'H':
            if (mode == SerialCommandMode::SafeRecovery) {
                printSafeRecoveryCommands();
            } else if (mode == SerialCommandMode::GraceWindow) {
                printGraceWindowCommands();
            } else {
                printSerialCommands();
            }
            return;

        default:
            break;
    }

    if (mode == SerialCommandMode::GraceWindow) {
        return;
    }

    if (mode == SerialCommandMode::SafeRecovery) {
        if (cmd == 'r' || cmd == 'R') {
            Serial.println(
                F("[RECOVERY] Clearing failure count and rebooting...")
            );
            crashLog::cleanReboot();
        }
        return;
    }

    switch (cmd) {
        case 'b':
        case 'B':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'B'
            );
            batteryManager::reportStatus();
            break;

        case 'c':
        case 'C':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'C'
            );
            bleManager::clearBonds();
            break;

        case 'r':
        case 'R':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'R'
            );
            bleManager::retryAncsConnection();
            break;

        case 'v':
        case 'V':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'V'
            );
            voltageHistory::report();
            break;

        case 'n':
        case 'N':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'N'
            );
            Serial.println(F("[SERIAL] Playing nudge haptic pattern"));
            hapticManager::playPattern(hapticManager::HapticPattern::Nudge);
            break;

        case 'k':
        case 'K':
            crashLog::recordEvent(
                crashLog::EventType::SerialCommand,
                crashLog::TaskTag::Loop,
                'K'
            );
            Serial.println(F("[SERIAL] Running DRV2605L LRA calibration..."));
            (void)hapticManager::runCalibration();
            break;

        case 'd':
        case 'D':
            crashLog::dumpSavedReports();
            break;

        case 'x':
        case 'X':
            crashLog::clearSavedReports();
            break;

        default:
            break;
    }
}

void finishSerialCommand(SerialCommandMode mode)
{
    if (!discardSerialCommand && serialCommandLength > 0) {
        dispatchSerialCommand(mode);
    }

    serialCommandLength = 0;
    discardSerialCommand = false;
}

bool handleSerialCommands(SerialCommandMode mode)
{
    size_t bytesProcessed = 0;

    while (
        bytesProcessed < MAX_SERIAL_BYTES_PER_TICK
        && Serial.available() > 0
    ) {
        const int value = Serial.read();
        if (value < 0) {
            return false;
        }
        ++bytesProcessed;

        const char character = static_cast<char>(value);
        if (character == '\r' || character == '\n') {
            finishSerialCommand(mode);
            continue;
        }

        if (discardSerialCommand) {
            continue;
        }

        const bool printable = character >= ' ' && character <= '~';
        if (
            !printable
            || serialCommandLength + 1 >= SERIAL_COMMAND_CAPACITY
        ) {
            serialCommandLength = 0;
            discardSerialCommand = true;
            continue;
        }

        serialCommand[serialCommandLength++] = character;
    }

    return bytesProcessed >= MAX_SERIAL_BYTES_PER_TICK
        && Serial.available() > 0;
}

unsigned long computeLoopWaitMs(unsigned long now, bool moreSerialBytes)
{
    if (moreSerialBytes) {
        return 0;
    }

    // Clamp below WDT/4 so loop() always wakes in time to reload NRF_WDT.
    unsigned long waitMs = MAX_LOOP_SLEEP_MS;

    if (batteryManager::isUsbPowered()) {
        waitMs = min(waitMs, USB_LOOP_SLEEP_MS);
    }

    if (!bootMarkedHealthy) {
        waitMs = min(waitMs, PRE_HEALTHY_LOOP_SLEEP_MS);
    }

    waitMs = min(waitMs, hapticManager::nextWakeMs(now));
    waitMs = min(waitMs, bleManager::nextWakeMs(now));
    waitMs = min(waitMs, voltageHistory::nextWakeMs(now));
    return waitMs;
}

void runUsbGraceWindow()
{
    if (!isUsbVbusPresentPreSd()) {
        return;
    }

    // Guaranteed pre-init USB enumeration and recovery window whenever VBUS is
    // present, so 1200-baud DFU touch or U/F commands work even if later init
    // stages fail.
    crashLog::setLoopPhase(crashLog::LoopPhase::UsbGraceWindow);
    const unsigned long graceStartedAt = millis();
    while (millis() - graceStartedAt < USB_GRACE_WINDOW_MS) {
        crashLog::feedWatchdogIfRunning();
        handleSerialCommands(SerialCommandMode::GraceWindow);
        delay(10);
    }
}

[[noreturn]] void enterSafeRecoveryMode(const __FlashStringHelper *reason)
{
    crashLog::setLoopPhase(crashLog::LoopPhase::SafeRecovery);
    crashLog::recordEvent(
        crashLog::EventType::SafeRecovery,
        crashLog::TaskTag::Setup,
        crashLog::consecutiveBootFailureCount()
    );

    serialCommandLength = 0;
    discardSerialCommand = false;
    diagnostics::turnLedsOff();

    bool serialConnected = static_cast<bool>(Serial);
    if (serialConnected) {
        printSafeRecoveryBanner(reason);
    }

    bool showRed = true;
    unsigned long nextLedToggleAt = millis();

    while (true) {
        crashLog::feedWatchdogIfRunning();

        const bool nowConnected = static_cast<bool>(Serial);
        if (nowConnected && !serialConnected) {
            delay(50);
            printSafeRecoveryBanner(reason);
        }
        serialConnected = nowConnected;

        handleSerialCommands(SerialCommandMode::SafeRecovery);

        const unsigned long now = millis();
        if (static_cast<long>(now - nextLedToggleAt) >= 0) {
            nextLedToggleAt = now + RECOVERY_LED_TOGGLE_MS;
            diagnostics::setLed(
                LED_RED,
                showRed,
                diagnostics::LedFeedback::Essential
            );
            diagnostics::setLed(
                LED_BLUE,
                !showRed,
                diagnostics::LedFeedback::Essential
            );
            diagnostics::setLed(LED_GREEN, false);
            showRed = !showRed;
        }

        delay(20);
    }
}

} // namespace

void setup()
{
    crashLog::earlyInit();
    diagnostics::initializeStatusLeds(ENABLE_OPTIONAL_LED_FEEDBACK);
    diagnostics::bindLoopTask();

    Serial.begin(SERIAL_BAUD);
    runUsbGraceWindow();

    if (crashLog::isSafeRecoveryNeeded()) {
        enterSafeRecoveryMode(
            F("3 or more consecutive failed boots detected")
        );
    }

    Serial.println();
    Serial.println(F("========== Notifense ANCS v0 =========="));
    Serial.println(F("Adafruit Bluefruit + Nordic S140 SoftDevice"));
    Serial.println(F("ANCS notifications with DRV2605 haptic feedback"));
    printSerialCommands();
    diagnostics::blinkLed(LED_BLUE, 1);

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupBattery);
    batteryManager::begin();

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupHaptic);
    hapticManager::begin();

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupBle);
    if (!bleManager::begin()) {
        enterSafeRecoveryMode(F("BLE initialization failed"));
    }

    // Bluefruit must already be running before crashLog::begin(),
    // hapticManager::loadSavedCalibration(), and voltageHistory::begin(),
    // because they rely on SoftDevice APIs and InternalFS.
    crashLog::feedWatchdogIfRunning();
    crashLog::begin();

    crashLog::feedWatchdogIfRunning();
    hapticManager::loadSavedCalibration();

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupPower);
    powerManager::begin();

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupVoltageHistory);
    voltageHistory::begin();

    // Also fixes our delightful mystery-red-LED situation after all
    // third-party initialization is complete.
    diagnostics::turnLedsOff();

    crashLog::feedWatchdogIfRunning();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupDone);
    crashLog::markRunningAndStartWatchdog();

    loopStartedAt = millis();
    bootMarkedHealthy = false;
}

void loop()
{
    crashLog::feedWatchdog();

    if (!bootMarkedHealthy && millis() - loopStartedAt >= HEALTHY_UPTIME_MS) {
        bootMarkedHealthy = true;
        crashLog::markHealthy();
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::SerialCommand);
    const bool moreSerialBytes = handleSerialCommands(SerialCommandMode::Normal);

    crashLog::setLoopPhase(crashLog::LoopPhase::HapticUpdate);
    hapticManager::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::BleUpdate);
    bleManager::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::VoltageHistoryUpdate);
    voltageHistory::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::IdleDelay);
    const unsigned long waitMs = computeLoopWaitMs(millis(), moreSerialBytes);
    if (waitMs > 0) {
        const TickType_t waitTicks = pdMS_TO_TICKS(waitMs);
        if (waitTicks > 0) {
            uint32_t notifyBits = 0;
            xTaskNotifyWait(0, 0xFFFFFFFFUL, &notifyBits, waitTicks);
        }
    }
}

#ifdef USE_TINYUSB
extern "C" {

// Weak TinyUSB device callbacks are not defined by Adafruit_USBD_CDC /
// Adafruit_USBD_Device in this core; defining them here wakes loop() from
// tickless idle within <1 ms on USB arrival, mount, or disconnect.
void tud_cdc_rx_cb(uint8_t itf)
{
    (void)itf;
    diagnostics::wakeLoop();
}

void tud_mount_cb(void)
{
    diagnostics::wakeLoop();
}

void tud_umount_cb(void)
{
    diagnostics::wakeLoop();
}

} // extern "C"
#endif

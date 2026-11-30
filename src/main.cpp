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
constexpr unsigned long SERIAL_WAIT_MS = 2000;
constexpr size_t SERIAL_COMMAND_CAPACITY = 5;

char serialCommand[SERIAL_COMMAND_CAPACITY] = {};
size_t serialCommandLength = 0;
bool discardSerialCommand = false;

// Essential LEDs (searching, an error, and low battery) remain enabled.
// Set this to true to restore all connection and notification feedback.
constexpr bool ENABLE_OPTIONAL_LED_FEEDBACK = false;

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
          "H=help")
    );
}

void dispatchSerialCommand()
{
    if (serialCommandLength == 0) {
        return;
    }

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
                    parsedEffectId * 10 + static_cast<unsigned int>(c - '0');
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

    // All other commands are still exactly one character.
    if (serialCommandLength != 1) {
        return;
    }

    switch (serialCommand[0]) {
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

        case 'l':
        case 'L':
            crashLog::reportLiveStatus();
            break;

        case 'd':
        case 'D':
            crashLog::dumpSavedReports();
            break;

        case 'x':
        case 'X':
            crashLog::clearSavedReports();
            break;

        case 'h':
        case 'H':
            printSerialCommands();
            break;

        default:
            break;
    }
}

void finishSerialCommand()
{
    if (!discardSerialCommand && serialCommandLength > 0) {
        dispatchSerialCommand();
    }

    serialCommandLength = 0;
    discardSerialCommand = false;
}

void handleSerialCommands()
{
    while (Serial.available() > 0) {
        const int value = Serial.read();
        if (value < 0) {
            return;
        }

        const char character = static_cast<char>(value);
        if (character == '\r' || character == '\n') {
            finishSerialCommand();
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
}

} // namespace

void setup()
{
    crashLog::earlyInit();
    diagnostics::initializeStatusLeds(ENABLE_OPTIONAL_LED_FEEDBACK);

    Serial.begin(SERIAL_BAUD);
    const unsigned long serialWaitStartedAt = millis();
    while (!Serial && millis() - serialWaitStartedAt < SERIAL_WAIT_MS) {
        delay(10);
    }

    Serial.println();
    Serial.println(F("========== Notifense ANCS v0 =========="));
    Serial.println(F("Adafruit Bluefruit + Nordic S140 SoftDevice"));
    Serial.println(F("ANCS notifications with DRV2605 haptic feedback"));
    printSerialCommands();
    diagnostics::blinkLed(LED_BLUE, 1);

    crashLog::setLoopPhase(crashLog::LoopPhase::SetupBattery);
    batteryManager::begin();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupHaptic);
    hapticManager::begin();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupBle);
    bleManager::begin();

    // Bluefruit must already be running before crashLog::begin() and
    // voltageHistory::begin(), because both use SoftDevice APIs (and crashLog
    // persists previous crash snapshots via InternalFS).
    crashLog::begin();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupPower);
    powerManager::begin();
    crashLog::setLoopPhase(crashLog::LoopPhase::SetupVoltageHistory);
    voltageHistory::begin();

    // Also fixes our delightful mystery-red-LED situation after all
    // third-party initialization is complete.
    diagnostics::turnLedsOff();

    crashLog::setLoopPhase(crashLog::LoopPhase::SetupDone);
    crashLog::markRunningAndStartWatchdog();
}

void loop()
{
    crashLog::feedWatchdog();

    crashLog::setLoopPhase(crashLog::LoopPhase::SerialCommand);
    handleSerialCommands();

    crashLog::setLoopPhase(crashLog::LoopPhase::HapticUpdate);
    hapticManager::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::BleUpdate);
    bleManager::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::VoltageHistoryUpdate);
    voltageHistory::update();

    crashLog::setLoopPhase(crashLog::LoopPhase::IdleDelay);
    delay(100);
}

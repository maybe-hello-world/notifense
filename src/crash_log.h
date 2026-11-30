#pragma once

#include <stdint.h>

#include <Arduino.h>

namespace crashLog {

enum class LoopPhase : uint8_t {
    Unknown = 0,
    SetupStart,
    SetupBattery,
    SetupHaptic,
    SetupBle,
    SetupCrashLog,
    SetupPower,
    SetupVoltageHistory,
    SetupDone,
    IdleDelay,
    SerialCommand,
    HapticUpdate,
    HapticI2cWake,
    HapticI2cPlay,
    HapticI2cIsDone,
    HapticI2cStop,
    HapticI2cStandby,
    BleUpdate,
    BleBattRead,
    BleBattWrite,
    BleAncsDiscover,
    BleAncsEnable,
    BleCleanupDisconnect,
    BleAdvRestart,
    VoltageHistoryUpdate,
    FatalError,
};

enum class BlePhase : uint8_t {
    Idle = 0,
    BleEvtConnected,
    BleEvtDisconnected,
    BleEvtSecUpdate,
    AncsCallbackEnter,
    AncsGetAppId,
    AncsGetAppName,
    AncsGetTitle,
    AncsGetSubtitle,
    AncsGetMessage,
    AncsGetDate,
    AncsDecideAction,
    AncsHapticQueue,
};

enum class TaskTag : uint8_t {
    Setup = 0,
    Loop = 1,
    BleEvt = 2,
    AncsCb = 3,
    Isr = 4,
};

enum class EventType : uint8_t {
    None = 0,
    BootStart,
    BootReady,
    BleConnected,
    BleDisconnected,
    BleSecUpdate,
    BlePairingReq,
    BleAdvRestart,
    AncsDiscoverStart,
    AncsDiscoverEnd,
    AncsEnableStart,
    AncsEnableEnd,
    AncsRecoveryReq,
    AncsCleanupDisc,
    AncsNotifRecv,
    AncsNotifAttrs,
    AncsNotifDone,
    HapticQueue,
    HapticPlay,
    HapticDone,
    HapticTimeout,
    HapticStandby,
    HapticQueueFull,
    BatteryUpdate,
    UsbStateChange,
    SerialCommand,
    FatalError,
};

// Must be called at the very start of setup(), before Bluefruit.begin()
// enables the SoftDevice and before other modules log events.
void earlyInit();

// Must be called after Bluefruit.begin() (SoftDevice + InternalFS active).
// Saves any captured crash/freeze snapshot from the previous boot to flash.
void begin();

// Marks setup complete and starts the hardware watchdog timer.
void markRunningAndStartWatchdog();

// Reloads the hardware watchdog and refreshes loop health metadata.
void feedWatchdog();

bool isRunning();

void setLoopPhase(LoopPhase phase);
void setBlePhase(BlePhase phase);
void setHapticStatus(uint8_t state, uint8_t activeEffectId);
void setBatteryMillivolts(uint16_t millivolts);
void setLastAppId(const char *appId, uint16_t length);

void updateLoopStackWatermark();
void updateBleStackWatermark();
void updateCallbackStackWatermark();

void recordEvent(
    EventType type,
    TaskTag task,
    uint16_t arg0 = 0,
    uint32_t arg1 = 0
);

void recordFatalError(const __FlashStringHelper *message);

void reportLiveStatus();
void dumpSavedReports();
void clearSavedReports();

} // namespace crashLog

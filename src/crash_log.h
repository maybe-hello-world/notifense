#pragma once

#include <stdint.h>

#include <Arduino.h>

namespace crashLog {

constexpr uint8_t DFU_MAGIC_UF2 = 0x57;
constexpr uint8_t DFU_MAGIC_SERIAL = 0x4E;
constexpr uint8_t SAFE_RECOVERY_FAILURE_THRESHOLD = 3;

enum class LoopPhase : uint8_t {
    Unknown = 0,
    SetupStart,
    UsbGraceWindow,
    SafeRecovery,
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
    BootHealthy,
    EnterBootloader,
    SafeRecovery,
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

// Reloads the hardware watchdog if it is currently running (including across
// soft resets before markRunningAndStartWatchdog() is called).
void feedWatchdogIfRunning();

// Reloads the hardware watchdog and refreshes loop health metadata.
void feedWatchdog();

// Marks this boot healthy after sustained loop execution, clearing the
// consecutive boot-failure counter.
void markHealthy();

// Marks an intentional reboot/DFU transition so the next boot does not treat
// it as a crash or increment consecutiveBootFailures.
void markCleanReset();

uint8_t consecutiveBootFailureCount();
void clearBootFailureCount();
bool isSafeRecoveryNeeded();

// SoftDevice-safe and watchdog-safe reboot into the Adafruit nRF52 bootloader
// (DFU_MAGIC_UF2 = 0x57 or DFU_MAGIC_SERIAL = 0x4E). Set flushSerial=false when
// invoked from TinyUSB callbacks inside usb_device_task.
[[noreturn]] void enterBootloader(uint8_t dfuMagic, bool flushSerial = true);

// Clears the failure counter, marks a clean reset, feeds WDT if running, and
// performs a SoftDevice-safe system reset.
[[noreturn]] void cleanReboot();

bool isRunning();

void setLoopPhase(LoopPhase phase);
void setBleEvtPhase(BlePhase phase);
void setAncsCbPhase(BlePhase phase);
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

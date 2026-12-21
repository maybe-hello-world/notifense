#include "crash_log.h"

#include <stddef.h>
#include <string.h>

#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <bluefruit.h>
#include <nrf_nvic.h>

#ifdef USE_TINYUSB
#include <tusb.h>
#endif

#include "diagnostics.h"

namespace crashLog {
namespace {

using namespace Adafruit_LittleFS_Namespace;

constexpr uint32_t RECORD_MAGIC = 0x4E544631UL; // "NTF1"
constexpr uint16_t RECORD_VERSION = 3;
constexpr size_t EVENT_CAPACITY = 160;
constexpr size_t FATAL_MSG_CAPACITY = 48;
constexpr size_t LAST_APP_ID_CAPACITY = 32;

constexpr uint32_t WATCHDOG_TIMEOUT_SECONDS = 60;
constexpr uint32_t WATCHDOG_CRV = 32768UL * WATCHDOG_TIMEOUT_SECONDS - 1UL;
constexpr unsigned long STACK_SAMPLE_INTERVAL_MS = 5UL * 60UL * 1000UL;

constexpr uint8_t MAX_SAVED_REPORTS = 4;
constexpr char CRASH_DIR[] = "/crash";
constexpr char META_PATH[] = "/crash/meta.bin";
constexpr char META_TMP_PATH[] = "/crash/meta.tmp";
constexpr char SLOT_TMP_PATH[] = "/crash/slot.tmp";
constexpr uint32_t META_MAGIC = 0x4E544D31UL; // "NTM1"

constexpr uint32_t SRAM_START = 0x20000000UL;
constexpr uint32_t SRAM_END = 0x20040000UL;
constexpr uint32_t FLASH_END = 0x00100000UL;

enum class BootState : uint8_t {
    Cold = 0,
    InSetup = 1,
    Running = 2,
    WdtTimeout = 3,
    HardFault = 4,
    MemManageFault = 5,
    BusFault = 6,
    UsageFault = 7,
    FatalError = 8,
    CleanReset = 9,
    RamLostAbnormalReset = 10,
    Healthy = 11,
    StackOverflow = 12,
    MallocFailed = 13,
    NmiFault = 14,
    UnexpectedIrq = 15,
};

struct FlightEvent {
    uint32_t uptimeMs;
    uint8_t type;
    uint8_t taskTag;
    uint16_t arg0;
    uint32_t arg1;
};

static_assert(sizeof(FlightEvent) == 12, "FlightEvent layout changed");

struct CrashSnapshot {
    uint32_t magic;
    uint16_t version;
    uint16_t recordSize;

    uint32_t bootSequence;
    uint32_t lastUptimeMs;
    uint32_t resetReasonRaw;

    volatile uint8_t bootState;
    volatile uint8_t loopPhase;
    volatile uint8_t bleEvtPhase;
    volatile uint8_t ancsCbPhase;

    volatile uint8_t hapticState;
    volatile uint8_t activeHapticEffect;
    volatile uint8_t consecutiveBootFailures;
    uint8_t reserved0;

    volatile uint16_t lastBatteryMv;
    volatile uint16_t loopStackMinWords;
    volatile uint16_t bleEvtStackMinWords;
    volatile uint16_t callbackStackMinWords;

    uint32_t faultPc;
    uint32_t faultLr;
    uint32_t faultPsr;
    uint32_t faultSp;
    uint32_t faultExcReturn;
    uint32_t faultCfsr;
    uint32_t faultHfsr;
    uint32_t faultMmfar;
    uint32_t faultBfar;

    char fatalMessage[FATAL_MSG_CAPACITY];
    char lastAppId[LAST_APP_ID_CAPACITY];

    uint32_t eventWriteCount;
    uint16_t eventHead;
    uint16_t eventCount;

    FlightEvent events[EVENT_CAPACITY];

    uint32_t crc32;
};

static_assert(
    sizeof(CrashSnapshot) <= 4096,
    "CrashSnapshot exceeds fixed 4 KB RETAINED .noinit region"
);

struct CrashMeta {
    uint32_t magic;
    uint16_t version;
    uint8_t nextSlot;
    uint8_t savedCount;
    uint32_t bootSequence;
    uint32_t crc32;
};

// Retained across WDT, Fault, Soft, and Pin resets in the fixed RETAINED
// region (0x2003B000..0x2003C000) defined in noinit.ld.
__attribute__((section(".noinit"), aligned(4)))
CrashSnapshot retainedLog;

// Regular BSS variables initialized cleanly on every boot.
// Kept off the 4 KB FreeRTOS loop stack; previousSnapshot preserves any
// unpersisted crash from the prior boot (for inspection in Safe Recovery Mode),
// while scratchSnapshot is reused by reportLiveStatus() and dumpSavedReports().
CrashSnapshot previousSnapshot = {};
CrashSnapshot scratchSnapshot = {};
bool hasPreviousSnapshot = false;
bool previousSnapshotPersisted = false;
uint32_t bootResetReason = 0;
CrashMeta crashMeta = {META_MAGIC, RECORD_VERSION, 0, 0, 0, 0};
bool fsReady = false;
bool watchdogStarted = false;
unsigned long nextStackSampleAt = 0;

bool isReadableMemoryAddress(const void *pointer)
{
    const uint32_t addr = reinterpret_cast<uint32_t>(pointer);
    return addr != 0
        && (addr < FLASH_END || (addr >= SRAM_START && addr < SRAM_END));
}

void writeFaultMessage(const char *prefix, const char *detail)
{
    size_t pos = 0;
    if (prefix != nullptr) {
        while (prefix[pos] != '\0' && pos < FATAL_MSG_CAPACITY - 1) {
            retainedLog.fatalMessage[pos] = prefix[pos];
            ++pos;
        }
    }

    if (isReadableMemoryAddress(detail)) {
        size_t i = 0;
        while (detail[i] != '\0' && pos < FATAL_MSG_CAPACITY - 1) {
            const char c = detail[i];
            if (c < ' ' || c > '~') {
                break;
            }
            retainedLog.fatalMessage[pos++] = c;
            ++i;
        }
    }

    retainedLog.fatalMessage[pos] = '\0';
}

void writeUnexpectedIrqMessage(uint32_t vectActive)
{
    char digits[12];
    size_t digitCount = 0;

    if (vectActive == 0) {
        digits[digitCount++] = '0';
    } else {
        char reversed[12];
        size_t revCount = 0;
        while (vectActive > 0 && revCount < sizeof(reversed)) {
            reversed[revCount++] = static_cast<char>('0' + (vectActive % 10UL));
            vectActive /= 10UL;
        }
        while (revCount > 0) {
            digits[digitCount++] = reversed[--revCount];
        }
    }
    digits[digitCount] = '\0';

    writeFaultMessage("UnexpectedIRQ #", digits);
}

void printHex32(uint32_t value)
{
    Serial.print(F("0x"));
    for (int shift = 28; shift >= 0; shift -= 4) {
        const uint8_t nibble = static_cast<uint8_t>((value >> shift) & 0xFU);
        Serial.print(
            static_cast<char>(nibble < 10 ? ('0' + nibble) : ('A' + nibble - 10))
        );
    }
}

const __FlashStringHelper *bootStateName(uint8_t state)
{
    switch (static_cast<BootState>(state)) {
        case BootState::Cold:                 return F("Cold");
        case BootState::InSetup:              return F("InSetup (interrupted)");
        case BootState::Running:              return F("Running (unplanned reset)");
        case BootState::WdtTimeout:           return F("WDT_TIMEOUT");
        case BootState::HardFault:            return F("HARD_FAULT");
        case BootState::MemManageFault:       return F("MEM_MANAGE_FAULT");
        case BootState::BusFault:             return F("BUS_FAULT");
        case BootState::UsageFault:           return F("USAGE_FAULT");
        case BootState::FatalError:           return F("FATAL_ERROR");
        case BootState::CleanReset:           return F("CleanReset");
        case BootState::RamLostAbnormalReset: return F("RAM_LOST_ABNORMAL_RESET");
        case BootState::Healthy:              return F("Healthy");
        case BootState::StackOverflow:        return F("STACK_OVERFLOW");
        case BootState::MallocFailed:         return F("MALLOC_FAILED");
        case BootState::NmiFault:             return F("NMI_FAULT");
        case BootState::UnexpectedIrq:        return F("UNEXPECTED_IRQ");
        default:                              return F("Unknown");
    }
}

const __FlashStringHelper *loopPhaseName(uint8_t phase)
{
    switch (static_cast<LoopPhase>(phase)) {
        case LoopPhase::Unknown:              return F("Unknown");
        case LoopPhase::SetupStart:           return F("SetupStart");
        case LoopPhase::UsbGraceWindow:       return F("UsbGraceWindow");
        case LoopPhase::SafeRecovery:         return F("SafeRecovery");
        case LoopPhase::SetupBattery:         return F("SetupBattery");
        case LoopPhase::SetupHaptic:          return F("SetupHaptic");
        case LoopPhase::SetupBle:             return F("SetupBle");
        case LoopPhase::SetupCrashLog:        return F("SetupCrashLog");
        case LoopPhase::SetupPower:           return F("SetupPower");
        case LoopPhase::SetupVoltageHistory:  return F("SetupVoltageHistory");
        case LoopPhase::SetupDone:            return F("SetupDone");
        case LoopPhase::IdleDelay:            return F("IdleDelay");
        case LoopPhase::SerialCommand:        return F("SerialCommand");
        case LoopPhase::HapticUpdate:         return F("HapticUpdate");
        case LoopPhase::HapticI2cWake:        return F("HapticI2cWake");
        case LoopPhase::HapticI2cPlay:        return F("HapticI2cPlay");
        case LoopPhase::HapticI2cIsDone:      return F("HapticI2cIsDone");
        case LoopPhase::HapticI2cStop:        return F("HapticI2cStop");
        case LoopPhase::HapticI2cStandby:     return F("HapticI2cStandby");
        case LoopPhase::BleUpdate:            return F("BleUpdate");
        case LoopPhase::BleBattRead:          return F("BleBattRead");
        case LoopPhase::BleBattWrite:         return F("BleBattWrite");
        case LoopPhase::BleAncsDiscover:      return F("BleAncsDiscover");
        case LoopPhase::BleAncsEnable:        return F("BleAncsEnable");
        case LoopPhase::BleCleanupDisconnect: return F("BleCleanupDisconnect");
        case LoopPhase::BleAdvRestart:        return F("BleAdvRestart");
        case LoopPhase::VoltageHistoryUpdate: return F("VoltageHistoryUpdate");
        case LoopPhase::FatalError:           return F("FatalError");
        default:                              return F("?");
    }
}

const __FlashStringHelper *blePhaseName(uint8_t phase)
{
    switch (static_cast<BlePhase>(phase)) {
        case BlePhase::Idle:               return F("Idle");
        case BlePhase::BleEvtConnected:    return F("BleEvtConnected");
        case BlePhase::BleEvtDisconnected: return F("BleEvtDisconnected");
        case BlePhase::BleEvtSecUpdate:    return F("BleEvtSecUpdate");
        case BlePhase::AncsCallbackEnter:  return F("AncsCallbackEnter");
        case BlePhase::AncsGetAppId:       return F("AncsGetAppId");
        case BlePhase::AncsGetAppName:     return F("AncsGetAppName");
        case BlePhase::AncsGetTitle:       return F("AncsGetTitle");
        case BlePhase::AncsGetSubtitle:    return F("AncsGetSubtitle");
        case BlePhase::AncsGetMessage:     return F("AncsGetMessage");
        case BlePhase::AncsGetDate:        return F("AncsGetDate");
        case BlePhase::AncsDecideAction:   return F("AncsDecideAction");
        case BlePhase::AncsHapticQueue:    return F("AncsHapticQueue");
        default:                           return F("?");
    }
}

const __FlashStringHelper *taskTagName(uint8_t tag)
{
    switch (static_cast<TaskTag>(tag)) {
        case TaskTag::Setup:  return F("SET");
        case TaskTag::Loop:   return F("LOP");
        case TaskTag::BleEvt: return F("BLE");
        case TaskTag::AncsCb: return F("ANC");
        case TaskTag::Isr:    return F("ISR");
        default:              return F("???");
    }
}

const __FlashStringHelper *eventTypeName(uint8_t type)
{
    switch (static_cast<EventType>(type)) {
        case EventType::BootStart:         return F("BOOT_START");
        case EventType::BootReady:         return F("BOOT_READY");
        case EventType::BootHealthy:       return F("BOOT_HEALTHY");
        case EventType::EnterBootloader:   return F("ENTER_BOOTLOADER");
        case EventType::SafeRecovery:      return F("SAFE_RECOVERY");
        case EventType::BleConnected:      return F("BLE_CONN");
        case EventType::BleDisconnected:   return F("BLE_DISC");
        case EventType::BleSecUpdate:      return F("BLE_SEC");
        case EventType::BlePairingReq:     return F("BLE_PAIR");
        case EventType::BleAdvRestart:     return F("BLE_ADV_RST");
        case EventType::AncsDiscoverStart: return F("ANCS_DISC_BEGIN");
        case EventType::AncsDiscoverEnd:   return F("ANCS_DISC_END");
        case EventType::AncsEnableStart:   return F("ANCS_EN_BEGIN");
        case EventType::AncsEnableEnd:     return F("ANCS_EN_END");
        case EventType::AncsRecoveryReq:   return F("ANCS_RECOVERY");
        case EventType::AncsCleanupDisc:   return F("ANCS_CLEANUP_DISC");
        case EventType::AncsNotifRecv:     return F("ANCS_NOTIF_RECV");
        case EventType::AncsNotifAttrs:    return F("ANCS_NOTIF_ATTRS");
        case EventType::AncsNotifDone:     return F("ANCS_NOTIF_DONE");
        case EventType::HapticQueue:       return F("HAP_QUEUE");
        case EventType::HapticPlay:        return F("HAP_PLAY");
        case EventType::HapticDone:        return F("HAP_DONE");
        case EventType::HapticTimeout:     return F("HAP_TIMEOUT");
        case EventType::HapticStandby:     return F("HAP_STANDBY");
        case EventType::HapticQueueFull:   return F("HAP_Q_FULL");
        case EventType::BatteryUpdate:     return F("BATT_UPD");
        case EventType::UsbStateChange:    return F("USB_CHG");
        case EventType::SerialCommand:     return F("SER_CMD");
        case EventType::FatalError:        return F("FATAL_ERR");
        default:                           return F("NONE");
    }
}

void printResetReasonBits(uint32_t reason)
{
    printHex32(reason);
    Serial.print(F(" ["));
    if (reason == 0) {
        Serial.print(F("POR/BOR"));
    } else {
        bool first = true;
        auto emit = [&first](const __FlashStringHelper *label) {
            if (!first) {
                Serial.print('|');
            }
            Serial.print(label);
            first = false;
        };

        if (reason & POWER_RESETREAS_RESETPIN_Msk) emit(F("RESETPIN"));
        if (reason & POWER_RESETREAS_DOG_Msk)      emit(F("WDT"));
        if (reason & POWER_RESETREAS_SREQ_Msk)     emit(F("SREQ"));
        if (reason & POWER_RESETREAS_LOCKUP_Msk)   emit(F("LOCKUP"));
        if (reason & POWER_RESETREAS_OFF_Msk)      emit(F("OFF"));
        if (reason & POWER_RESETREAS_LPCOMP_Msk)   emit(F("LPCOMP"));
        if (reason & POWER_RESETREAS_DIF_Msk)      emit(F("DIF"));
        if (reason & POWER_RESETREAS_NFC_Msk)      emit(F("NFC"));
        if (reason & POWER_RESETREAS_VBUS_Msk)     emit(F("VBUS"));
    }
    Serial.print(']');
}

bool isAbnormalResetReason(uint32_t reason)
{
    constexpr uint32_t ABNORMAL_MASK =
        POWER_RESETREAS_RESETPIN_Msk
        | POWER_RESETREAS_DOG_Msk
        | POWER_RESETREAS_SREQ_Msk
        | POWER_RESETREAS_LOCKUP_Msk;
    return (reason & ABNORMAL_MASK) != 0;
}

uint32_t computeCrc32(const void *data, size_t length)
{
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            const uint32_t mask = (crc & 1UL) != 0 ? 0xEDB88320UL : 0UL;
            crc = (crc >> 1) ^ mask;
        }
    }
    return ~crc;
}

uint32_t computeMetaCrc(const CrashMeta &meta)
{
    return computeCrc32(&meta, offsetof(CrashMeta, crc32));
}

uint32_t computeSnapshotCrc(const CrashSnapshot &snapshot)
{
    return computeCrc32(&snapshot, offsetof(CrashSnapshot, crc32));
}

void sanitizeSnapshotStrings(CrashSnapshot &snapshot)
{
    snapshot.fatalMessage[FATAL_MSG_CAPACITY - 1] = '\0';
    snapshot.lastAppId[LAST_APP_ID_CAPACITY - 1] = '\0';
}

void formatSlotPath(uint8_t slot, char *buffer, size_t bufferSize)
{
    snprintf(buffer, bufferSize, "/crash/%u.bin", static_cast<unsigned>(slot));
}

bool writeFileAtomically(
    const char *tempPath,
    const char *finalPath,
    const void *data,
    size_t length
)
{
    InternalFS.remove(tempPath);
    File file = InternalFS.open(tempPath, FILE_O_WRITE);
    if (!file) {
        return false;
    }

    const size_t written = file.write(
        reinterpret_cast<const uint8_t *>(data),
        length
    );
    file.close();

    if (written != length) {
        InternalFS.remove(tempPath);
        return false;
    }

    if (!InternalFS.rename(tempPath, finalPath)) {
        InternalFS.remove(tempPath);
        return false;
    }

    return true;
}

bool loadMeta()
{
    File file = InternalFS.open(META_PATH, FILE_O_READ);
    if (!file) {
        return false;
    }

    CrashMeta loaded = {};
    const int bytesRead = file.read(&loaded, sizeof(loaded));
    file.close();

    if (
        bytesRead != static_cast<int>(sizeof(loaded))
        || loaded.magic != META_MAGIC
        || loaded.version != RECORD_VERSION
        || loaded.nextSlot >= MAX_SAVED_REPORTS
        || loaded.savedCount > MAX_SAVED_REPORTS
        || loaded.crc32 != computeMetaCrc(loaded)
    ) {
        return false;
    }

    crashMeta = loaded;
    return true;
}

bool saveMeta()
{
    crashMeta.crc32 = computeMetaCrc(crashMeta);
    return writeFileAtomically(
        META_TMP_PATH,
        META_PATH,
        &crashMeta,
        sizeof(crashMeta)
    );
}

bool saveSnapshotToSlot(uint8_t slot, CrashSnapshot &snapshot)
{
    char path[24];
    formatSlotPath(slot, path, sizeof(path));

    sanitizeSnapshotStrings(snapshot);
    snapshot.crc32 = computeSnapshotCrc(snapshot);
    return writeFileAtomically(
        SLOT_TMP_PATH,
        path,
        &snapshot,
        sizeof(snapshot)
    );
}

bool loadSnapshotFromSlot(uint8_t slot, CrashSnapshot &snapshot)
{
    char path[24];
    formatSlotPath(slot, path, sizeof(path));

    File file = InternalFS.open(path, FILE_O_READ);
    if (!file) {
        return false;
    }

    const int bytesRead = file.read(&snapshot, sizeof(snapshot));
    file.close();

    if (
        bytesRead != static_cast<int>(sizeof(snapshot))
        || snapshot.magic != RECORD_MAGIC
        || snapshot.version != RECORD_VERSION
        || snapshot.recordSize != sizeof(CrashSnapshot)
        || snapshot.eventHead >= EVENT_CAPACITY
        || snapshot.eventCount > EVENT_CAPACITY
        || snapshot.crc32 != computeSnapshotCrc(snapshot)
    ) {
        return false;
    }

    sanitizeSnapshotStrings(snapshot);
    return true;
}

void initFreshRetainedLog(uint32_t bootSequence, uint8_t consecutiveBootFailures)
{
    memset(&retainedLog, 0, sizeof(retainedLog));
    retainedLog.magic = RECORD_MAGIC;
    retainedLog.version = RECORD_VERSION;
    retainedLog.recordSize = sizeof(CrashSnapshot);
    retainedLog.bootSequence = bootSequence;
    retainedLog.resetReasonRaw = bootResetReason;
    retainedLog.bootState = static_cast<uint8_t>(BootState::InSetup);
    retainedLog.loopPhase = static_cast<uint8_t>(LoopPhase::SetupStart);
    retainedLog.bleEvtPhase = static_cast<uint8_t>(BlePhase::Idle);
    retainedLog.ancsCbPhase = static_cast<uint8_t>(BlePhase::Idle);
    retainedLog.consecutiveBootFailures = consecutiveBootFailures;
    retainedLog.loopStackMinWords = 0xFFFFU;
    retainedLog.bleEvtStackMinWords = 0xFFFFU;
    retainedLog.callbackStackMinWords = 0xFFFFU;
}

void printBoundedString(const char *str, size_t capacity)
{
    for (size_t i = 0; i < capacity && str[i] != '\0'; ++i) {
        Serial.print(str[i]);
    }
    Serial.println();
}

void printSnapshot(const CrashSnapshot &snap, bool isLive)
{
    Serial.print(F("Boot #: "));
    Serial.print(snap.bootSequence);
    Serial.print(F(" | State: "));
    Serial.print(bootStateName(snap.bootState));
    Serial.print(F(" | Failures: "));
    Serial.print(snap.consecutiveBootFailures);
    Serial.print(F(" | Uptime: "));
    Serial.print(snap.lastUptimeMs);
    Serial.println(F(" ms"));

    Serial.print(F("Reset reason: "));
    printResetReasonBits(snap.resetReasonRaw);
    Serial.println();

    Serial.print(F("Phases: loop="));
    Serial.print(loopPhaseName(snap.loopPhase));
    Serial.print(F(", bleEvt="));
    Serial.print(blePhaseName(snap.bleEvtPhase));
    Serial.print(F(", ancsCb="));
    Serial.print(blePhaseName(snap.ancsCbPhase));
    Serial.print(F(" | Haptic: state="));
    Serial.print(snap.hapticState);
    Serial.print(F(", effect="));
    Serial.println(snap.activeHapticEffect);

    Serial.print(F("Last VBAT: "));
    Serial.print(snap.lastBatteryMv);
    Serial.print(F(" mV | Min free stack (words): loop="));
    if (snap.loopStackMinWords == 0xFFFFU) Serial.print('-');
    else Serial.print(snap.loopStackMinWords);
    Serial.print(F(", ble="));
    if (snap.bleEvtStackMinWords == 0xFFFFU) Serial.print('-');
    else Serial.print(snap.bleEvtStackMinWords);
    Serial.print(F(", cb="));
    if (snap.callbackStackMinWords == 0xFFFFU) Serial.print('-');
    else Serial.print(snap.callbackStackMinWords);
    Serial.println();

    if (snap.lastAppId[0] != '\0') {
        Serial.print(F("Last App ID: "));
        printBoundedString(snap.lastAppId, LAST_APP_ID_CAPACITY);
    }

    if (snap.fatalMessage[0] != '\0') {
        Serial.print(F("Fatal msg: "));
        printBoundedString(snap.fatalMessage, FATAL_MSG_CAPACITY);
    }

    if (snap.faultPc != 0 || snap.faultLr != 0 || snap.faultCfsr != 0) {
        Serial.print(F("Fault regs: PC="));
        printHex32(snap.faultPc);
        Serial.print(F(" LR="));
        printHex32(snap.faultLr);
        Serial.print(F(" PSR="));
        printHex32(snap.faultPsr);
        Serial.print(F(" SP="));
        printHex32(snap.faultSp);
        Serial.print(F(" EXC="));
        printHex32(snap.faultExcReturn);
        Serial.println();

        Serial.print(F("SCB: CFSR="));
        printHex32(snap.faultCfsr);
        Serial.print(F(" HFSR="));
        printHex32(snap.faultHfsr);
        Serial.print(F(" MMFAR="));
        printHex32(snap.faultMmfar);
        Serial.print(F(" BFAR="));
        printHex32(snap.faultBfar);
        Serial.println();
    }

    const uint16_t count = snap.eventCount <= EVENT_CAPACITY
        ? snap.eventCount
        : EVENT_CAPACITY;
    Serial.print(F("Events ("));
    Serial.print(count);
    Serial.print('/');
    Serial.print(snap.eventWriteCount);
    Serial.println(isLive ? F(" total, live):") : F(" total, saved):"));

    if (count == 0) {
        return;
    }

    const uint16_t head = snap.eventHead < EVENT_CAPACITY ? snap.eventHead : 0;
    const uint16_t oldest =
        static_cast<uint16_t>((head + EVENT_CAPACITY - count) % EVENT_CAPACITY);

    for (uint16_t i = 0; i < count; ++i) {
        if ((i & 0x0FU) == 0) {
            feedWatchdog();
        }

        const FlightEvent &ev = snap.events[(oldest + i) % EVENT_CAPACITY];
        Serial.print(F("  +"));
        Serial.print(ev.uptimeMs);
        Serial.print(F("ms ["));
        Serial.print(taskTagName(ev.taskTag));
        Serial.print(F("] "));
        Serial.print(eventTypeName(ev.type));
        Serial.print(F(" a0="));
        Serial.print(ev.arg0);
        Serial.print(F(" a1="));
        printHex32(ev.arg1);
        Serial.println();
    }
}

void updateStackMin(volatile uint16_t &target)
{
    const UBaseType_t freeWords = uxTaskGetStackHighWaterMark(nullptr);
    const uint16_t clamped = freeWords > 0xFFFEU
        ? 0xFFFEU
        : static_cast<uint16_t>(freeWords);
    if (clamped < target) {
        target = clamped;
    }
}

} // namespace

void earlyInit()
{
    // Hardware WDT survives SYSRESETREQ; reload immediately if still active
    // from the previous boot so setup() and Safe Recovery Mode get a full window.
    feedWatchdogIfRunning();

    // Arduino init() already copied NRF_POWER->RESETREAS into _reset_reason
    // and cleared the hardware register before setup() runs.
    bootResetReason = readResetReason();

    const bool magicValid =
        retainedLog.magic == RECORD_MAGIC
        && retainedLog.version == RECORD_VERSION
        && retainedLog.recordSize == sizeof(CrashSnapshot)
        && retainedLog.eventHead < EVENT_CAPACITY
        && retainedLog.eventCount <= EVENT_CAPACITY;

    if (magicValid) {
        memcpy(&previousSnapshot, &retainedLog, sizeof(CrashSnapshot));
        sanitizeSnapshotStrings(previousSnapshot);
        // Attach the hardware reset reason that ended the previous boot.
        previousSnapshot.resetReasonRaw = bootResetReason;
        hasPreviousSnapshot = true;
    } else {
        hasPreviousSnapshot = false;
    }
    previousSnapshotPersisted = false;

    const bool isColdOrPinReset =
        bootResetReason == 0
        || (bootResetReason & POWER_RESETREAS_RESETPIN_Msk) != 0;

    uint8_t nextFailures = 0;
    if (magicValid && !isColdOrPinReset) {
        const BootState prevState =
            static_cast<BootState>(previousSnapshot.bootState);
        if (
            prevState != BootState::CleanReset
            && prevState != BootState::Healthy
        ) {
            const uint8_t prevFailures =
                previousSnapshot.consecutiveBootFailures;
            nextFailures = prevFailures < 0xFFU
                ? static_cast<uint8_t>(prevFailures + 1U)
                : 0xFFU;
        }
    }

    const uint32_t nextBoot = magicValid
        ? (previousSnapshot.bootSequence + 1UL)
        : 1UL;
    initFreshRetainedLog(nextBoot, nextFailures);
    recordEvent(
        EventType::BootStart,
        TaskTag::Setup,
        static_cast<uint16_t>(bootResetReason & 0xFFFFUL),
        bootResetReason
    );
}

void begin()
{
    setLoopPhase(LoopPhase::SetupCrashLog);
    feedWatchdogIfRunning();

    // Combine with SoftDevice's view of RESETREAS and clear the hardware latch
    // so stale bits do not bleed into future boots.
    uint32_t sdResetReason = 0;
    if (sd_power_reset_reason_get(&sdResetReason) == NRF_SUCCESS) {
        bootResetReason |= sdResetReason;
        sd_power_reset_reason_clr(0xFFFFFFFFUL);
    }

    retainedLog.resetReasonRaw = bootResetReason;
    if (hasPreviousSnapshot) {
        previousSnapshot.resetReasonRaw = bootResetReason;
    }

    fsReady = InternalFS.begin();
    if (fsReady) {
        if (!InternalFS.exists(CRASH_DIR)) {
            InternalFS.mkdir(CRASH_DIR);
        }
        loadMeta();
    }

    // Reconcile boot sequence so it stays monotonic across cold boots.
    if (crashMeta.bootSequence >= retainedLog.bootSequence) {
        retainedLog.bootSequence = crashMeta.bootSequence + 1UL;
    }

    bool shouldPersist = false;

    if (hasPreviousSnapshot) {
        const BootState prevState =
            static_cast<BootState>(previousSnapshot.bootState);
        if (prevState != BootState::CleanReset && prevState != BootState::Cold) {
            shouldPersist = true;
        } else {
            previousSnapshotPersisted = true;
        }
    } else if (isAbnormalResetReason(bootResetReason)) {
        memset(&previousSnapshot, 0, sizeof(previousSnapshot));
        previousSnapshot.magic = RECORD_MAGIC;
        previousSnapshot.version = RECORD_VERSION;
        previousSnapshot.recordSize = sizeof(CrashSnapshot);
        previousSnapshot.bootSequence = crashMeta.bootSequence;
        previousSnapshot.resetReasonRaw = bootResetReason;
        previousSnapshot.bootState =
            static_cast<uint8_t>(BootState::RamLostAbnormalReset);
        previousSnapshot.loopStackMinWords = 0xFFFFU;
        previousSnapshot.bleEvtStackMinWords = 0xFFFFU;
        previousSnapshot.callbackStackMinWords = 0xFFFFU;
        shouldPersist = true;
    }

    if (shouldPersist && isSafeRecoveryNeeded()) {
        shouldPersist = false;
        Serial.println(
            F("[CRASH] Skipping flash write during repeated boot failures")
        );
    }

    if (shouldPersist && fsReady) {
        feedWatchdogIfRunning();
        const uint8_t slot = crashMeta.nextSlot;
        if (saveSnapshotToSlot(slot, previousSnapshot)) {
            crashMeta.nextSlot =
                static_cast<uint8_t>((slot + 1U) % MAX_SAVED_REPORTS);
            if (crashMeta.savedCount < MAX_SAVED_REPORTS) {
                ++crashMeta.savedCount;
            }
            crashMeta.bootSequence = retainedLog.bootSequence;
            saveMeta();
            previousSnapshotPersisted = true;

            Serial.print(F("[CRASH] Saved previous freeze/crash report to slot "));
            Serial.print(slot);
            Serial.print(F(" ("));
            Serial.print(bootStateName(previousSnapshot.bootState));
            Serial.println(F(") — send D + Enter to inspect"));
        } else {
            Serial.println(F("[CRASH] Failed to persist crash report to InternalFS"));
        }
    }

    Serial.print(F("[CRASH] Boot #"));
    Serial.print(retainedLog.bootSequence);
    Serial.print(F(" | Reset: "));
    printResetReasonBits(bootResetReason);
    Serial.print(F(" | Failures: "));
    Serial.print(retainedLog.consecutiveBootFailures);
    Serial.print(F(" | Saved reports: "));
    Serial.println(crashMeta.savedCount);
}

void markRunningAndStartWatchdog()
{
    retainedLog.bootState = static_cast<uint8_t>(BootState::Running);
    retainedLog.lastUptimeMs = millis();
    updateLoopStackWatermark();
    nextStackSampleAt = retainedLog.lastUptimeMs + STACK_SAMPLE_INTERVAL_MS;

    recordEvent(
        EventType::BootReady,
        TaskTag::Setup,
        retainedLog.lastBatteryMv,
        crashMeta.savedCount
    );

    // Configure 60 s hardware watchdog running off the 32.768 kHz LFCLK
    // (already active for SoftDevice + FreeRTOS). Keep running in SLEEP so
    // RTOS deadlocks are caught as well as CPU spin-hangs.
    NRF_WDT->CONFIG =
        (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos)
        | (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos);
    NRF_WDT->CRV = WATCHDOG_CRV;
    NRF_WDT->RREN = WDT_RREN_RR0_Enabled << WDT_RREN_RR0_Pos;
    NRF_WDT->EVENTS_TIMEOUT = 0;
    NRF_WDT->INTENSET = WDT_INTENSET_TIMEOUT_Enabled << WDT_INTENSET_TIMEOUT_Pos;

    NVIC_ClearPendingIRQ(WDT_IRQn);
    // Priority 2 is the highest application priority permitted under S140.
    NVIC_SetPriority(WDT_IRQn, 2);
    NVIC_EnableIRQ(WDT_IRQn);

    NRF_WDT->TASKS_START = 1;
    watchdogStarted = true;
    NRF_WDT->RR[0] = WDT_RR_RR_Reload;

    Serial.print(F("[CRASH] Watchdog active ("));
    Serial.print(WATCHDOG_TIMEOUT_SECONDS);
    Serial.println(F(" s)"));
}

void feedWatchdogIfRunning()
{
    if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) != 0) {
        NRF_WDT->RR[0] = WDT_RR_RR_Reload;
    }
}

void feedWatchdog()
{
    const unsigned long now = millis();
    retainedLog.lastUptimeMs = now;

    if (watchdogStarted) {
        NRF_WDT->RR[0] = WDT_RR_RR_Reload;
    } else {
        feedWatchdogIfRunning();
    }

    if (static_cast<long>(now - nextStackSampleAt) >= 0) {
        nextStackSampleAt = now + STACK_SAMPLE_INTERVAL_MS;
        updateLoopStackWatermark();
    }
}

void markHealthy()
{
    if (retainedLog.bootState == static_cast<uint8_t>(BootState::Healthy)) {
        return;
    }

    retainedLog.bootState = static_cast<uint8_t>(BootState::Healthy);
    retainedLog.consecutiveBootFailures = 0;
    retainedLog.lastUptimeMs = millis();
    recordEvent(
        EventType::BootHealthy,
        TaskTag::Loop,
        retainedLog.lastBatteryMv
    );
}

void markCleanReset()
{
    retainedLog.bootState = static_cast<uint8_t>(BootState::CleanReset);
    retainedLog.consecutiveBootFailures = 0;
}

uint8_t consecutiveBootFailureCount()
{
    return retainedLog.consecutiveBootFailures;
}

void clearBootFailureCount()
{
    retainedLog.consecutiveBootFailures = 0;
}

bool isSafeRecoveryNeeded()
{
    return retainedLog.consecutiveBootFailures >= SAFE_RECOVERY_FAILURE_THRESHOLD;
}

[[noreturn]] void enterBootloader(uint8_t dfuMagic, bool flushSerial)
{
    feedWatchdogIfRunning();
    recordEvent(EventType::EnterBootloader, TaskTag::Loop, dfuMagic);
    markCleanReset();

    if (flushSerial && !isInISR()) {
        Serial.flush();
        delay(50);
    }

    feedWatchdogIfRunning();

    uint8_t sdEnabled = 0;
    (void)sd_softdevice_is_enabled(&sdEnabled);
    if (sdEnabled != 0) {
        (void)sd_power_gpregret_clr(0, 0xFFUL);
        (void)sd_power_gpregret_set(0, dfuMagic);
        (void)sd_nvic_SystemReset();
    } else {
        NRF_POWER->GPREGRET = dfuMagic;
        NVIC_SystemReset();
    }

    NVIC_SystemReset();
}

[[noreturn]] void cleanReboot()
{
    feedWatchdogIfRunning();
    clearBootFailureCount();
    markCleanReset();

    if (!isInISR()) {
        Serial.flush();
        delay(50);
    }

    feedWatchdogIfRunning();

    uint8_t sdEnabled = 0;
    (void)sd_softdevice_is_enabled(&sdEnabled);
    if (sdEnabled != 0) {
        (void)sd_nvic_SystemReset();
    }

    NVIC_SystemReset();
}

bool isRunning()
{
    const BootState state = static_cast<BootState>(retainedLog.bootState);
    return state == BootState::Running || state == BootState::Healthy;
}

void setLoopPhase(LoopPhase phase)
{
    retainedLog.loopPhase = static_cast<uint8_t>(phase);
}

void setBleEvtPhase(BlePhase phase)
{
    retainedLog.bleEvtPhase = static_cast<uint8_t>(phase);
}

void setAncsCbPhase(BlePhase phase)
{
    retainedLog.ancsCbPhase = static_cast<uint8_t>(phase);
}

void setHapticStatus(uint8_t state, uint8_t activeEffectId)
{
    retainedLog.hapticState = state;
    retainedLog.activeHapticEffect = activeEffectId;
}

void setBatteryMillivolts(uint16_t millivolts)
{
    retainedLog.lastBatteryMv = millivolts;
}

void setLastAppId(const char *appId, uint16_t length)
{
    if (appId == nullptr || length == 0) {
        return;
    }

    const size_t copyLen = length < (LAST_APP_ID_CAPACITY - 1)
        ? length
        : (LAST_APP_ID_CAPACITY - 1);
    memcpy(retainedLog.lastAppId, appId, copyLen);
    retainedLog.lastAppId[copyLen] = '\0';
}

void updateLoopStackWatermark()
{
    updateStackMin(retainedLog.loopStackMinWords);
}

void updateBleStackWatermark()
{
    updateStackMin(retainedLog.bleEvtStackMinWords);
}

void updateCallbackStackWatermark()
{
    updateStackMin(retainedLog.callbackStackMinWords);
}

void recordEvent(
    EventType type,
    TaskTag task,
    uint16_t arg0,
    uint32_t arg1
)
{
    const uint32_t now = millis();

    taskENTER_CRITICAL();
    retainedLog.lastUptimeMs = now;
    FlightEvent &slot = retainedLog.events[retainedLog.eventHead];
    slot.uptimeMs = now;
    slot.type = static_cast<uint8_t>(type);
    slot.taskTag = static_cast<uint8_t>(task);
    slot.arg0 = arg0;
    slot.arg1 = arg1;

    retainedLog.eventHead =
        static_cast<uint16_t>((retainedLog.eventHead + 1U) % EVENT_CAPACITY);
    if (retainedLog.eventCount < EVENT_CAPACITY) {
        ++retainedLog.eventCount;
    }
    ++retainedLog.eventWriteCount;
    taskEXIT_CRITICAL();
}

void recordFatalError(const __FlashStringHelper *message)
{
    setLoopPhase(LoopPhase::FatalError);
    recordEvent(EventType::FatalError, TaskTag::Loop);

    const char *src = reinterpret_cast<const char *>(message);
    if (src != nullptr) {
        strncpy(retainedLog.fatalMessage, src, FATAL_MSG_CAPACITY - 1);
        retainedLog.fatalMessage[FATAL_MSG_CAPACITY - 1] = '\0';
    }
    retainedLog.bootState = static_cast<uint8_t>(BootState::FatalError);
}

void reportLiveStatus()
{
    Serial.println();
    Serial.println(F("========== Live flight recorder =========="));
    retainedLog.lastUptimeMs = millis();
    updateLoopStackWatermark();

    // Take a consistent snapshot of the live ring buffer before printing.
    taskENTER_CRITICAL();
    memcpy(&scratchSnapshot, &retainedLog, sizeof(CrashSnapshot));
    taskEXIT_CRITICAL();
    sanitizeSnapshotStrings(scratchSnapshot);

    Serial.print(F("Saved crash reports in flash: "));
    Serial.println(crashMeta.savedCount);
    printSnapshot(scratchSnapshot, true);

    if (hasPreviousSnapshot && !previousSnapshotPersisted) {
        const BootState prevState =
            static_cast<BootState>(previousSnapshot.bootState);
        if (prevState != BootState::CleanReset && prevState != BootState::Cold) {
            Serial.println(F("--- Previous boot snapshot (unpersisted) ---"));
            printSnapshot(previousSnapshot, false);
        }
    }

    Serial.println(F("=========================================="));
}

void dumpSavedReports()
{
    Serial.println();
    Serial.println(F("========== Saved crash/freeze reports =========="));

    if (!fsReady) {
        Serial.println(F("[CRASH] InternalFS is not available"));
        Serial.println(F("================================================"));
        return;
    }

    if (crashMeta.savedCount == 0) {
        Serial.println(F("[CRASH] No saved crash/freeze reports"));
        Serial.println(F("================================================"));
        return;
    }

    const uint8_t oldestSlot = crashMeta.savedCount < MAX_SAVED_REPORTS
        ? 0
        : crashMeta.nextSlot;

    for (uint8_t i = 0; i < crashMeta.savedCount; ++i) {
        feedWatchdog();
        const uint8_t slot =
            static_cast<uint8_t>((oldestSlot + i) % MAX_SAVED_REPORTS);

        Serial.print(F("--- Report "));
        Serial.print(i + 1);
        Serial.print('/');
        Serial.print(crashMeta.savedCount);
        Serial.print(F(" (slot "));
        Serial.print(slot);
        Serial.println(F(") ---"));

        if (loadSnapshotFromSlot(slot, scratchSnapshot)) {
            printSnapshot(scratchSnapshot, false);
        } else {
            Serial.println(F("[CRASH] Could not read or validate slot"));
        }
    }

    Serial.println(F("================================================"));
}

void clearSavedReports()
{
    if (!fsReady) {
        Serial.println(F("[CRASH] InternalFS is not available"));
        return;
    }

    char path[24];
    for (uint8_t slot = 0; slot < MAX_SAVED_REPORTS; ++slot) {
        formatSlotPath(slot, path, sizeof(path));
        InternalFS.remove(path);
    }

    crashMeta.nextSlot = 0;
    crashMeta.savedCount = 0;
    crashMeta.bootSequence = retainedLog.bootSequence;
    saveMeta();

    Serial.println(F("[CRASH] Cleared all saved crash/freeze reports"));
}

} // namespace crashLog

extern "C" {

#ifdef USE_TINYUSB
// Linked via -Wl,--wrap=tud_cdc_line_state_cb in platformio.ini so TinyUSB's
// 1200-baud touch always routes through our SoftDevice-safe and WDT-safe DFU
// helper (avoiding TU_ATTR_WEAK propagation from cdc_device.h).
void __wrap_tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    (void)rts;

    if (itf == 0 && !dtr) {
        cdc_line_coding_t coding = {};
        tud_cdc_get_line_coding(&coding);
        if (coding.bit_rate == 1200UL) {
            crashLog::enterBootloader(crashLog::DFU_MAGIC_SERIAL, false);
        }
    }

    diagnostics::wakeLoop();
}
#endif

// Linked via -Wl,--wrap=vApplicationStackOverflowHook in platformio.ini to
// replace the strong no-op stub in FrameworkArduino/rtos.cpp.
void __wrap_vApplicationStackOverflowHook(
    TaskHandle_t xTask,
    char *pcTaskName
)
{
    using namespace crashLog;

    retainedLog.bootState = static_cast<uint8_t>(BootState::StackOverflow);
    retainedLog.faultSp = reinterpret_cast<uint32_t>(xTask);
    retainedLog.faultLr = reinterpret_cast<uint32_t>(__builtin_return_address(0));
    writeFaultMessage("StackOverflow: ", pcTaskName);

    feedWatchdogIfRunning();
    NVIC_SystemReset();
    while (true) {
        __NOP();
    }
}

// Linked via -Wl,--wrap=vApplicationMallocFailedHook in platformio.ini to
// replace the strong no-op stub in FrameworkArduino/rtos.cpp.
void __wrap_vApplicationMallocFailedHook(void)
{
    using namespace crashLog;

    retainedLog.bootState = static_cast<uint8_t>(BootState::MallocFailed);
    retainedLog.faultLr = reinterpret_cast<uint32_t>(__builtin_return_address(0));

    const char *taskName = nullptr;
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        taskName = pcTaskGetName(nullptr);
    }
    writeFaultMessage("MallocFailed: ", taskName);

    feedWatchdogIfRunning();
    NVIC_SystemReset();
    while (true) {
        __NOP();
    }
}

void crashLogCaptureException(
    uint32_t *stackFrame,
    uint32_t excReturn,
    uint32_t faultState
)
{
    using namespace crashLog;

    // Only write raw registers into the retained header; never call SoftDevice
    // or FreeRTOS APIs from fault/WDT context.
    retainedLog.bootState = static_cast<uint8_t>(faultState);
    retainedLog.faultSp = reinterpret_cast<uint32_t>(stackFrame);
    retainedLog.faultExcReturn = excReturn;

    const uint32_t frameAddr = reinterpret_cast<uint32_t>(stackFrame);
    if (
        frameAddr >= SRAM_START
        && frameAddr <= (SRAM_END - 32UL)
        && (frameAddr & 0x3UL) == 0
    ) {
        retainedLog.faultLr = stackFrame[5];
        retainedLog.faultPc = stackFrame[6];
        retainedLog.faultPsr = stackFrame[7];
    }

    retainedLog.faultCfsr = SCB->CFSR;
    retainedLog.faultHfsr = SCB->HFSR;
    retainedLog.faultMmfar = SCB->MMFAR;
    retainedLog.faultBfar = SCB->BFAR;

    if (faultState == static_cast<uint32_t>(BootState::UnexpectedIrq)) {
        writeUnexpectedIrqMessage(SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk);
    }

    if (faultState == static_cast<uint32_t>(BootState::WdtTimeout)) {
        // WdtTimeout: hardware resets the chip ~61 us after timeout.
        NRF_WDT->EVENTS_TIMEOUT = 0;
        while (true) {
            __NOP();
        }
    }

    // CPU Fault / NMI / Unexpected IRQ: reload WDT if running so the next boot
    // has a full window to persist the snapshot or enter Safe Recovery Mode.
    feedWatchdogIfRunning();
    NVIC_SystemReset();
    while (true) {
        __NOP();
    }
}

__attribute__((naked)) void WDT_IRQHandler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #3               \n"
        "b crashLogCaptureException \n"
    );
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #4               \n"
        "b crashLogCaptureException \n"
    );
}

__attribute__((naked)) void MemoryManagement_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #5               \n"
        "b crashLogCaptureException \n"
    );
}

__attribute__((naked)) void BusFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #6               \n"
        "b crashLogCaptureException \n"
    );
}

__attribute__((naked)) void UsageFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #7               \n"
        "b crashLogCaptureException \n"
    );
}

__attribute__((naked)) void NMI_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #14              \n"
        "b crashLogCaptureException \n"
    );
}

// Replaces Default_Handler (via -Wl,--wrap=Default_Handler) and serves as the
// weak fallback target for all unused interrupt vectors in __isr_vector so no
// unexpected interrupt can spin forever in Handler Mode (b .) and kill USB.
__attribute__((naked)) void __wrap_Default_Handler(void)
{
    __asm volatile(
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov r1, lr                \n"
        "movs r2, #15              \n"
        "b crashLogCaptureException \n"
    );
}

// Weak fallback aliases ordered ahead of FrameworkArduino's startup object.
// Any driver/core providing a strong IRQ handler automatically wins; every
// unimplemented IRQ resolves here instead of gcc_startup_nrf52840.S's `b .`.
#define CRASH_LOG_WEAK_IRQ_FALLBACK(handler) \
    void handler(void) __attribute__((weak, alias("__wrap_Default_Handler")))

CRASH_LOG_WEAK_IRQ_FALLBACK(DebugMon_Handler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SysTick_Handler);
CRASH_LOG_WEAK_IRQ_FALLBACK(POWER_CLOCK_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(RADIO_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(UARTE0_UART0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(NFCT_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(GPIOTE_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SAADC_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TIMER0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TIMER1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TIMER2_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(RTC0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TEMP_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(RNG_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(ECB_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(CCM_AAR_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(RTC1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(QDEC_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(COMP_LPCOMP_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI0_EGU0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI1_EGU1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI2_EGU2_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI3_EGU3_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI4_EGU4_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SWI5_EGU5_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TIMER3_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(TIMER4_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(PWM0_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(PDM_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(MWU_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(PWM1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(PWM2_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SPIM2_SPIS2_SPI2_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(RTC2_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(I2S_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(FPU_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(USBD_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(UARTE1_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(QSPI_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(CRYPTOCELL_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(PWM3_IRQHandler);
CRASH_LOG_WEAK_IRQ_FALLBACK(SPIM3_IRQHandler);

#undef CRASH_LOG_WEAK_IRQ_FALLBACK

} // extern "C"

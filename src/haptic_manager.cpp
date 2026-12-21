#include "haptic_manager.h"

#include <atomic>
#include <stddef.h>
#include <string.h>

#include <Adafruit_LittleFS.h>
#include <Arduino.h>
#include <HapticDrivers.hpp>
#include <InternalFileSystem.h>
#include <Wire.h>

#include "battery_manager.h"
#include "crash_log.h"
#include "diagnostics.h"

namespace hapticManager {
namespace {

using namespace Adafruit_LittleFS_Namespace;

constexpr int SENSOR_SDA_PIN = 4;
constexpr int SENSOR_SCL_PIN = 5;

constexpr uint8_t I2C_RECOVERY_CLOCK_PULSES = 9;
constexpr uint8_t PROGRAMMATIC_STOP_EFFECT_ID = 118;
constexpr uint8_t MAX_ROM_EFFECT_ID = 123;
constexpr uint8_t MAX_WAVEFORM_SLOTS = 8;
constexpr uint8_t QUEUE_CAPACITY = 8;

constexpr uint32_t HAPTIC_MUTEX_TIMEOUT_MS = 200;
constexpr uint32_t HAPTIC_LOOP_MUTEX_TIMEOUT_MS = 10;
constexpr unsigned long PLAYING_POLL_MS = 50;
constexpr unsigned long MIN_PLAYBACK_TIMEOUT_MS = 1500;
constexpr unsigned long PLAYBACK_TIMEOUT_MARGIN_MS = 500;
constexpr unsigned long PROGRAMMATIC_STOP_DURATION_MS = 1000;
constexpr unsigned long STANDBY_RETRY_MS = 100;
constexpr unsigned long PLAY_RETRY_BACKOFF_MS = 100;
constexpr unsigned long STANDBY_FAILURE_BACKOFF_MS = 2000;
constexpr unsigned long AUTO_CAL_TIMEOUT_MS = 2500;
constexpr unsigned long CAL_BUZZ_TIMEOUT_MS = 500;
constexpr unsigned long IDLE_WAKE_MS = 60000;

constexpr uint8_t MAX_PLAY_ATTEMPTS = 2;
constexpr uint8_t MAX_STANDBY_ATTEMPTS = 3;

// TI DRV2605L register addresses (SLOS854D Section 8.6).
constexpr uint8_t REG_STATUS = 0x00;
constexpr uint8_t REG_MODE = 0x01;
constexpr uint8_t REG_LIBRARY = 0x03;
constexpr uint8_t REG_WAVESEQ1 = 0x04;
constexpr uint8_t REG_GO = 0x0C;
constexpr uint8_t REG_OVERDRIVE = 0x0D;
constexpr uint8_t REG_SUSTAINPOS = 0x0E;
constexpr uint8_t REG_SUSTAINNEG = 0x0F;
constexpr uint8_t REG_BREAK = 0x10;
constexpr uint8_t REG_RATEDV = 0x16;
constexpr uint8_t REG_CLAMPV = 0x17;
constexpr uint8_t REG_AUTOCALCOMP = 0x18;
constexpr uint8_t REG_AUTOCALEMP = 0x19;
constexpr uint8_t REG_FEEDBACK = 0x1A;
constexpr uint8_t REG_CONTROL1 = 0x1B;
constexpr uint8_t REG_CONTROL2 = 0x1C;
constexpr uint8_t REG_CONTROL3 = 0x1D;
constexpr uint8_t REG_CONTROL4 = 0x1E;
constexpr uint8_t REG_CONTROL5 = 0x1F;
constexpr uint8_t REG_OL_LRA_PERIOD = 0x20;
constexpr uint8_t REG_VBAT = 0x21;
constexpr uint8_t REG_LRA_PERIOD = 0x22;

constexpr uint8_t MODE_INTERNAL_TRIGGER = 0x00;
constexpr uint8_t MODE_AUTO_CALIBRATE = 0x07;
constexpr uint8_t MODE_STANDBY = 0x40;
constexpr uint8_t MODE_DEV_RESET = 0x80;

constexpr uint8_t LIBRARY_LRA = 0x06;

// LRA-ZA-1040 (2.0 V RMS, 200 mA, measured F0 = 172.1 Hz) closed-loop
// parameters on XIAO 3V3 (SGM2040-3.3 rated 250 mA max).
//
// DRIVE_TIME = round((500 / 172.1 - 0.5) / 0.1) = 24 (0x18 -> 2.9 ms / 172.41 Hz).
// OL_LRA_PERIOD = round((1e6 / 172.1) / 98.46) = 59 (0x3B -> 172.14 Hz).
// At SAMPLE_TIME = 300 us (0x1C[5:4] = 3), D = 1 - (4*300us + 300us)*172.1 = 0.7419,
// sqrt(D) = 0.8613 -> V_AVG = 2.0 * 0.8613 = 1.723 V -> RATED_VOLTAGE = 84 (0x54).
// OD_CLAMP = 21.22 mV/LSB:
// - Runtime playback uses 0x80 (2.72 V peak) — safe headroom below 0x85 which
//   held 3.29 V rock-solid on XIAO 3V3 under load.
// - Calibration uses 0x85 (2.83 V peak = 2.0 Vrms * sqrt(2)) so the closed-loop
//   auto-cal engine has full headroom above active drive.
constexpr uint8_t RATED_VOLTAGE_NORMAL = 0x54;
constexpr uint8_t OD_CLAMP_NORMAL = 0x80;
constexpr uint8_t OD_CLAMP_CALIBRATION = 0x85;

// Throttled drive levels below 3.65 V VBAT to prevent late-discharge LDO
// dropout or nRF52840 BOR resets (~1.70 V RMS, ~2.21 V peak).
constexpr float LOW_VBAT_THROTTLE_V = 3.65F;
constexpr uint8_t RATED_VOLTAGE_LOW_VBAT = 0x46;
constexpr uint8_t OD_CLAMP_LOW_VBAT = 0x68;

constexpr uint8_t FEEDBACK_LRA_BIT = 0x80;
constexpr uint8_t FEEDBACK_BEMF_GAIN_MASK = 0x03;
constexpr uint8_t FEEDBACK_LRA_BASE = 0xB6; // LRA=1, brake=4x, gain=med, bemf=20x
constexpr uint8_t CONTROL1_LRA_172HZ = 0x98; // STARTUP_BOOST=1, DRIVE_TIME=0x18
constexpr uint8_t CONTROL2_LRA_DEFAULT = 0xFF; // 300us sample, 75us blank/idiss
constexpr uint8_t CONTROL2_LRA_FALLBACK = 0xFA; // 300us sample, 50us blank/idiss
constexpr uint8_t CONTROL2_LRA_LEGACY = 0xF5; // 300us sample, 25us blank/idiss
constexpr uint8_t CONTROL3_LRA_CLOSED_LOOP = 0x80; // closed-loop LRA, supply comp on
constexpr uint8_t CONTROL4_AUTO_CAL_1000MS = 0x30; // 1000-1200 ms; OTP_PROGRAM bit 0 = 0
constexpr uint8_t OL_LRA_PERIOD_172HZ = 0x3B;

static_assert(
    (CONTROL4_AUTO_CAL_1000MS & 0x01U) == 0,
    "Never set DRV2605L CONTROL4 OTP_PROGRAM bit"
);

constexpr uint8_t STATUS_DIAG_RESULT_MASK = 0x08;
constexpr uint8_t STATUS_FB_STS_MASK = 0x04;
constexpr uint8_t STATUS_OVER_TEMP_MASK = 0x02;
constexpr uint8_t STATUS_OC_DETECT_MASK = 0x01;
constexpr uint8_t STATUS_FAULT_MASK =
    STATUS_DIAG_RESULT_MASK | STATUS_OVER_TEMP_MASK | STATUS_OC_DETECT_MASK;
constexpr uint8_t STATUS_CAL_CLEAN_MASK =
    STATUS_FAULT_MASK | STATUS_FB_STS_MASK;

constexpr float LRA_PERIOD_STEP_US = 98.46F;
constexpr float DRV_VBAT_FULL_SCALE_V = 5.6F;
constexpr uint8_t CAL_TEST_BUZZ_EFFECT = 14; // Strong Buzz 100%

// Atomic InternalFS calibration storage.
constexpr char CAL_DIR[] = "/haptic";
constexpr char CAL_PATH[] = "/haptic/cal.bin";
constexpr char CAL_TMP_PATH[] = "/haptic/cal.tmp";
constexpr uint32_t CAL_MAGIC = 0x4843414CUL; // "HCAL"
constexpr uint16_t CAL_VERSION = 2;

struct CalibrationRecord {
    uint32_t magic;
    uint16_t version;
    uint8_t comp;
    uint8_t bemf;
    uint8_t bemfGain;
    uint8_t control2;
    uint8_t reserved[2];
    uint32_t crc32;
};

static_assert(
    sizeof(CalibrationRecord) == 16,
    "CalibrationRecord layout changed"
);

struct PatternSpec {
    uint8_t slots[MAX_WAVEFORM_SLOTS];
    uint8_t length;
};

// DRV2605L 8-slot hardware sequencer patterns (Library 6, 100% buzz/alert
// primitives + wait slots 0x80 | (ms / 10)).
constexpr PatternSpec PATTERN_SPECS[] = {
    {{47, 0x8F, 47, 0}, 4},                   // Default: short-pause-short
    {{14, 0x8A, 14, 0}, 4},                   // Important: strong double buzz
    {{47, 0x8F, 15, 0}, 4},                   // Gmail: short-long
    {{15, 0x94, 15, 0}, 4},                   // Calendar: long-pause-long
    {{14, 0}, 2},                             // ChatGpt: strong buzz
    {{14, 0x94, 47, 0}, 4},                   // Discord: strong-pause-buzz
    {{47, 0x8C, 47, 0x8C, 47, 0}, 6},         // Telegram: triple buzz
    {{15, 0x94, 15, 0x94, 15, 0}, 6},         // IncomingCall: triple 750 ms alert
    {{15, 0x8F, 47, 0}, 4},                   // MissedCall: long-short 100%
    {{47, 0x88, 14, 0}, 4},                   // Nudge: tight warm double-heartbeat
};

constexpr size_t PATTERN_COUNT =
    sizeof(PATTERN_SPECS) / sizeof(PATTERN_SPECS[0]);

static_assert(
    PATTERN_COUNT == static_cast<size_t>(HapticPattern::Nudge) + 1,
    "PATTERN_SPECS must match HapticPattern enum"
);

enum class HapticState : uint8_t {
    Standby = 0,
    Playing = 1,
    AwaitingStandby = 2,
};

enum class QueueItemKind : uint8_t {
    Effect = 0,
    Pattern = 1,
};

struct QueueItem {
    QueueItemKind kind;
    uint8_t id;
};

HapticDriver_DRV2605 haptic;
SemaphoreHandle_t hapticMutex = nullptr;
TaskHandle_t loopTaskHandle = nullptr;

// Shared cross-task state: queue fields are only accessed under hapticMutex;
// atomic flags are safe for lock-free reads from any task.
QueueItem itemQueue[QUEUE_CAPACITY] = {};
uint8_t queueHead = 0;
uint8_t queueTail = 0;
uint8_t queuedCount = 0;
std::atomic<bool> hapticNeedsService(false);
std::atomic<bool> hapticActive(false);

// Loop-task-only state (never touched from AncsCb).
bool hapticAvailable = false;
bool i2cActive = false;
bool fsReady = false;
HapticState hapticState = HapticState::Standby;
QueueItem pendingItem = {QueueItemKind::Effect, 0};
bool pendingItemValid = false;
uint8_t pendingRetryCount = 0;
uint16_t activeItemCode = 0;
bool activeIsProgrammaticStop = false;
unsigned long playbackStartedAt = 0;
unsigned long playbackTimeoutMs = MIN_PLAYBACK_TIMEOUT_MS;
unsigned long lastStandbyAttemptAt = 0;
uint8_t standbyFailureCount = 0;
bool standbyFailureReported = false;
bool retryBackoffActive = false;
unsigned long nextRetryAt = 0;

// Cached DRV2605L calibration and applied voltage tier (loop-task-only).
bool hasCalibration = false;
bool calibrationDirty = false;
uint8_t calComp = 0;
uint8_t calBemf = 0;
uint8_t calBemfGain = FEEDBACK_LRA_BASE & FEEDBACK_BEMF_GAIN_MASK;
uint8_t calControl2 = CONTROL2_LRA_DEFAULT;
uint8_t appliedRatedV = RATED_VOLTAGE_NORMAL;
uint8_t appliedOdClamp = OD_CLAMP_NORMAL;

uint32_t computeCrc32(const void *data, size_t length)
{
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & 1UL) != 0) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

bool waitInteractiveSerialSpace(size_t bytes)
{
    if (!Serial) {
        return false;
    }

    if (diagnostics::serialReadyFor(bytes)) {
        return true;
    }

    const unsigned long startedAt = millis();
    while (Serial && millis() - startedAt < 20) {
        crashLog::feedWatchdogIfRunning();
        delay(2);
        if (diagnostics::serialReadyFor(bytes)) {
            return true;
        }
    }

    return diagnostics::serialReadyFor(bytes);
}

void printHexByteInline(uint8_t value)
{
    if (value < 0x10) {
        Serial.print('0');
    }
    Serial.print(value, HEX);
}

uint16_t encodeItemCode(const QueueItem &item)
{
    if (item.kind == QueueItemKind::Pattern) {
        return static_cast<uint16_t>(0x0100U | item.id);
    }
    return item.id;
}

uint8_t encodeStatusByte(const QueueItem &item)
{
    if (item.kind == QueueItemKind::Pattern) {
        return static_cast<uint8_t>(0x80U | (item.id & 0x7FU));
    }
    return item.id;
}

crashLog::TaskTag currentCallerTaskTag()
{
    if (
        loopTaskHandle != nullptr
        && xTaskGetCurrentTaskHandle() == loopTaskHandle
    ) {
        return crashLog::TaskTag::Loop;
    }
    return crashLog::TaskTag::AncsCb;
}

unsigned long estimateEffectDurationMs(uint8_t effectId)
{
    if (effectId == PROGRAMMATIC_STOP_EFFECT_ID) {
        return PROGRAMMATIC_STOP_DURATION_MS;
    }
    if (effectId == 16 || (effectId >= 70 && effectId <= 117)) {
        return 1000;
    }
    if (effectId == 15) {
        return 750;
    }
    if (effectId == 14 || effectId == 47 || effectId == 48) {
        return 250;
    }
    if (effectId == 52) {
        return 500;
    }
    return 300;
}

unsigned long computeSequenceTimeoutMs(
    const uint8_t *slots,
    uint8_t length,
    bool isProgrammaticStop
)
{
    if (isProgrammaticStop) {
        return PROGRAMMATIC_STOP_DURATION_MS;
    }

    unsigned long expectedMs = 0;
    for (uint8_t i = 0; i < length; ++i) {
        const uint8_t entry = slots[i];
        if (entry == 0) {
            break;
        }
        if ((entry & 0x80U) != 0) {
            expectedMs += static_cast<unsigned long>(entry & 0x7FU) * 10UL;
        } else {
            expectedMs += estimateEffectDurationMs(entry);
        }
    }

    const unsigned long withMargin = expectedMs + PLAYBACK_TIMEOUT_MARGIN_MS;
    return withMargin > MIN_PLAYBACK_TIMEOUT_MS
        ? withMargin
        : MIN_PLAYBACK_TIMEOUT_MS;
}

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

    if (diagnostics::serialReadyFor(56)) {
        Serial.println(F("[HAPTIC] SDA held low; running I2C bus recovery"));
    }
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
        if (diagnostics::serialReadyFor(36)) {
            Serial.println(F("[HAPTIC] I2C bus recovered"));
        }
    } else if (diagnostics::serialReadyFor(56)) {
        Serial.println(F("[HAPTIC] I2C bus still held low after recovery"));
    }
}

void sleepI2cBus()
{
    if (!i2cActive) {
        return;
    }

    Wire.end();

    // Disconnect TWIM0 pins and power-cycle TWIM0 per Nordic nRF52840
    // Errata 89 so the idle EasyDMA/HFCLK draw (~400 uA) is released while
    // the DRV2605L sits in standby.
    NRF_TWIM0->PSEL.SCL = 0xFFFFFFFFUL;
    NRF_TWIM0->PSEL.SDA = 0xFFFFFFFFUL;
    *(volatile uint32_t *)0x40003FFC = 0;
    (void)*(volatile uint32_t *)0x40003FFC;
    *(volatile uint32_t *)0x40003FFC = 1;

    pinMode(SENSOR_SDA_PIN, INPUT_PULLUP);
    pinMode(SENSOR_SCL_PIN, INPUT_PULLUP);
    i2cActive = false;
}

void wakeI2cBus()
{
    if (i2cActive) {
        return;
    }

    Wire.setPins(SENSOR_SDA_PIN, SENSOR_SCL_PIN);
    Wire.begin();
    i2cActive = true;
}

void signalHapticError()
{
    diagnostics::blinkLed(
        LED_RED,
        1,
        diagnostics::LedFeedback::Essential
    );
}

bool writeRegChecked(uint8_t reg, uint8_t value)
{
    return haptic.writeReg(reg, value) == 0;
}

uint8_t expectedFeedbackReg()
{
    if (!hasCalibration) {
        return FEEDBACK_LRA_BASE;
    }
    return static_cast<uint8_t>(
        (FEEDBACK_LRA_BASE & ~FEEDBACK_BEMF_GAIN_MASK)
        | (calBemfGain & FEEDBACK_BEMF_GAIN_MASK)
    );
}

bool applyLraConfiguration(
    uint8_t ratedV,
    uint8_t odClamp,
    bool applyCalValues,
    uint8_t control2Override = 0
)
{
    if (!writeRegChecked(REG_LIBRARY, LIBRARY_LRA)) return false;
    if (!writeRegChecked(REG_OVERDRIVE, 0x00)) return false;
    if (!writeRegChecked(REG_SUSTAINPOS, 0x00)) return false;
    if (!writeRegChecked(REG_SUSTAINNEG, 0x00)) return false;
    if (!writeRegChecked(REG_BREAK, 0x00)) return false;
    if (!writeRegChecked(REG_RATEDV, ratedV)) return false;
    if (!writeRegChecked(REG_CLAMPV, odClamp)) return false;

    if (applyCalValues && hasCalibration) {
        if (!writeRegChecked(REG_AUTOCALCOMP, calComp)) return false;
        if (!writeRegChecked(REG_AUTOCALEMP, calBemf)) return false;
    }

    const uint8_t feedbackVal = applyCalValues
        ? expectedFeedbackReg()
        : FEEDBACK_LRA_BASE;
    const uint8_t control2Val = control2Override != 0
        ? control2Override
        : ((applyCalValues && hasCalibration)
               ? calControl2
               : CONTROL2_LRA_DEFAULT);

    if (!writeRegChecked(REG_FEEDBACK, feedbackVal)) return false;
    if (!writeRegChecked(REG_CONTROL1, CONTROL1_LRA_172HZ)) return false;
    if (!writeRegChecked(REG_CONTROL2, control2Val)) return false;
    if (!writeRegChecked(REG_CONTROL3, CONTROL3_LRA_CLOSED_LOOP)) return false;
    if (!writeRegChecked(REG_CONTROL4, CONTROL4_AUTO_CAL_1000MS)) return false;
    if (!writeRegChecked(REG_OL_LRA_PERIOD, OL_LRA_PERIOD_172HZ)) return false;

    appliedRatedV = ratedV;
    appliedOdClamp = odClamp;
    if (applyCalValues) {
        calibrationDirty = false;
    }
    return true;
}

bool ensureConfiguredForPlayback()
{
    const float vbat = batteryManager::lastVoltage();
    const bool throttle = (vbat > 0.0F && vbat < LOW_VBAT_THROTTLE_V);
    const uint8_t targetRatedV =
        throttle ? RATED_VOLTAGE_LOW_VBAT : RATED_VOLTAGE_NORMAL;
    const uint8_t targetOdClamp =
        throttle ? OD_CLAMP_LOW_VBAT : OD_CLAMP_NORMAL;

    const int feedbackRead = haptic.readReg(REG_FEEDBACK);
    const int ratedRead = haptic.readReg(REG_RATEDV);
    if (feedbackRead < 0 || ratedRead < 0) {
        return false;
    }

    const bool uvloOrPorReset =
        ((static_cast<uint8_t>(feedbackRead) & FEEDBACK_LRA_BIT) == 0)
        || (static_cast<uint8_t>(ratedRead) != appliedRatedV);

    if (uvloOrPorReset || calibrationDirty) {
        if (uvloOrPorReset && diagnostics::serialReadyFor(60)) {
            Serial.println(
                F("[HAPTIC] UVLO/POR reset detected; re-applying LRA config")
            );
        }
        // A DRV2605L UVLO reset restores MODE = STANDBY (0x40); re-exit standby
        // before reloading LRA registers.
        if (!writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)) {
            return false;
        }
        return applyLraConfiguration(targetRatedV, targetOdClamp, true);
    }

    if (targetRatedV != appliedRatedV || targetOdClamp != appliedOdClamp) {
        if (!writeRegChecked(REG_RATEDV, targetRatedV)) return false;
        if (!writeRegChecked(REG_CLAMPV, targetOdClamp)) return false;
        appliedRatedV = targetRatedV;
        appliedOdClamp = targetOdClamp;
    }

    return true;
}

float decodeDrvVbatVolts(uint8_t raw)
{
    return (static_cast<float>(raw) * DRV_VBAT_FULL_SCALE_V) / 255.0F;
}

bool isValidSavedControl2(uint8_t value)
{
    return value == CONTROL2_LRA_DEFAULT
        || value == CONTROL2_LRA_FALLBACK
        || value == CONTROL2_LRA_LEGACY;
}

bool saveCalibrationAtomic(
    uint8_t comp,
    uint8_t bemf,
    uint8_t bemfGain,
    uint8_t control2
)
{
    if (!fsReady) {
        fsReady = InternalFS.begin();
    }
    if (!fsReady) {
        return false;
    }

    if (!InternalFS.exists(CAL_DIR)) {
        if (!InternalFS.mkdir(CAL_DIR)) {
            return false;
        }
    }

    CalibrationRecord record = {};
    record.magic = CAL_MAGIC;
    record.version = CAL_VERSION;
    record.comp = comp;
    record.bemf = bemf;
    record.bemfGain = bemfGain & FEEDBACK_BEMF_GAIN_MASK;
    record.control2 = control2;
    record.crc32 = computeCrc32(&record, offsetof(CalibrationRecord, crc32));

    crashLog::feedWatchdogIfRunning();

    // Adafruit_LittleFS FILE_O_WRITE appends if a file exists, so remove only
    // the temporary path first; live CAL_PATH remains intact until rename().
    InternalFS.remove(CAL_TMP_PATH);
    File file = InternalFS.open(CAL_TMP_PATH, FILE_O_WRITE);
    if (!file) {
        return false;
    }

    const size_t written = file.write(
        reinterpret_cast<const uint8_t *>(&record),
        sizeof(record)
    );
    file.close();

    if (written != sizeof(record)) {
        InternalFS.remove(CAL_TMP_PATH);
        return false;
    }

    crashLog::feedWatchdogIfRunning();
    const bool renamed = InternalFS.rename(CAL_TMP_PATH, CAL_PATH);
    if (!renamed) {
        InternalFS.remove(CAL_TMP_PATH);
    }
    return renamed;
}

void awaitStandby(unsigned long now)
{
    activeItemCode = 0;
    activeIsProgrammaticStop = false;
    hapticState = HapticState::AwaitingStandby;
    crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);
    hapticNeedsService.store(true, std::memory_order_release);
    lastStandbyAttemptAt = now - STANDBY_RETRY_MS;
}

bool dequeueNextItem()
{
    if (
        xSemaphoreTake(
            hapticMutex,
            pdMS_TO_TICKS(HAPTIC_LOOP_MUTEX_TIMEOUT_MS)
        ) != pdTRUE
    ) {
        return false;
    }

    if (queuedCount == 0) {
        xSemaphoreGive(hapticMutex);
        return false;
    }

    pendingItem = itemQueue[queueHead];
    queueHead = static_cast<uint8_t>((queueHead + 1U) % QUEUE_CAPACITY);
    --queuedCount;
    pendingItemValid = true;
    pendingRetryCount = 0;
    xSemaphoreGive(hapticMutex);
    return true;
}

void clearIdleFlagsIfQueueEmpty()
{
    if (
        xSemaphoreTake(
            hapticMutex,
            pdMS_TO_TICKS(HAPTIC_LOOP_MUTEX_TIMEOUT_MS)
        ) != pdTRUE
    ) {
        return;
    }

    if (queuedCount == 0 && !pendingItemValid) {
        hapticActive.store(false, std::memory_order_release);
        hapticNeedsService.store(false, std::memory_order_release);
    }

    xSemaphoreGive(hapticMutex);
}

bool isPatternAlreadyQueuedLocked(uint8_t patternId)
{
    for (uint8_t i = 0; i < queuedCount; ++i) {
        const uint8_t idx =
            static_cast<uint8_t>((queueHead + i) % QUEUE_CAPACITY);
        if (
            itemQueue[idx].kind == QueueItemKind::Pattern
            && itemQueue[idx].id == patternId
        ) {
            return true;
        }
    }
    return false;
}

void enqueueItem(const QueueItem &item)
{
    if (!hapticAvailable || hapticMutex == nullptr) {
        return;
    }

    const crashLog::TaskTag callerTag = currentCallerTaskTag();
    const uint16_t itemCode = encodeItemCode(item);

    if (
        xSemaphoreTake(
            hapticMutex,
            pdMS_TO_TICKS(HAPTIC_MUTEX_TIMEOUT_MS)
        ) != pdTRUE
    ) {
        if (diagnostics::serialReadyFor(48)) {
            Serial.println(F("[HAPTIC] Could not lock queue (timeout)"));
        }
        return;
    }

    // Coalesce duplicate pending patterns so notification bursts do not queue
    // dozens of back-to-back vibrations.
    if (
        item.kind == QueueItemKind::Pattern
        && isPatternAlreadyQueuedLocked(item.id)
    ) {
        hapticActive.store(true, std::memory_order_release);
        hapticNeedsService.store(true, std::memory_order_release);
        xSemaphoreGive(hapticMutex);
        diagnostics::wakeLoop();
        return;
    }

    if (queuedCount >= QUEUE_CAPACITY) {
        xSemaphoreGive(hapticMutex);
        crashLog::recordEvent(
            crashLog::EventType::HapticQueueFull,
            callerTag,
            itemCode
        );
        if (diagnostics::serialReadyFor(48)) {
            Serial.print(F("[HAPTIC] Queue full; dropping "));
            Serial.println(itemCode);
        }
        return;
    }

    itemQueue[queueTail] = item;
    queueTail = static_cast<uint8_t>((queueTail + 1U) % QUEUE_CAPACITY);
    ++queuedCount;
    const uint8_t pendingCount = queuedCount;
    hapticActive.store(true, std::memory_order_release);
    hapticNeedsService.store(true, std::memory_order_release);
    xSemaphoreGive(hapticMutex);

    diagnostics::wakeLoop();

    crashLog::recordEvent(
        crashLog::EventType::HapticQueue,
        callerTag,
        itemCode,
        pendingCount
    );

    if (diagnostics::serialReadyFor(56)) {
        if (item.kind == QueueItemKind::Pattern) {
            Serial.print(F("[HAPTIC] Queued pattern "));
        } else {
            Serial.print(F("[HAPTIC] Queued effect "));
        }
        Serial.print(item.id);
        Serial.print(F("; pending "));
        Serial.println(pendingCount);
    }
}

bool startHardwareSequence(
    const QueueItem &item,
    unsigned long now,
    unsigned long &outTimeoutMs,
    bool &outProgrammaticStop
)
{
    uint8_t slots[MAX_WAVEFORM_SLOTS] = {};
    uint8_t slotCount = 0;
    outProgrammaticStop = false;

    if (item.kind == QueueItemKind::Pattern) {
        if (item.id >= PATTERN_COUNT) {
            return false;
        }
        const PatternSpec &spec = PATTERN_SPECS[item.id];
        slotCount = spec.length;
        memcpy(slots, spec.slots, slotCount);
    } else {
        if (item.id < 1 || item.id > MAX_ROM_EFFECT_ID) {
            return false;
        }
        slots[0] = item.id;
        slots[1] = 0;
        slotCount = 2;
        outProgrammaticStop = (item.id == PROGRAMMATIC_STOP_EFFECT_ID);
    }

    outTimeoutMs =
        computeSequenceTimeoutMs(slots, slotCount, outProgrammaticStop);

    wakeI2cBus();

    if (hapticState == HapticState::Standby) {
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cWake);
        if (!writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)) {
            if (diagnostics::serialReadyFor(40)) {
                Serial.println(F("[HAPTIC] Could not leave standby"));
            }
            return false;
        }
    }

    if (!ensureConfiguredForPlayback()) {
        if (diagnostics::serialReadyFor(48)) {
            Serial.println(F("[HAPTIC] LRA configuration check failed"));
        }
        return false;
    }

    if (diagnostics::serialReadyFor(44)) {
        if (item.kind == QueueItemKind::Pattern) {
            Serial.print(F("[HAPTIC] Playing pattern "));
        } else {
            Serial.print(F("[HAPTIC] Playing effect "));
        }
        Serial.println(item.id);
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cPlay);
    if (haptic.writeRegBuff(REG_WAVESEQ1, slots, slotCount) != 0) {
        if (diagnostics::serialReadyFor(44)) {
            Serial.println(F("[HAPTIC] Sequence write failed"));
        }
        return false;
    }

    if (!writeRegChecked(REG_GO, 1)) {
        if (diagnostics::serialReadyFor(40)) {
            Serial.println(F("[HAPTIC] GO trigger failed"));
        }
        return false;
    }

    playbackStartedAt = now;
    playbackTimeoutMs = outTimeoutMs;
    activeItemCode = encodeItemCode(item);
    activeIsProgrammaticStop = outProgrammaticStop;
    standbyFailureCount = 0;
    standbyFailureReported = false;
    hapticState = HapticState::Playing;
    crashLog::setHapticStatus(
        static_cast<uint8_t>(hapticState),
        encodeStatusByte(item)
    );
    crashLog::recordEvent(
        crashLog::EventType::HapticPlay,
        crashLog::TaskTag::Loop,
        activeItemCode,
        1
    );
    hapticNeedsService.store(true, std::memory_order_release);
    return true;
}

bool tryStartPendingItem(unsigned long now, bool &signalError)
{
    if (!pendingItemValid) {
        return true;
    }

    unsigned long timeoutMs = MIN_PLAYBACK_TIMEOUT_MS;
    bool programmaticStop = false;
    if (startHardwareSequence(pendingItem, now, timeoutMs, programmaticStop)) {
        pendingItemValid = false;
        pendingRetryCount = 0;
        retryBackoffActive = false;
        return true;
    }

    const uint16_t failedCode = encodeItemCode(pendingItem);
    crashLog::recordEvent(
        crashLog::EventType::HapticPlay,
        crashLog::TaskTag::Loop,
        failedCode,
        0
    );

    ++pendingRetryCount;
    if (pendingRetryCount < MAX_PLAY_ATTEMPTS) {
        // Recover I2C once and retry after a short backoff instead of hammering
        // the bus on the same tick.
        sleepI2cBus();
        recoverI2cBus();
        hapticState = HapticState::Standby;
        crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);
        retryBackoffActive = true;
        nextRetryAt = now + PLAY_RETRY_BACKOFF_MS;
        hapticNeedsService.store(true, std::memory_order_release);
        return false;
    }

    if (diagnostics::serialReadyFor(56)) {
        Serial.print(F("[HAPTIC] Dropping item "));
        Serial.print(failedCode);
        Serial.println(F(" after repeated failures"));
    }
    pendingItemValid = false;
    pendingRetryCount = 0;
    signalError = true;
    awaitStandby(now);
    return false;
}

struct CalibrationPassResult {
    bool i2cOk;
    bool completed;
    bool timedOut;
    bool vbatSampled;
    unsigned long elapsedMs;
    uint8_t status;
    uint8_t comp;
    uint8_t bemf;
    uint8_t feedback;
    uint8_t vbatCal;
    uint8_t ratedV;
    uint8_t odClamp;
    uint8_t ctrl1;
    uint8_t ctrl2;
    uint8_t ctrl3;
    uint8_t ctrl4;
    uint8_t ctrl5;
    uint8_t olLra;
};

void printStatusLine(uint8_t statusByte)
{
    if (!waitInteractiveSerialSpace(64)) {
        return;
    }
    Serial.print(F("[HAPTIC]   STATUS=0x"));
    printHexByteInline(statusByte);
    Serial.print(F(" DIAG="));
    Serial.print((statusByte & STATUS_DIAG_RESULT_MASK) ? 1 : 0);
    Serial.print(F(" FB="));
    Serial.print((statusByte & STATUS_FB_STS_MASK) ? 1 : 0);
    Serial.print(F(" OT="));
    Serial.print((statusByte & STATUS_OVER_TEMP_MASK) ? 1 : 0);
    Serial.print(F(" OC="));
    Serial.println((statusByte & STATUS_OC_DETECT_MASK) ? 1 : 0);
}

void printPassSummary(uint8_t passNumber, uint8_t targetCtrl2, const CalibrationPassResult &res)
{
    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC] Pass "));
        Serial.print(passNumber);
        Serial.print(F(" (CTRL2=0x"));
        printHexByteInline(targetCtrl2);
        Serial.print(F("): "));
        if (!res.i2cOk) {
            Serial.println(F("I2C error"));
        } else if (res.timedOut) {
            Serial.print(F("TIMEOUT t="));
            Serial.print(res.elapsedMs);
            Serial.println(F("ms"));
        } else {
            Serial.print(F("t="));
            Serial.print(res.elapsedMs);
            Serial.println(F("ms"));
        }
    }

    if (!res.i2cOk) {
        return;
    }

    printStatusLine(res.status);

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC]   COMP=0x"));
        printHexByteInline(res.comp);
        Serial.print(F(" BEMF=0x"));
        printHexByteInline(res.bemf);
        Serial.print(F(" FB_REG=0x"));
        printHexByteInline(res.feedback);
        Serial.print(F(" (gain="));
        Serial.print(res.feedback & FEEDBACK_BEMF_GAIN_MASK);
        Serial.println(')');
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC]   VBAT_CAL=0x"));
        printHexByteInline(res.vbatCal);
        Serial.print(F(" ("));
        Serial.print(decodeDrvVbatVolts(res.vbatCal), 2);
        Serial.println(F(" V)"));
    }
}

void printFullRegisterDump(const CalibrationPassResult &res)
{
    if (!res.i2cOk) {
        return;
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC]   RATEDV=0x"));
        printHexByteInline(res.ratedV);
        Serial.print(F(" OD_CLAMP=0x"));
        printHexByteInline(res.odClamp);
        Serial.print(F(" CTRL1=0x"));
        printHexByteInline(res.ctrl1);
        Serial.print(F(" CTRL2=0x"));
        printHexByteInline(res.ctrl2);
        Serial.println();
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC]   CTRL3=0x"));
        printHexByteInline(res.ctrl3);
        Serial.print(F(" CTRL4=0x"));
        printHexByteInline(res.ctrl4);
        Serial.print(F(" CTRL5=0x"));
        printHexByteInline(res.ctrl5);
        Serial.print(F(" OL_LRA=0x"));
        printHexByteInline(res.olLra);
        Serial.println();
    }
}

bool readRegByte(uint8_t reg, uint8_t &outVal)
{
    const int val = haptic.readReg(reg);
    if (val < 0) {
        return false;
    }
    outVal = static_cast<uint8_t>(val & 0xFF);
    return true;
}

void runSingleCalibrationPass(
    uint8_t passNumber,
    uint8_t control2Val,
    CalibrationPassResult &out
)
{
    out = {};

    if (!writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)) {
        printPassSummary(passNumber, control2Val, out);
        return;
    }
    delay(1);

    if (
        !applyLraConfiguration(
            RATED_VOLTAGE_NORMAL,
            OD_CLAMP_CALIBRATION,
            false,
            control2Val
        )
    ) {
        printPassSummary(passNumber, control2Val, out);
        return;
    }

    // Clear any stale FB_STS / DIAG_RESULT before triggering auto-calibration.
    (void)haptic.readReg(REG_STATUS);

    if (
        !writeRegChecked(REG_MODE, MODE_AUTO_CALIBRATE)
        || !writeRegChecked(REG_GO, 1)
    ) {
        printPassSummary(passNumber, control2Val, out);
        return;
    }

    const unsigned long calStartedAt = millis();
    int goVal = 1;
    while (millis() - calStartedAt < AUTO_CAL_TIMEOUT_MS) {
        crashLog::feedWatchdogIfRunning();
        delay(10);
        const unsigned long elapsed = millis() - calStartedAt;
        goVal = haptic.readReg(REG_GO);
        if (goVal <= 0) {
            break;
        }
        if (!out.vbatSampled && elapsed >= 100) {
            const int vbatRead = haptic.readReg(REG_VBAT);
            if (vbatRead >= 0) {
                out.vbatCal = static_cast<uint8_t>(vbatRead & 0xFF);
                out.vbatSampled = true;
            }
        }
    }

    out.elapsedMs = millis() - calStartedAt;

    if (!out.vbatSampled) {
        const int vbatRead = haptic.readReg(REG_VBAT);
        if (vbatRead >= 0) {
            out.vbatCal = static_cast<uint8_t>(vbatRead & 0xFF);
            out.vbatSampled = true;
        }
    }

    if (goVal != 0) {
        (void)writeRegChecked(REG_GO, 0);
        out.timedOut = true;
    }

    out.i2cOk =
        readRegByte(REG_STATUS, out.status)
        && readRegByte(REG_AUTOCALCOMP, out.comp)
        && readRegByte(REG_AUTOCALEMP, out.bemf)
        && readRegByte(REG_FEEDBACK, out.feedback)
        && readRegByte(REG_RATEDV, out.ratedV)
        && readRegByte(REG_CLAMPV, out.odClamp)
        && readRegByte(REG_CONTROL1, out.ctrl1)
        && readRegByte(REG_CONTROL2, out.ctrl2)
        && readRegByte(REG_CONTROL3, out.ctrl3)
        && readRegByte(REG_CONTROL4, out.ctrl4)
        && readRegByte(REG_CONTROL5, out.ctrl5)
        && readRegByte(REG_OL_LRA_PERIOD, out.olLra);
    out.completed = out.i2cOk && !out.timedOut;

    printPassSummary(passNumber, control2Val, out);
}

void runDiagnosticBuzz()
{
    uint8_t lraPeriod = 0;
    uint8_t vbatBuzz = 0;
    bool buzzVbatSampled = false;
    uint8_t buzzStatus = 0;
    bool buzzStatusOk = false;

    // Clear stale FB_STS before measuring live Effect 14 playback behavior.
    (void)haptic.readReg(REG_STATUS);

    uint8_t buzzSlots[2] = {CAL_TEST_BUZZ_EFFECT, 0};
    if (
        writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)
        && haptic.writeRegBuff(REG_WAVESEQ1, buzzSlots, sizeof(buzzSlots)) == 0
        && writeRegChecked(REG_GO, 1)
    ) {
        const unsigned long buzzStartedAt = millis();
        bool periodSampled = false;
        while (millis() - buzzStartedAt < CAL_BUZZ_TIMEOUT_MS) {
            crashLog::feedWatchdogIfRunning();
            delay(10);
            const unsigned long elapsed = millis() - buzzStartedAt;
            if (!periodSampled && elapsed >= 60) {
                const int periodRead = haptic.readReg(REG_LRA_PERIOD);
                if (periodRead > 0) {
                    lraPeriod = static_cast<uint8_t>(periodRead & 0xFF);
                    periodSampled = true;
                }
                const int vbatRead = haptic.readReg(REG_VBAT);
                if (vbatRead >= 0) {
                    vbatBuzz = static_cast<uint8_t>(vbatRead & 0xFF);
                    buzzVbatSampled = true;
                }
            }
            const int buzzGo = haptic.readReg(REG_GO);
            if (buzzGo <= 0) {
                break;
            }
        }
        if (lraPeriod == 0) {
            const int periodRead = haptic.readReg(REG_LRA_PERIOD);
            if (periodRead > 0) {
                lraPeriod = static_cast<uint8_t>(periodRead & 0xFF);
            }
        }
        if (!buzzVbatSampled) {
            const int vbatRead = haptic.readReg(REG_VBAT);
            if (vbatRead >= 0) {
                vbatBuzz = static_cast<uint8_t>(vbatRead & 0xFF);
            }
        }
        buzzStatusOk = readRegByte(REG_STATUS, buzzStatus);
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC] Buzz P14: LRA_PERIOD=0x"));
        printHexByteInline(lraPeriod);
        Serial.print(F(" ("));
        Serial.print(lraPeriod);
        if (lraPeriod > 0) {
            const float f0Hz =
                1000000.0F / (static_cast<float>(lraPeriod) * LRA_PERIOD_STEP_US);
            Serial.print(F(") F0="));
            Serial.print(f0Hz, 1);
            Serial.println(F(" Hz"));
        } else {
            Serial.println(F(") F0=n/a"));
        }
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.print(F("[HAPTIC]   VBAT_BUZZ=0x"));
        printHexByteInline(vbatBuzz);
        Serial.print(F(" ("));
        Serial.print(decodeDrvVbatVolts(vbatBuzz), 2);
        Serial.println(F(" V)"));
    }

    if (buzzStatusOk) {
        printStatusLine(buzzStatus);
    }
}

} // namespace

void begin()
{
    loopTaskHandle = xTaskGetCurrentTaskHandle();

    hapticAvailable = false;
    hapticState = HapticState::Standby;
    pendingItemValid = false;
    pendingRetryCount = 0;
    activeItemCode = 0;
    activeIsProgrammaticStop = false;
    queueHead = 0;
    queueTail = 0;
    queuedCount = 0;
    standbyFailureCount = 0;
    standbyFailureReported = false;
    retryBackoffActive = false;
    hasCalibration = false;
    calibrationDirty = false;
    calControl2 = CONTROL2_LRA_DEFAULT;
    appliedRatedV = RATED_VOLTAGE_NORMAL;
    appliedOdClamp = OD_CLAMP_NORMAL;
    hapticActive.store(false, std::memory_order_release);
    hapticNeedsService.store(false, std::memory_order_release);

    if (hapticMutex == nullptr) {
        hapticMutex = xSemaphoreCreateMutex();
    }
    if (hapticMutex == nullptr) {
        if (diagnostics::serialReadyFor(64)) {
            Serial.println(
                F("[HAPTIC] Mutex init failed; continuing without haptics")
            );
        }
        signalHapticError();
        return;
    }

    recoverI2cBus();

    if (diagnostics::serialReadyFor(40)) {
        Serial.print(F("[HAPTIC] Initializing DRV2605L... "));
    }
    const bool begun = haptic.begin(
        Wire,
        DRV2605_SLAVE_ADDRESS,
        SENSOR_SDA_PIN,
        SENSOR_SCL_PIN
    );
    i2cActive = true;

    if (!begun) {
        sleepI2cBus();
        if (diagnostics::serialReadyFor(44)) {
            Serial.println(F("failed; continuing without haptics"));
        }
        signalHapticError();
        return;
    }

    // Issue DEV_RESET so warm MCU resets never inherit stale DRV2605L state.
    if (!writeRegChecked(REG_MODE, MODE_DEV_RESET)) {
        sleepI2cBus();
        if (diagnostics::serialReadyFor(48)) {
            Serial.println(F("reset failed; continuing without haptics"));
        }
        signalHapticError();
        return;
    }
    delay(2);

    if (
        !writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)
        || !applyLraConfiguration(RATED_VOLTAGE_NORMAL, OD_CLAMP_NORMAL, false)
    ) {
        sleepI2cBus();
        if (diagnostics::serialReadyFor(52)) {
            Serial.println(F("LRA config failed; continuing without haptics"));
        }
        signalHapticError();
        return;
    }

    if (!writeRegChecked(REG_MODE, MODE_STANDBY)) {
        sleepI2cBus();
        if (diagnostics::serialReadyFor(52)) {
            Serial.println(
                F("standby init failed; continuing without haptics")
            );
        }
        signalHapticError();
        return;
    }

    sleepI2cBus();
    hapticAvailable = true;
    if (diagnostics::serialReadyFor(56)) {
        Serial.println(F("ready (LRA 172Hz 2V, standby, TWIM off)"));
    }
}

void loadSavedCalibration()
{
    if (!fsReady) {
        fsReady = InternalFS.begin();
    }
    if (!fsReady) {
        return;
    }

    File file = InternalFS.open(CAL_PATH, FILE_O_READ);
    if (!file) {
        return;
    }

    CalibrationRecord loaded = {};
    const int bytesRead = file.read(&loaded, sizeof(loaded));
    file.close();

    if (
        bytesRead != static_cast<int>(sizeof(loaded))
        || loaded.magic != CAL_MAGIC
        || loaded.version != CAL_VERSION
        || loaded.bemfGain > FEEDBACK_BEMF_GAIN_MASK
        || !isValidSavedControl2(loaded.control2)
    ) {
        if (diagnostics::serialReadyFor(52)) {
            Serial.println(F("[HAPTIC] Ignored invalid saved calibration"));
        }
        return;
    }

    const uint32_t expectedCrc =
        computeCrc32(&loaded, offsetof(CalibrationRecord, crc32));
    if (loaded.crc32 != expectedCrc) {
        if (diagnostics::serialReadyFor(52)) {
            Serial.println(F("[HAPTIC] Saved calibration CRC mismatch"));
        }
        return;
    }

    calComp = loaded.comp;
    calBemf = loaded.bemf;
    calBemfGain = loaded.bemfGain;
    calControl2 = loaded.control2;
    hasCalibration = true;
    calibrationDirty = true;

    if (diagnostics::serialReadyFor(64)) {
        Serial.print(F("[HAPTIC] Loaded cal: comp=0x"));
        printHexByteInline(calComp);
        Serial.print(F(" bemf=0x"));
        printHexByteInline(calBemf);
        Serial.print(F(" gain="));
        Serial.print(calBemfGain);
        Serial.print(F(" c2=0x"));
        printHexByteInline(calControl2);
        Serial.println();
    }
}

void playEffect(uint8_t effectId)
{
    if (effectId < 1 || effectId > MAX_ROM_EFFECT_ID) {
        return;
    }

    enqueueItem({QueueItemKind::Effect, effectId});
}

void playPattern(HapticPattern pattern)
{
    const uint8_t patternId = static_cast<uint8_t>(pattern);
    if (patternId >= PATTERN_COUNT) {
        return;
    }

    enqueueItem({QueueItemKind::Pattern, patternId});
}

bool isActive()
{
    return hapticActive.load(std::memory_order_acquire);
}

unsigned long nextWakeMs(unsigned long now)
{
    if (!hapticAvailable || !hapticNeedsService.load(std::memory_order_acquire)) {
        return IDLE_WAKE_MS;
    }

    if (hapticState == HapticState::Playing) {
        const unsigned long elapsed = now - playbackStartedAt;
        if (elapsed >= playbackTimeoutMs) {
            return 0;
        }
        const unsigned long remaining = playbackTimeoutMs - elapsed;
        return remaining < PLAYING_POLL_MS ? remaining : PLAYING_POLL_MS;
    }

    if (hapticState == HapticState::AwaitingStandby) {
        const unsigned long elapsed = now - lastStandbyAttemptAt;
        if (elapsed >= STANDBY_RETRY_MS) {
            return 0;
        }
        return STANDBY_RETRY_MS - elapsed;
    }

    if (retryBackoffActive) {
        const long remaining = static_cast<long>(nextRetryAt - now);
        if (remaining > 0) {
            return static_cast<unsigned long>(remaining);
        }
    }

    return 0;
}

bool runCalibration()
{
    if (!hapticAvailable || hapticMutex == nullptr) {
        if (waitInteractiveSerialSpace(56)) {
            Serial.println(F("[HAPTIC] Driver unavailable; cannot calibrate"));
        }
        return false;
    }

    if (waitInteractiveSerialSpace(64)) {
        Serial.println(
            F("[HAPTIC] Calibrating LRA (hold pendant in wearing posture)...")
        );
    }

    // Drain any queued alerts so calibration runs cleanly on an idle motor.
    if (
        xSemaphoreTake(
            hapticMutex,
            pdMS_TO_TICKS(HAPTIC_MUTEX_TIMEOUT_MS)
        ) == pdTRUE
    ) {
        queueHead = 0;
        queueTail = 0;
        queuedCount = 0;
        hapticActive.store(true, std::memory_order_release);
        xSemaphoreGive(hapticMutex);
    }

    pendingItemValid = false;
    pendingRetryCount = 0;
    retryBackoffActive = false;
    activeItemCode = 0;
    activeIsProgrammaticStop = false;

    crashLog::feedWatchdogIfRunning();
    wakeI2cBus();

    if (hapticState == HapticState::Playing) {
        (void)writeRegChecked(REG_GO, 0);
        delay(20);
    }

    auto finishCalibration = []() {
        (void)writeRegChecked(REG_GO, 0);
        (void)writeRegChecked(REG_MODE, MODE_STANDBY);
        sleepI2cBus();
        hapticState = HapticState::Standby;
        standbyFailureCount = 0;
        standbyFailureReported = false;
        crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);

        bool hasPending = false;
        if (
            xSemaphoreTake(
                hapticMutex,
                pdMS_TO_TICKS(HAPTIC_LOOP_MUTEX_TIMEOUT_MS)
            ) == pdTRUE
        ) {
            hasPending = (queuedCount > 0);
            hapticActive.store(hasPending, std::memory_order_release);
            hapticNeedsService.store(hasPending, std::memory_order_release);
            xSemaphoreGive(hapticMutex);
        } else {
            hapticActive.store(false, std::memory_order_release);
            hapticNeedsService.store(false, std::memory_order_release);
        }

        if (hasPending) {
            diagnostics::wakeLoop();
        }
    };

    CalibrationPassResult pass1 = {};
    runSingleCalibrationPass(1, CONTROL2_LRA_DEFAULT, pass1);

    const bool pass1Clean =
        pass1.completed && (pass1.status & STATUS_CAL_CLEAN_MASK) == 0;
    const bool pass1Valid =
        pass1.completed && (pass1.status & STATUS_FAULT_MASK) == 0;

    CalibrationPassResult pass2 = {};
    bool ranPass2 = false;
    if (!pass1Clean) {
        if (waitInteractiveSerialSpace(64)) {
            Serial.println(
                F("[HAPTIC] Retrying cal with CTRL2=0xFA (50us blank/idiss)...")
            );
        }
        ranPass2 = true;
        runSingleCalibrationPass(2, CONTROL2_LRA_FALLBACK, pass2);
    }

    const CalibrationPassResult *winner = nullptr;
    const CalibrationPassResult *diagDump = &pass1;
    uint8_t winningControl2 = CONTROL2_LRA_DEFAULT;

    if (pass1Clean) {
        winner = &pass1;
        diagDump = &pass1;
        winningControl2 = CONTROL2_LRA_DEFAULT;
    } else if (ranPass2) {
        diagDump = &pass2;
        const bool pass2Clean =
            pass2.completed && (pass2.status & STATUS_CAL_CLEAN_MASK) == 0;
        const bool pass2Valid =
            pass2.completed && (pass2.status & STATUS_FAULT_MASK) == 0;
        if (pass2Clean || pass2Valid) {
            winner = &pass2;
            winningControl2 = CONTROL2_LRA_FALLBACK;
        } else if (pass1Valid) {
            winner = &pass1;
            diagDump = &pass1;
            winningControl2 = CONTROL2_LRA_DEFAULT;
        }
    }

    printFullRegisterDump(*diagDump);

    if (winner != nullptr) {
        calComp = winner->comp;
        calBemf = winner->bemf;
        calBemfGain = winner->feedback & FEEDBACK_BEMF_GAIN_MASK;
        calControl2 = winningControl2;
        hasCalibration = true;
        calibrationDirty = false;
    }

    // Load runtime playback configuration (OD_CLAMP = 0x80) using the new
    // calibration if it succeeded, or restoring prior calibration / defaults.
    if (writeRegChecked(REG_MODE, MODE_INTERNAL_TRIGGER)) {
        delay(1);
        (void)applyLraConfiguration(RATED_VOLTAGE_NORMAL, OD_CLAMP_NORMAL, true);
    }

    // Unconditionally run a short Effect 14 diagnostic buzz so live F0,
    // VBAT under playback load, and post-buzz STATUS are always reported.
    runDiagnosticBuzz();

    if (winner == nullptr) {
        finishCalibration();
        if (waitInteractiveSerialSpace(64)) {
            Serial.println(
                F("[HAPTIC] Calibration failed (fault bit set; see dump above)")
            );
        }
        return false;
    }

    const bool saved =
        saveCalibrationAtomic(calComp, calBemf, calBemfGain, calControl2);
    finishCalibration();

    if (waitInteractiveSerialSpace(64)) {
        if (saved) {
            Serial.println(F("[HAPTIC] Calibration saved to /haptic/cal.bin"));
        } else {
            Serial.println(
                F("[HAPTIC] Calibration active in RAM; flash save failed")
            );
        }
    }

    return saved;
}

void update()
{
    if (!hapticAvailable || hapticMutex == nullptr) {
        return;
    }

    if (!hapticNeedsService.load(std::memory_order_acquire)) {
        return;
    }

    const unsigned long now = millis();
    bool signalError = false;
    bool stopProcessingThisTick = false;

    if (hapticState == HapticState::Playing) {
        wakeI2cBus();
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cIsDone);
        const int goVal = haptic.readReg(REG_GO);
        if (goVal == 0) {
            const uint16_t finishedCode = activeItemCode;
            const unsigned long elapsed = now - playbackStartedAt;
            activeItemCode = 0;
            activeIsProgrammaticStop = false;
            crashLog::recordEvent(
                crashLog::EventType::HapticDone,
                crashLog::TaskTag::Loop,
                finishedCode,
                elapsed
            );

            if (!pendingItemValid) {
                dequeueNextItem();
            }

            if (pendingItemValid) {
                if (!tryStartPendingItem(now, signalError)) {
                    stopProcessingThisTick = true;
                }
            } else {
                awaitStandby(now);
            }
        } else if (now - playbackStartedAt >= playbackTimeoutMs) {
            if (diagnostics::serialReadyFor(44)) {
                Serial.println(F("[HAPTIC] Playback timed out; stopping"));
            }
            const uint16_t timedOutCode = activeItemCode;
            if (!activeIsProgrammaticStop) {
                signalError = true;
            }
            activeItemCode = 0;
            activeIsProgrammaticStop = false;
            crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cStop);
            const bool stopped = writeRegChecked(REG_GO, 0);
            if (!stopped) {
                if (diagnostics::serialReadyFor(36)) {
                    Serial.println(F("[HAPTIC] Stop command failed"));
                }
                signalError = true;
            }
            crashLog::recordEvent(
                crashLog::EventType::HapticTimeout,
                crashLog::TaskTag::Loop,
                timedOutCode,
                stopped ? 1UL : 0UL
            );
            awaitStandby(now);
        }
    }

    if (
        hapticState == HapticState::AwaitingStandby
        && now - lastStandbyAttemptAt >= STANDBY_RETRY_MS
    ) {
        lastStandbyAttemptAt = now;
        wakeI2cBus();
        crashLog::setLoopPhase(crashLog::LoopPhase::HapticI2cStandby);
        if (writeRegChecked(REG_MODE, MODE_STANDBY)) {
            hapticState = HapticState::Standby;
            crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);
            standbyFailureCount = 0;
            standbyFailureReported = false;
            crashLog::recordEvent(
                crashLog::EventType::HapticStandby,
                crashLog::TaskTag::Loop,
                1
            );
            if (diagnostics::serialReadyFor(24)) {
                Serial.println(F("[HAPTIC] Standby"));
            }
        } else {
            ++standbyFailureCount;
            if (!standbyFailureReported) {
                if (diagnostics::serialReadyFor(48)) {
                    Serial.println(
                        F("[HAPTIC] Standby command failed; retrying")
                    );
                }
                standbyFailureReported = true;
                crashLog::recordEvent(
                    crashLog::EventType::HapticStandby,
                    crashLog::TaskTag::Loop,
                    0
                );
                signalError = true;
            }

            if (standbyFailureCount == 2) {
                sleepI2cBus();
                recoverI2cBus();
            } else if (standbyFailureCount >= MAX_STANDBY_ATTEMPTS) {
                if (diagnostics::serialReadyFor(56)) {
                    Serial.println(
                        F("[HAPTIC] Standby failed after recovery; sleeping I2C")
                    );
                }
                sleepI2cBus();
                hapticState = HapticState::Standby;
                crashLog::setHapticStatus(static_cast<uint8_t>(hapticState), 0);
                standbyFailureCount = 0;
                standbyFailureReported = false;
                retryBackoffActive = true;
                nextRetryAt = now + STANDBY_FAILURE_BACKOFF_MS;
                stopProcessingThisTick = true;
            }
        }
    }

    if (hapticState == HapticState::Standby && !stopProcessingThisTick) {
        if (retryBackoffActive && static_cast<long>(now - nextRetryAt) < 0) {
            sleepI2cBus();
        } else {
            retryBackoffActive = false;
            if (!pendingItemValid) {
                dequeueNextItem();
            }

            if (pendingItemValid) {
                (void)tryStartPendingItem(now, signalError);
            } else {
                sleepI2cBus();
                clearIdleFlagsIfQueueEmpty();
            }
        }
    }

    if (signalError) {
        signalHapticError();
    }
}

} // namespace hapticManager

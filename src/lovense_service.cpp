#include "lovense_service.h"

#include <atomic>
#include <stdio.h>
#include <string.h>

#include <Arduino.h>
#include <bluefruit.h>

#include "diagnostics.h"
#include "haptic_manager.h"

namespace lovenseService {
namespace {

// Lovense Lush 128-bit UUIDs in Nordic/Bluefruit LSB-first byte order
// (verified against BLEANCS_UUID_SERVICE in firmware.elf):
//   Service: 53300001-0023-4bd4-bbd5-a6920e4c5653
//   TX (W):  53300002-0023-4bd4-bbd5-a6920e4c5653
//   RX (N):  53300003-0023-4bd4-bbd5-a6920e4c5653
constexpr uint8_t LOVENSE_SERVICE_UUID[16] = {
    0x53, 0x56, 0x4C, 0x0E, 0x92, 0xA6, 0xD5, 0xBB,
    0xD4, 0x4B, 0x23, 0x00, 0x01, 0x00, 0x30, 0x53,
};
constexpr uint8_t LOVENSE_TX_UUID[16] = {
    0x53, 0x56, 0x4C, 0x0E, 0x92, 0xA6, 0xD5, 0xBB,
    0xD4, 0x4B, 0x23, 0x00, 0x02, 0x00, 0x30, 0x53,
};
constexpr uint8_t LOVENSE_RX_UUID[16] = {
    0x53, 0x56, 0x4C, 0x0E, 0x92, 0xA6, 0xD5, 0xBB,
    0xD4, 0x4B, 0x23, 0x00, 0x03, 0x00, 0x30, 0x53,
};

// Model 'S' = Lush, FW 300 (Lush 3), with STPIHKAL's documented Lovense MAC
// verified live with official iOS Lovense Remote alongside simultaneous ANCS.
constexpr char DEFAULT_NON_LOVENSE_NAME[] = "Notifense";
constexpr char DEVICE_TYPE_RESPONSE[] = "S:300:0082059AD3BD;";
constexpr char BATCH_RESPONSE[] = "230601;";
constexpr char STATUS_OK_RESPONSE[] = "2;";
constexpr char ACK_RESPONSE[] = "OK;";
constexpr char ERR_RESPONSE[] = "ERR;";

constexpr uint16_t MAX_CHAR_LEN = 32;
constexpr size_t COMMAND_BUFFER_CAPACITY = 64;
constexpr unsigned long NUDGE_COOLDOWN_MS = 3000;
constexpr size_t SERIAL_LOG_MIN_BYTES = 64;

static_assert(
    sizeof(DEVICE_TYPE_RESPONSE) - 1U <= 20U,
    "DeviceType response must fit in a single default-MTU ATT notification"
);

BLEService service(LOVENSE_SERVICE_UUID);
BLECharacteristic txCharacteristic(LOVENSE_TX_UUID);
BLECharacteristic rxCharacteristic(LOVENSE_RX_UUID);

bool serviceReady = false;

std::atomic<uint8_t> cachedBatteryPercent(100);
std::atomic<bool> linkSecured(false);
std::atomic<uint32_t> sessionGeneration(0);

// Accessed exclusively inside onTxWrite() on adafruit_callback_task (prio 2).
uint32_t activeSessionGeneration = 0;
char commandBuffer[COMMAND_BUFFER_CAPACITY] = {};
size_t commandLength = 0;
bool discardingOverflow = false;
bool autoSwitchOffOnDisconnect = false;
bool autoSwitchRestoreLast = false;
uint8_t lastVibrateLevel = 0;
bool hasNudged = false;
unsigned long lastNudgeAt = 0;

void sendReply(uint16_t connHandle, const char *command, const char *reply)
{
    const uint16_t length = static_cast<uint16_t>(strlen(reply));
    if (length == 0) {
        return;
    }

    rxCharacteristic.write(reply, length);
    const bool notifyOn = rxCharacteristic.notifyEnabled(connHandle);
    bool notified = false;
    if (notifyOn) {
        notified = rxCharacteristic.notify(connHandle, reply, length);
    }

    const size_t logBytes = 32U + strlen(command) + static_cast<size_t>(length);
    const size_t minSerialBytes = logBytes > SERIAL_LOG_MIN_BYTES
        ? logBytes
        : SERIAL_LOG_MIN_BYTES;
    if (diagnostics::serialReadyFor(minSerialBytes)) {
        Serial.print(F("[LVS] RX: "));
        Serial.print(command);
        Serial.print(F(" -> TX: "));
        Serial.print(reply);
        Serial.print(F(" (ntf="));
        Serial.print(notifyOn ? (notified ? F("1") : F("1!")) : F("0"));
        Serial.println(')');
    }
}

void extractBaseCommand(
    const char *rawCommand,
    char *outBase,
    size_t capacity
)
{
    size_t i = 0;
    while (
        i + 1U < capacity
        && rawCommand[i] != '\0'
        && rawCommand[i] != ','
    ) {
        outBase[i] = rawCommand[i];
        ++i;
    }
    outBase[i] = '\0';
}

bool parseAutoSwitchToken(const char *token, size_t length, bool &outValue)
{
    if (
        (length == 2U && strncmp(token, "On", 2U) == 0)
        || (length == 1U && token[0] == '1')
    ) {
        outValue = true;
        return true;
    }

    if (
        (length == 3U && strncmp(token, "Off", 3U) == 0)
        || (length == 1U && token[0] == '0')
    ) {
        outValue = false;
        return true;
    }

    return false;
}

void updateAutoSwitchState(const char *args)
{
    const char *sep = strchr(args, ':');
    if (sep == nullptr) {
        return;
    }

    const size_t firstLen = static_cast<size_t>(sep - args);
    const char *second = sep + 1;
    const size_t secondLen = strlen(second);

    bool firstValue = false;
    bool secondValue = false;
    if (
        parseAutoSwitchToken(args, firstLen, firstValue)
        && parseAutoSwitchToken(second, secondLen, secondValue)
    ) {
        autoSwitchOffOnDisconnect = firstValue;
        autoSwitchRestoreLast = secondValue;
    }
}

bool parseUnsignedLevel(const char *text, uint8_t &outLevel)
{
    if (text == nullptr || text[0] == '\0') {
        return false;
    }

    unsigned int parsed = 0;
    for (size_t i = 0; text[i] != '\0'; ++i) {
        const char ch = text[i];
        if (ch < '0' || ch > '9') {
            return false;
        }
        parsed = parsed * 10U + static_cast<unsigned int>(ch - '0');
        if (parsed > 255U) {
            parsed = 255U;
        }
    }

    outLevel = static_cast<uint8_t>(parsed);
    return true;
}

void handleActuatorCommand(
    uint16_t connHandle,
    const char *rawCommand,
    const char *levelText
)
{
    sendReply(connHandle, rawCommand, ACK_RESPONSE);

    uint8_t level = 0;
    if (!parseUnsignedLevel(levelText, level)) {
        return;
    }

    // Edge-triggered MiBand-style nudge on 0 -> >0 transitions only.
    if (lastVibrateLevel == 0 && level > 0) {
        if (!linkSecured.load(std::memory_order_acquire)) {
            if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                Serial.println(F("[LVS] Ignored nudge (link not secured)"));
            }
        } else {
            const unsigned long now = millis();
            if (!hasNudged || (now - lastNudgeAt) >= NUDGE_COOLDOWN_MS) {
                hasNudged = true;
                lastNudgeAt = now;
                hapticManager::playPattern(hapticManager::HapticPattern::Nudge);
                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.println(F("[LVS] Nudge triggered"));
                }
            }
        }
    }

    lastVibrateLevel = level;
}

void handleCommand(uint16_t connHandle, const char *rawCommand)
{
    // Strip any optional trailing ",<seq>" transaction tag (e.g. Battery,13
    // or GetAS,11) before matching, while keeping rawCommand for logging.
    char command[COMMAND_BUFFER_CAPACITY];
    extractBaseCommand(rawCommand, command, sizeof(command));

    if (strcmp(command, "DeviceType") == 0) {
        sendReply(connHandle, rawCommand, DEVICE_TYPE_RESPONSE);
        return;
    }

    if (strcmp(command, "Battery") == 0) {
        char reply[8];
        snprintf(
            reply,
            sizeof(reply),
            "%u;",
            static_cast<unsigned>(
                cachedBatteryPercent.load(std::memory_order_relaxed)
            )
        );
        sendReply(connHandle, rawCommand, reply);
        return;
    }

    if (strcmp(command, "Status:1") == 0) {
        sendReply(connHandle, rawCommand, STATUS_OK_RESPONSE);
        return;
    }

    if (strcmp(command, "GetBatch") == 0) {
        sendReply(connHandle, rawCommand, BATCH_RESPONSE);
        return;
    }

    if (strcmp(command, "GetAS") == 0) {
        char reply[20];
        snprintf(
            reply,
            sizeof(reply),
            "AutoSwith:%u:%u;",
            autoSwitchOffOnDisconnect ? 1U : 0U,
            autoSwitchRestoreLast ? 1U : 0U
        );
        sendReply(connHandle, rawCommand, reply);
        return;
    }

    if (strncmp(command, "AutoSwith:", 10) == 0) {
        updateAutoSwitchState(command + 10);
        sendReply(connHandle, rawCommand, ACK_RESPONSE);
        return;
    }

    if (strcmp(command, "PowerOff") == 0) {
        // Never power down the wearable; just re-arm nudge state and ACK.
        lastVibrateLevel = 0;
        sendReply(connHandle, rawCommand, ACK_RESPONSE);
        return;
    }

    if (strncmp(command, "Vibrate:", 8) == 0) {
        handleActuatorCommand(connHandle, rawCommand, command + 8);
        return;
    }

    if (strncmp(command, "Vibrate1:", 9) == 0) {
        handleActuatorCommand(connHandle, rawCommand, command + 9);
        return;
    }

    if (strncmp(command, "Preset:", 7) == 0) {
        handleActuatorCommand(connHandle, rawCommand, command + 7);
        return;
    }

    // Standard Lovense unsupported-command response for unknown/v2 probes.
    sendReply(connHandle, rawCommand, ERR_RESPONSE);
}

void onTxWrite(
    uint16_t connHandle,
    BLECharacteristic *chr,
    uint8_t *data,
    uint16_t length
)
{
    (void)chr;
    if (data == nullptr || length == 0) {
        return;
    }

    const uint32_t currentGeneration = sessionGeneration.load(
        std::memory_order_acquire
    );
    if (currentGeneration != activeSessionGeneration) {
        activeSessionGeneration = currentGeneration;
        commandLength = 0;
        discardingOverflow = false;
        lastVibrateLevel = 0;
    }

    // Ignore binary frames (e.g. Lovense 0xAA probes) without letting
    // unterminated non-ASCII bytes contaminate the next ASCII command.
    if (data[0] < 0x20U || data[0] > 0x7EU) {
        commandLength = 0;
        discardingOverflow = false;
        return;
    }

    for (uint16_t i = 0; i < length; ++i) {
        const uint8_t byte = data[i];
        if (byte < 0x20U || byte > 0x7EU) {
            continue;
        }

        const char ch = static_cast<char>(byte);
        if (ch == ';') {
            if (!discardingOverflow && commandLength > 0) {
                commandBuffer[commandLength] = '\0';
                handleCommand(connHandle, commandBuffer);
            }
            commandLength = 0;
            discardingOverflow = false;
            continue;
        }

        if (discardingOverflow) {
            continue;
        }

        if (commandLength + 1U < COMMAND_BUFFER_CAPACITY) {
            commandBuffer[commandLength++] = ch;
        } else {
            commandLength = 0;
            discardingOverflow = true;
        }
    }
}

} // namespace

bool begin()
{
    serviceReady = false;
    if (!ENABLE_LOVENSE_EMULATION) {
        return true;
    }

    if (service.begin() != ERROR_NONE) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[LVS] Service begin failed"));
        }
        return false;
    }

    txCharacteristic.setProperties(
        CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP
    );
    txCharacteristic.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);
    txCharacteristic.setMaxLen(MAX_CHAR_LEN);
    txCharacteristic.setWriteCallback(onTxWrite, true);
    if (txCharacteristic.begin() != ERROR_NONE) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[LVS] TX char begin failed"));
        }
        return false;
    }

    rxCharacteristic.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
    rxCharacteristic.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
    rxCharacteristic.setMaxLen(MAX_CHAR_LEN);
    if (rxCharacteristic.begin() != ERROR_NONE) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[LVS] RX char begin failed"));
        }
        return false;
    }
    rxCharacteristic.write(
        DEVICE_TYPE_RESPONSE,
        static_cast<uint16_t>(sizeof(DEVICE_TYPE_RESPONSE) - 1U)
    );

    serviceReady = true;
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[LVS] Ready ("));
        Serial.print(advertisedName());
        Serial.print(F("): "));
        Serial.println(DEVICE_TYPE_RESPONSE);
    }
    return true;
}

bool addToScanResponse(BLEAdvertisingData &scanResponse)
{
    if (!ENABLE_LOVENSE_EMULATION || !serviceReady) {
        return false;
    }
    return scanResponse.addService(service);
}

const char *advertisedName()
{
    return ENABLE_LOVENSE_EMULATION
        ? ADVERTISED_NAME
        : DEFAULT_NON_LOVENSE_NAME;
}

void onConnect()
{
    linkSecured.store(false, std::memory_order_release);
    sessionGeneration.fetch_add(1U, std::memory_order_release);
}

void onDisconnect()
{
    linkSecured.store(false, std::memory_order_release);
    sessionGeneration.fetch_add(1U, std::memory_order_release);
}

void setCachedBatteryPercent(uint8_t percent)
{
    cachedBatteryPercent.store(percent, std::memory_order_relaxed);
}

void setLinkSecured(bool secured)
{
    linkSecured.store(secured, std::memory_order_release);
}

} // namespace lovenseService

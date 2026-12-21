#include "ble_manager.h"

#include <atomic>
#include <string.h>

#include <Arduino.h>
#include <bluefruit.h>

#ifdef USE_TINYUSB
#include <nrfx_power.h>
#endif

#include "battery_manager.h"
#include "crash_log.h"
#include "diagnostics.h"
#include "haptic_manager.h"
#include "lovense_service.h"
#include "notification_processor.h"

namespace bleManager {
namespace {

constexpr int8_t TX_POWER_DBM = 0;
constexpr uint16_t CONNECTION_INTERVAL_MIN_MS = 15;
constexpr uint16_t CONNECTION_INTERVAL_MAX_MS = 30;
constexpr uint16_t CONNECTION_SLAVE_LATENCY = 30;
constexpr uint16_t CONNECTION_SUPERVISION_TIMEOUT_MS = 6000;
constexpr uint16_t CONNECTION_INTERVAL_MIN_UNITS =
    (CONNECTION_INTERVAL_MIN_MS * 4U) / 5U;
constexpr uint16_t CONNECTION_INTERVAL_MAX_UNITS =
    (CONNECTION_INTERVAL_MAX_MS * 4U) / 5U;
constexpr uint16_t CONNECTION_SUPERVISION_TIMEOUT_UNITS =
    CONNECTION_SUPERVISION_TIMEOUT_MS / 10U;
constexpr unsigned long ANCS_RECONNECT_DELAY_MS = 1000;
constexpr unsigned long CONN_PARAM_UPDATE_DELAY_MS = 2000;
constexpr unsigned long CONN_PARAM_UPDATE_RETRY_MS = 3000;
constexpr uint8_t CONN_PARAM_UPDATE_MAX_ATTEMPTS = 3;
constexpr unsigned long PAIRING_TIMEOUT_MS = 45000;
constexpr unsigned long ADVERTISING_RESTART_DELAY_MS = 1000;
constexpr unsigned long ADV_WATCHDOG_INTERVAL_MS = 30000;
constexpr unsigned long ANCS_BACKOFF_MS[] = {
    5000UL,
    30000UL,
    300000UL,
};
constexpr uint16_t FAST_ADVERTISING_INTERVAL = 32;
constexpr uint16_t SLOW_ADVERTISING_INTERVAL = 2056; // 1285 ms (Apple ADG)
constexpr uint8_t FAST_ADVERTISING_TIMEOUT_SECONDS = 30;
constexpr unsigned long SEARCH_LED_INTERVAL_MS = 30000;
constexpr uint16_t SEARCH_LED_ON_MS = 25;
constexpr unsigned long LOW_BATTERY_LED_INTERVAL_MS = 60000;
constexpr unsigned long BATTERY_LEVEL_INTERVAL_BATTERY_MS = 300000;
constexpr unsigned long BATTERY_LEVEL_INTERVAL_USB_MS = 60000;
constexpr unsigned long CHARGING_STATUS_INTERVAL_BATTERY_MS = 15000;
constexpr unsigned long CHARGING_STATUS_INTERVAL_USB_MS = 1000;
constexpr uint8_t LOW_BATTERY_PERCENT = 20;
constexpr size_t SERIAL_LOG_MIN_BYTES = 64;

static_assert(
    CONNECTION_INTERVAL_MIN_MS >= 15,
    "Apple BLE minimum interval must be at least 15 ms"
);
static_assert(
    CONNECTION_INTERVAL_MIN_MS % 15 == 0,
    "Apple BLE minimum interval must be a multiple of 15 ms"
);
static_assert(
    CONNECTION_INTERVAL_MAX_MS >= CONNECTION_INTERVAL_MIN_MS + 15,
    "Apple BLE interval range must span at least 15 ms"
);
static_assert(
    CONNECTION_SLAVE_LATENCY <= 30,
    "Apple BLE slave latency must not exceed 30"
);
static_assert(
    CONNECTION_INTERVAL_MAX_MS * (CONNECTION_SLAVE_LATENCY + 1) <= 2000,
    "Apple BLE interval and latency exceed the idle-event limit"
);
static_assert(
    CONNECTION_SUPERVISION_TIMEOUT_MS >= 2000
        && CONNECTION_SUPERVISION_TIMEOUT_MS <= 6000,
    "Apple BLE supervision timeout must be between 2000 and 6000 ms"
);
static_assert(
    CONNECTION_INTERVAL_MAX_MS * (CONNECTION_SLAVE_LATENCY + 1) * 3
        < CONNECTION_SUPERVISION_TIMEOUT_MS,
    "Apple BLE supervision timeout is too short"
);
static_assert(
    CONNECTION_INTERVAL_MIN_UNITS * 5U == CONNECTION_INTERVAL_MIN_MS * 4U
        && CONNECTION_INTERVAL_MAX_UNITS * 5U == CONNECTION_INTERVAL_MAX_MS * 4U
        && CONNECTION_SUPERVISION_TIMEOUT_UNITS * 10U
            == CONNECTION_SUPERVISION_TIMEOUT_MS,
    "BLE GAP unit conversions must be exact"
);

// Bluetooth SIG Battery Service 1.1 UUIDs. Bluefruit's BLEBas supplies
// 0x180F/0x2A19; its installed version does not yet include 0x2BED.
constexpr uint16_t BATTERY_LEVEL_STATUS_UUID = 0x2BED;
constexpr uint8_t BATTERY_LEVEL_STATUS_LENGTH = 3;

constexpr uint8_t BATTERY_PRESENT_SHIFT = 0;
constexpr uint8_t WIRED_POWER_SHIFT = 1;
constexpr uint8_t CHARGE_STATE_SHIFT = 5;
constexpr uint8_t CHARGE_LEVEL_SHIFT = 7;

constexpr uint8_t WIRED_POWER_CONNECTED = 1;
constexpr uint8_t CHARGE_STATE_CHARGING = 1;
constexpr uint8_t CHARGE_STATE_DISCHARGING_ACTIVE = 2;
constexpr uint8_t CHARGE_STATE_DISCHARGING_INACTIVE = 3;
constexpr uint8_t CHARGE_LEVEL_GOOD = 1;
constexpr uint8_t CHARGE_LEVEL_LOW = 2;
constexpr uint8_t CHARGE_LEVEL_CRITICAL = 3;

class CleanupAwareBLEAncs : public BLEAncs {
  public:
    void prepareForDisconnectCleanup(uint16_t connectionHandle)
    {
        // BLEAncs temporarily invalidates this parent handle during discovery.
        // Restoring it lets Bluefruit's normal disconnect path clear any
        // partially discovered child characteristics.
        _conn_hdl = connectionHandle;
    }
};

CleanupAwareBLEAncs ancsClient;
BLEBas batteryService;
BLECharacteristic batteryLevelStatus(BATTERY_LEVEL_STATUS_UUID);

enum class AncsSetupState : uint8_t {
    Idle,
    Waiting,
    Ready,
    Failed,
};

bool bleInitialized = false;
unsigned long nextStatusAt = 0;
unsigned long nextAdvWatchdogAt = 0;
unsigned long nextLowBatteryLedAt = 0;
unsigned long nextBatteryLevelUpdateAt = 0;
unsigned long nextChargingStatusUpdateAt = 0;
bool batterySampleDeferred = false;
uint8_t currentBatteryLevel = 0;
bool currentCharging = false;
bool currentUsbPowered = false;
uint8_t lastPublishedBatteryStatus[BATTERY_LEVEL_STATUS_LENGTH] = {};
bool batteryStatusPublished = false;

constexpr uint32_t NO_CONNECTION_STATE = 0x0000FFFFUL;
std::atomic<uint32_t> activeConnectionState(NO_CONNECTION_STATE);
std::atomic<uint32_t> encryptedConnectionState(NO_CONNECTION_STATE);
std::atomic<uint32_t> readyConnectionState(NO_CONNECTION_STATE);
std::atomic<uint32_t> authFailedConnectionState(NO_CONNECTION_STATE);
std::atomic<uint8_t> authFailureStatus(0);
std::atomic<bool> disconnectLogPending(false);
std::atomic<uint32_t> lastDisconnectMs(0);
std::atomic<uint8_t> lastDisconnectReason(0);
std::atomic<bool> connParamLogPending(false);
std::atomic<uint16_t> negotiatedIntervalUnits(0);
std::atomic<uint16_t> negotiatedSlaveLatency(0);
std::atomic<uint16_t> negotiatedSupTimeoutUnits(0);
std::atomic<bool> advCheckRequested(false);
uint16_t connectionGeneration = 0;
uint32_t managedConnectionState = NO_CONNECTION_STATE;
AncsSetupState ancsSetupState = AncsSetupState::Idle;
unsigned long nextAncsSetupAt = 0;
unsigned long pairingDeadlineAt = 0;
uint8_t consecutiveAncsFailures = 0;
bool connParamUpdatePending = false;
uint8_t connParamUpdateAttempts = 0;
unsigned long nextConnParamUpdateAt = 0;
bool cleanupOnNextConnection = false;
uint8_t cleanupDisconnectAttemptCount = 0;
unsigned long cleanupDisconnectRetryAt = 0;
bool recoveryDisconnectExpected = false;
bool advertisingRestartPending = false;
unsigned long advertisingRestartAt = 0;
std::atomic<bool> notificationProcessing(false);

void notificationCallback(AncsNotification_t *notification);
void bleEventCallback(ble_evt_t *event);

void signalBleError()
{
    diagnostics::blinkLed(
        LED_RED,
        1,
        diagnostics::LedFeedback::Essential
    );
}

void printHexByte(uint8_t value)
{
    if (value < 0x10) {
        Serial.print('0');
    }
    Serial.print(value, HEX);
}

unsigned long recoveryBackoffMs(uint8_t failureCount)
{
    if (failureCount == 0) {
        return ADVERTISING_RESTART_DELAY_MS;
    }

    constexpr size_t count =
        sizeof(ANCS_BACKOFF_MS) / sizeof(ANCS_BACKOFF_MS[0]);
    const size_t index = (failureCount - 1U) < count
        ? static_cast<size_t>(failureCount - 1U)
        : (count - 1U);
    return ANCS_BACKOFF_MS[index];
}

void tightenWakeMs(
    unsigned long &bestMs,
    unsigned long now,
    unsigned long deadline
)
{
    const long remaining = static_cast<long>(deadline - now);
    if (remaining <= 0) {
        bestMs = 0;
        return;
    }

    const unsigned long remainingMs = static_cast<unsigned long>(remaining);
    if (remainingMs < bestMs) {
        bestMs = remainingMs;
    }
}

#ifdef USE_TINYUSB
extern "C" void tusb_hal_nrf_power_event(uint32_t event);

void usbPowerEventHandler(nrfx_power_usb_evt_t event)
{
    tusb_hal_nrf_power_event(static_cast<uint32_t>(event));
}

// Bluefruit.begin() uninitializes nrfx_power USB events before calling
// sd_softdevice_enable(). If Bluefruit.begin() fails (on battery or USB),
// restore nrfx_power USB events immediately so future VBUS plug-in detection
// is never left dead.
void restoreUsbPowerEventsAfterBluefruitFailure()
{
    uint8_t sdEnabled = 0;
    (void)sd_softdevice_is_enabled(&sdEnabled);
    if (sdEnabled != 0) {
        (void)sd_softdevice_disable();
        sdEnabled = 0;
        (void)sd_softdevice_is_enabled(&sdEnabled);
        if (sdEnabled != 0) {
            return;
        }
    }

    const uint32_t usbReg = NRF_POWER->USBREGSTATUS;

    const nrfx_power_config_t pwrCfg = {0};
    (void)nrfx_power_init(&pwrCfg);

    const nrfx_power_usbevt_config_t usbCfg = {
        .handler = usbPowerEventHandler,
    };
    nrfx_power_usbevt_init(&usbCfg);
    nrfx_power_usbevt_enable();

    if (
        (usbReg & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0
        && NRF_USBD->USBPULLUP == 0
    ) {
        tusb_hal_nrf_power_event(NRFX_POWER_USB_EVT_DETECTED);
    }
    if (
        (usbReg & POWER_USBREGSTATUS_OUTPUTRDY_Msk) != 0
        && NRF_USBD->USBPULLUP == 0
    ) {
        tusb_hal_nrf_power_event(NRFX_POWER_USB_EVT_READY);
    }
}
#endif

bool failBleSetup(const __FlashStringHelper *message)
{
    crashLog::recordFatalError(message);
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[BLE] Setup failed: "));
        Serial.println(message);
    }
    signalBleError();
    return false;
}

uint32_t encodeConnectionState(
    uint16_t generation,
    uint16_t connectionHandle
)
{
    return static_cast<uint32_t>(generation) << 16 | connectionHandle;
}

uint16_t connectionHandleFromState(uint32_t state)
{
    return static_cast<uint16_t>(state & 0xFFFFU);
}

void beginConnectionSession(uint16_t connectionHandle)
{
    lovenseService::onConnect();
    readyConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    encryptedConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    authFailedConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    activeConnectionState.store(
        encodeConnectionState(++connectionGeneration, connectionHandle),
        std::memory_order_release
    );
}

void endConnectionSession(uint16_t connectionHandle)
{
    const uint32_t currentState = activeConnectionState.load(
        std::memory_order_acquire
    );
    if (connectionHandleFromState(currentState) != connectionHandle) {
        return;
    }

    lovenseService::onDisconnect();
    readyConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    encryptedConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    authFailedConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_relaxed
    );
    activeConnectionState.store(
        encodeConnectionState(
            ++connectionGeneration,
            BLE_CONN_HANDLE_INVALID
        ),
        std::memory_order_release
    );
}

bool connectionStateMatches(uint32_t expectedState)
{
    return activeConnectionState.load(std::memory_order_acquire)
        == expectedState;
}

void requestAncsRecoveryReconnect(
    uint32_t connectionState,
    const __FlashStringHelper *reason,
    bool prepareAncsCleanup
)
{
    ancsSetupState = AncsSetupState::Failed;
    connParamUpdatePending = false;
    readyConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_release
    );

    if (consecutiveAncsFailures < 255U) {
        ++consecutiveAncsFailures;
    }

    crashLog::recordEvent(
        crashLog::EventType::AncsRecoveryReq,
        crashLog::TaskTag::Loop,
        consecutiveAncsFailures,
        connectionState
    );

    const unsigned long backoffMs = recoveryBackoffMs(consecutiveAncsFailures);
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[ANCS] Recovery ("));
        Serial.print(consecutiveAncsFailures);
        Serial.print(F(", backoff "));
        Serial.print(backoffMs / 1000UL);
        Serial.print(F(" s): "));
        Serial.println(reason);
    }

    if (prepareAncsCleanup) {
        const uint16_t connectionHandle = connectionHandleFromState(
            connectionState
        );
        ancsClient.prepareForDisconnectCleanup(connectionHandle);
    }

    cleanupOnNextConnection = true;
    cleanupDisconnectAttemptCount = 0;
    cleanupDisconnectRetryAt = millis();

    if (consecutiveAncsFailures <= 3U) {
        signalBleError();
    }

    if (
        !connectionStateMatches(connectionState)
        && diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)
    ) {
        // The disconnect already happened while discovery was blocked. Use
        // one short connection only to let Bluefruit clean stale child handles.
        Serial.println(F("[ANCS] Cleanup queued for the next connection"));
    }
}

void updateCleanupDisconnect(
    uint32_t connectionState,
    unsigned long now
)
{
    if (
        !cleanupOnNextConnection
        || recoveryDisconnectExpected
        || static_cast<long>(now - cleanupDisconnectRetryAt) < 0
        || notificationProcessing.load(std::memory_order_acquire)
    ) {
        return;
    }

    const uint16_t connectionHandle = connectionHandleFromState(
        connectionState
    );
    if (
        connectionHandle == BLE_CONN_HANDLE_INVALID
        || !connectionStateMatches(connectionState)
    ) {
        return;
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::BleCleanupDisconnect);
    ancsClient.prepareForDisconnectCleanup(connectionHandle);
    if (cleanupDisconnectAttemptCount < 255U) {
        ++cleanupDisconnectAttemptCount;
    }
    recoveryDisconnectExpected = true;
    const uint32_t result = sd_ble_gap_disconnect(
        connectionHandle,
        BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION
    );
    crashLog::recordEvent(
        crashLog::EventType::AncsCleanupDisc,
        crashLog::TaskTag::Loop,
        connectionHandle,
        result
    );
    if (result == NRF_SUCCESS) {
        cleanupDisconnectAttemptCount = 0;
        return;
    }

    recoveryDisconnectExpected = false;
    if (result == BLE_ERROR_INVALID_CONN_HANDLE) {
        cleanupDisconnectAttemptCount = 0;
        return;
    }

    const unsigned long retryDelayMs =
        cleanupDisconnectAttemptCount == 1U ? 1000UL
        : cleanupDisconnectAttemptCount == 2U ? 5000UL
        : 30000UL;
    cleanupDisconnectRetryAt = now + retryDelayMs;
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[ANCS] Cleanup disconnect failed: "));
        Serial.println(result);
    }
    if (cleanupDisconnectAttemptCount == 3U) {
        signalBleError();
    }
}

void startManagedConnection(
    uint32_t connectionState,
    unsigned long now
)
{
    managedConnectionState = connectionState;
    ancsSetupState = AncsSetupState::Idle;
    nextAncsSetupAt = 0;
    connParamUpdatePending = false;
    connParamUpdateAttempts = 0;

    const uint16_t connectionHandle = connectionHandleFromState(
        connectionState
    );

    // Disconnected state.
    if (connectionHandle == BLE_CONN_HANDLE_INVALID) {
        unsigned long restartDelayMs = ADVERTISING_RESTART_DELAY_MS;
        if (recoveryDisconnectExpected) {
            cleanupOnNextConnection = false;
            cleanupDisconnectAttemptCount = 0;
            restartDelayMs = recoveryBackoffMs(consecutiveAncsFailures);
        } else if (!cleanupOnNextConnection) {
            // Normal disconnect (out of range, phone reboot, etc.): reset
            // backoff so reconnection is immediate.
            consecutiveAncsFailures = 0;
        }

        recoveryDisconnectExpected = false;
        diagnostics::setLed(LED_GREEN, false);

        advertisingRestartPending = true;
        advertisingRestartAt = now + restartDelayMs;
        nextAdvWatchdogAt = advertisingRestartAt + ADV_WATCHDOG_INTERVAL_MS;

        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.print(F("[BLE] Disconnected; adv in "));
            Serial.print(restartDelayMs);
            Serial.println(F(" ms"));
        }
        return;
    }

    // Connected state.
    advertisingRestartPending = false;
    diagnostics::setLed(LED_GREEN, true);

    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[BLE] Connected on handle "));
        Serial.println(connectionHandle);
    }

    // If ANCS recovery requested a cleanup-only connection, don't perform
    // normal setup. updateCleanupDisconnect() will terminate this connection.
    if (cleanupOnNextConnection) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[ANCS] Running one cleanup-only connection"));
        }
        cleanupDisconnectAttemptCount = 0;
        cleanupDisconnectRetryAt = now;
        return;
    }

    pairingDeadlineAt = now + PAIRING_TIMEOUT_MS;

    // Set connection-specific TX power.
    const uint32_t txPowerResult = sd_ble_gap_tx_power_set(
        BLE_GAP_TX_POWER_ROLE_CONN,
        connectionHandle,
        TX_POWER_DBM
    );

    if (
        txPowerResult != NRF_SUCCESS
        && txPowerResult != BLE_ERROR_INVALID_CONN_HANDLE
    ) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[BLE] Could not set connection TX power"));
        }
        signalBleError();
    }

    // Use Bluefruit's public BLEConnection API instead of calling the
    // internal Security._authenticate() method directly.
    BLEConnection *connection = Bluefruit.Connection(connectionHandle);

    if (connection == nullptr) {
        requestAncsRecoveryReconnect(
            connectionState,
            F("missing BLE connection object"),
            false
        );
        return;
    }

    if (connection->secured()) {
        // This commonly happens on reconnect when the existing bond has
        // already been used to restore encryption.
        lovenseService::setLinkSecured(true);
        if (
            encryptedConnectionState.load(std::memory_order_acquire)
                != connectionState
        ) {
            encryptedConnectionState.store(
                connectionState,
                std::memory_order_release
            );
        }
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[SEC] Link already secured"));
        }
    } else {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[SEC] Requesting bonded Just Works pairing"));
        }

        const bool pairingStarted = connection->requestPairing();
        crashLog::recordEvent(
            crashLog::EventType::BlePairingReq,
            crashLog::TaskTag::Loop,
            connectionHandle,
            pairingStarted ? 1 : 0
        );
        if (!pairingStarted) {
            requestAncsRecoveryReconnect(
                connectionState,
                F("could not start pairing"),
                false
            );
        }
    }
}

void updateConnectionParameterRequest(
    uint32_t connectionState,
    uint16_t connectionHandle,
    unsigned long now
)
{
    if (
        !connParamUpdatePending
        || ancsSetupState != AncsSetupState::Ready
        || static_cast<long>(now - nextConnParamUpdateAt) < 0
        || notificationProcessing.load(std::memory_order_acquire)
        || !connectionStateMatches(connectionState)
    ) {
        return;
    }

    // Request an explicit Apple-ADG-compliant interval range (15-30 ms,
    // slave latency 30, supervision timeout 6000 ms) via SoftDevice directly;
    // BLEConnection::requestConnectionParameter() sets min == max, which iOS
    // rejects for violating the >= 15 ms span rule.
    const ble_gap_conn_params_t connParams = {
        .min_conn_interval = CONNECTION_INTERVAL_MIN_UNITS,
        .max_conn_interval = CONNECTION_INTERVAL_MAX_UNITS,
        .slave_latency = CONNECTION_SLAVE_LATENCY,
        .conn_sup_timeout = CONNECTION_SUPERVISION_TIMEOUT_UNITS,
    };

    ++connParamUpdateAttempts;
    const uint32_t result = sd_ble_gap_conn_param_update(
        connectionHandle,
        &connParams
    );
    if (result == NRF_SUCCESS) {
        connParamUpdatePending = false;
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[BLE] Requested 15-30 ms, latency 30, 6000 ms"));
        }
        return;
    }

    if (
        result == BLE_ERROR_INVALID_CONN_HANDLE
        || result == NRF_ERROR_INVALID_STATE
        || connParamUpdateAttempts >= CONN_PARAM_UPDATE_MAX_ATTEMPTS
    ) {
        connParamUpdatePending = false;
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.print(F("[BLE] Conn param request failed: "));
            Serial.println(result);
        }
        return;
    }

    nextConnParamUpdateAt = now + CONN_PARAM_UPDATE_RETRY_MS;
}

void updateAncsSetup(unsigned long now)
{
    const uint32_t connectionState = activeConnectionState.load(
        std::memory_order_acquire
    );
    if (connectionState != managedConnectionState) {
        startManagedConnection(connectionState, now);
    }

    const uint16_t connectionHandle = connectionHandleFromState(
        connectionState
    );
    if (connectionHandle == BLE_CONN_HANDLE_INVALID) {
        return;
    }
    if (cleanupOnNextConnection) {
        updateCleanupDisconnect(connectionState, now);
        return;
    }

    if (
        authFailedConnectionState.load(std::memory_order_acquire)
            == connectionState
    ) {
        authFailedConnectionState.store(
            NO_CONNECTION_STATE,
            std::memory_order_release
        );
        const uint8_t status = authFailureStatus.load(
            std::memory_order_acquire
        );
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.print(F("[SEC] Auth failed; status = 0x"));
            printHexByte(status);
            Serial.println();
        }
        requestAncsRecoveryReconnect(
            connectionState,
            F("pairing/authentication failed"),
            false
        );
        return;
    }

    if (ancsSetupState == AncsSetupState::Idle) {
        if (
            encryptedConnectionState.load(std::memory_order_acquire)
                == connectionState
        ) {
            ancsSetupState = AncsSetupState::Waiting;
            nextAncsSetupAt = now + ANCS_RECONNECT_DELAY_MS;
            if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                Serial.println(F("[SEC] Link encrypted; ANCS setup queued"));
            }
        } else if (static_cast<long>(now - pairingDeadlineAt) >= 0) {
            requestAncsRecoveryReconnect(
                connectionState,
                F("pairing/encryption timed out"),
                false
            );
            return;
        }
    }

    if (ancsSetupState == AncsSetupState::Ready) {
        updateConnectionParameterRequest(connectionState, connectionHandle, now);
        return;
    }

    if (
        ancsSetupState != AncsSetupState::Waiting
        || static_cast<long>(now - nextAncsSetupAt) < 0
        || notificationProcessing.load(std::memory_order_acquire)
        || !connectionStateMatches(connectionState)
    ) {
        return;
    }

    // Mark the attempt before entering blocking library calls. Recovery uses
    // a fresh BLE connection rather than retrying stale handles in place.
    ancsSetupState = AncsSetupState::Failed;

    crashLog::setLoopPhase(crashLog::LoopPhase::BleAncsDiscover);
    crashLog::recordEvent(
        crashLog::EventType::AncsDiscoverStart,
        crashLog::TaskTag::Loop,
        connectionHandle,
        consecutiveAncsFailures + 1U
    );
    if (!ancsClient.discovered()) {
        const bool discovered = ancsClient.discover(connectionHandle);
        crashLog::recordEvent(
            crashLog::EventType::AncsDiscoverEnd,
            crashLog::TaskTag::Loop,
            connectionHandle,
            discovered ? 1 : 0
        );
        if (!connectionStateMatches(connectionState)) {
            requestAncsRecoveryReconnect(
                connectionState,
                F("discovery was interrupted"),
                true
            );
            return;
        }
        if (!discovered) {
            requestAncsRecoveryReconnect(
                connectionState,
                F("characteristic discovery failed"),
                true
            );
            return;
        }
    }
    if (!connectionStateMatches(connectionState)) {
        requestAncsRecoveryReconnect(
            connectionState,
            F("discovery was interrupted"),
            true
        );
        return;
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::BleAncsEnable);
    crashLog::recordEvent(
        crashLog::EventType::AncsEnableStart,
        crashLog::TaskTag::Loop,
        connectionHandle,
        consecutiveAncsFailures + 1U
    );
    const bool enabled = ancsClient.enableNotification();
    crashLog::recordEvent(
        crashLog::EventType::AncsEnableEnd,
        crashLog::TaskTag::Loop,
        connectionHandle,
        enabled ? 1 : 0
    );
    if (!enabled) {
        if (!connectionStateMatches(connectionState)) {
            return;
        }
        requestAncsRecoveryReconnect(
            connectionState,
            F("notification subscription failed"),
            true
        );
        return;
    }
    if (!connectionStateMatches(connectionState)) {
        return;
    }

    const unsigned long readyAt = millis();
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[ANCS] Ready at "));
        Serial.print(readyAt);
        Serial.println(F(" ms"));
    }
    ancsSetupState = AncsSetupState::Ready;
    readyConnectionState.store(
        connectionState,
        std::memory_order_release
    );
    consecutiveAncsFailures = 0;

    // Request low-power connection parameters only after ANCS is ready so
    // initial GATT discovery and pre-existing notification burst stay fast.
    connParamUpdatePending = true;
    connParamUpdateAttempts = 0;
    nextConnParamUpdateAt = readyAt + CONN_PARAM_UPDATE_DELAY_MS;

    diagnostics::blinkLed(LED_BLUE, 3);
}

uint8_t chargeLevelForPercentage(uint8_t percentage)
{
    if (percentage <= 10) {
        return CHARGE_LEVEL_CRITICAL;
    }
    if (percentage <= 20) {
        return CHARGE_LEVEL_LOW;
    }
    return CHARGE_LEVEL_GOOD;
}

void encodeBatteryLevelStatus(
    uint8_t percentage,
    bool charging,
    bool usbPowered,
    uint8_t status[BATTERY_LEVEL_STATUS_LENGTH]
)
{
    uint16_t powerState = 1U << BATTERY_PRESENT_SHIFT;

    if (charging) {
        powerState |= WIRED_POWER_CONNECTED << WIRED_POWER_SHIFT;
        powerState |= CHARGE_STATE_CHARGING << CHARGE_STATE_SHIFT;
    } else if (usbPowered) {
        // USB VBUS is present while ~CHG is high (charge terminated/full).
        // Per Bluetooth SIG BAS 1.1 / GSS, report wired power connected with
        // Discharging: Inactive (3) rather than Discharging: Active (2).
        powerState |= WIRED_POWER_CONNECTED << WIRED_POWER_SHIFT;
        powerState |= CHARGE_STATE_DISCHARGING_INACTIVE << CHARGE_STATE_SHIFT;
    } else {
        powerState |= CHARGE_STATE_DISCHARGING_ACTIVE << CHARGE_STATE_SHIFT;
    }

    powerState |= chargeLevelForPercentage(percentage) << CHARGE_LEVEL_SHIFT;

    // No optional Battery Level Status fields follow the mandatory Flags and
    // little-endian Power State fields. Percentage is exposed separately by
    // the mandatory 0x2A19 Battery Level characteristic.
    status[0] = 0;
    status[1] = static_cast<uint8_t>(powerState & 0xFF);
    status[2] = static_cast<uint8_t>(powerState >> 8);
}

bool publishBatteryLevel(uint8_t percentage, bool sendNotification)
{
    crashLog::setLoopPhase(crashLog::LoopPhase::BleBattWrite);
    if (!batteryService.write(percentage)) {
        return false;
    }

    if (sendNotification && Bluefruit.connected()) {
        // A false result also means the phone has not subscribed, which is
        // valid; the freshly written value remains available via GATT Read.
        batteryService.notify(percentage);
    }
    return true;
}

bool publishBatteryLevelStatus(
    uint8_t percentage,
    bool charging,
    bool usbPowered,
    bool sendNotification
)
{
    uint8_t status[BATTERY_LEVEL_STATUS_LENGTH];
    encodeBatteryLevelStatus(percentage, charging, usbPowered, status);

    if (
        batteryStatusPublished
        && memcmp(status, lastPublishedBatteryStatus, sizeof(status)) == 0
    ) {
        return true;
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::BleBattWrite);
    if (batteryLevelStatus.write(status, sizeof(status)) != sizeof(status)) {
        return false;
    }

    memcpy(lastPublishedBatteryStatus, status, sizeof(status));
    batteryStatusPublished = true;

    if (sendNotification && Bluefruit.connected()) {
        batteryLevelStatus.notify(status, sizeof(status));
    }
    return true;
}

bool beginBatteryService()
{
    if (batteryService.begin() != ERROR_NONE) {
        return failBleSetup(F("BLE Battery Service initialization failed"));
    }

    batteryLevelStatus.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
    batteryLevelStatus.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
    batteryLevelStatus.setFixedLen(BATTERY_LEVEL_STATUS_LENGTH);
    if (batteryLevelStatus.begin() != ERROR_NONE) {
        return failBleSetup(
            F("BLE Battery Level Status initialization failed")
        );
    }

    const float initialVoltage = batteryManager::readVoltage();
    currentBatteryLevel = batteryManager::estimatePercentage(initialVoltage);
    currentCharging = batteryManager::isCharging();
    currentUsbPowered = batteryManager::isUsbPowered();
    batteryStatusPublished = false;
    batterySampleDeferred = false;

    if (!publishBatteryLevel(currentBatteryLevel, false)) {
        return failBleSetup(F("could not initialize BLE Battery Level"));
    }
    if (
        !publishBatteryLevelStatus(
            currentBatteryLevel,
            currentCharging,
            currentUsbPowered,
            false
        )
    ) {
        return failBleSetup(F("could not initialize BLE Battery Level Status"));
    }

    const unsigned long now = millis();
    nextBatteryLevelUpdateAt = now + (
        currentUsbPowered
            ? BATTERY_LEVEL_INTERVAL_USB_MS
            : BATTERY_LEVEL_INTERVAL_BATTERY_MS
    );
    nextChargingStatusUpdateAt = now + (
        currentUsbPowered
            ? CHARGING_STATUS_INTERVAL_USB_MS
            : CHARGING_STATUS_INTERVAL_BATTERY_MS
    );

    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.print(F("[BATTERY BLE] Init: "));
        Serial.print(currentBatteryLevel);
        Serial.print(F("%, "));
        Serial.println(
            currentCharging ? F("charging")
            : currentUsbPowered ? F("USB full/idle")
            : F("battery")
        );
    }
    return true;
}

void updateBatteryService(unsigned long now)
{
    if (static_cast<long>(now - nextChargingStatusUpdateAt) >= 0) {
        const bool charging = batteryManager::isCharging();
        const bool usbPowered = batteryManager::isUsbPowered();
        nextChargingStatusUpdateAt = now + (
            usbPowered
                ? CHARGING_STATUS_INTERVAL_USB_MS
                : CHARGING_STATUS_INTERVAL_BATTERY_MS
        );

        if (charging != currentCharging || usbPowered != currentUsbPowered) {
            if (
                publishBatteryLevelStatus(
                    currentBatteryLevel,
                    charging,
                    usbPowered,
                    true
                )
            ) {
                const bool switchedToUsb = usbPowered && !currentUsbPowered;
                currentCharging = charging;
                currentUsbPowered = usbPowered;

                if (switchedToUsb) {
                    const unsigned long usbDeadline =
                        now + BATTERY_LEVEL_INTERVAL_USB_MS;
                    if (
                        static_cast<long>(nextBatteryLevelUpdateAt - usbDeadline)
                            > 0
                    ) {
                        nextBatteryLevelUpdateAt = usbDeadline;
                    }
                }

                crashLog::recordEvent(
                    crashLog::EventType::BatteryUpdate,
                    crashLog::TaskTag::Loop,
                    currentBatteryLevel,
                    (currentCharging ? 1UL : 0UL)
                        | (currentUsbPowered ? 2UL : 0UL)
                );

                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.print(F("[BATTERY BLE] Power state: "));
                    Serial.println(
                        currentCharging ? F("charging")
                        : currentUsbPowered ? F("USB full/idle")
                        : F("battery")
                    );
                }
            } else {
                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.println(F("[BATTERY BLE] Status update failed"));
                }
                crashLog::recordEvent(
                    crashLog::EventType::BatteryUpdate,
                    crashLog::TaskTag::Loop,
                    currentBatteryLevel,
                    0xFFFFFFFFUL
                );
                signalBleError();
            }
        }
    }

    if (
        batterySampleDeferred
        || static_cast<long>(now - nextBatteryLevelUpdateAt) >= 0
    ) {
        if (hapticManager::isActive()) {
            // Defer ADC read while the LRA motor is active so transient load
            // sag does not trigger false low-battery drops.
            batterySampleDeferred = true;
            return;
        }

        batterySampleDeferred = false;
        const bool usbPowered = batteryManager::isUsbPowered();
        nextBatteryLevelUpdateAt = now + (
            usbPowered
                ? BATTERY_LEVEL_INTERVAL_USB_MS
                : BATTERY_LEVEL_INTERVAL_BATTERY_MS
        );

        crashLog::setLoopPhase(crashLog::LoopPhase::BleBattRead);
        const float voltage = batteryManager::readVoltage();
        const uint8_t percentage = batteryManager::estimatePercentage(voltage);
        if (percentage != currentBatteryLevel) {
            const bool levelOk = publishBatteryLevel(percentage, true);
            const bool statusOk =
                levelOk
                && publishBatteryLevelStatus(
                    percentage,
                    currentCharging,
                    currentUsbPowered,
                    true
                );

            if (statusOk) {
                currentBatteryLevel = percentage;
                lovenseService::setCachedBatteryPercent(currentBatteryLevel);
                crashLog::recordEvent(
                    crashLog::EventType::BatteryUpdate,
                    crashLog::TaskTag::Loop,
                    currentBatteryLevel,
                    (currentCharging ? 1UL : 0UL)
                        | (currentUsbPowered ? 2UL : 0UL)
                );

                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.print(F("[BATTERY BLE] Level: "));
                    Serial.print(currentBatteryLevel);
                    Serial.println('%');
                }
            } else {
                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.println(F("[BATTERY BLE] Level update failed"));
                }
                crashLog::recordEvent(
                    crashLog::EventType::BatteryUpdate,
                    crashLog::TaskTag::Loop,
                    percentage,
                    0xFFFFFFFFUL
                );
                signalBleError();
            }
        }
    }
}

bool configureScanResponse()
{
    Bluefruit.ScanResponse.clearData();

    // Put Lovense 128-bit UUID (18 B) + Complete Name (9-10 B) in ScanResponse
    // (<= 28 / 31 B), keeping Primary Adv (28 / 31 B: Flags + TxPower + BAS +
    // ANCS Solicitation) unchanged for reliable iOS background ANCS reconnect.
    if (lovenseService::ENABLE_LOVENSE_EMULATION) {
        (void)lovenseService::addToScanResponse(Bluefruit.ScanResponse);
    }

    const bool nameAdded = Bluefruit.ScanResponse.addName();
    return nameAdded && Bluefruit.ScanResponse.count() <= 31U;
}

bool startAdvertising()
{
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();

    if (!Bluefruit.Advertising.addService(batteryService)) {
        return failBleSetup(F("could not advertise BLE Battery Service"));
    }

    // BLEAncs is a client service, so this emits the 128-bit ANCS
    // Service Solicitation rather than pretending the accessory hosts ANCS.
    if (!Bluefruit.Advertising.addService(ancsClient)) {
        return failBleSetup(F("could not add ANCS Service Solicitation"));
    }

    if (!configureScanResponse()) {
        return failBleSetup(F("scan response exceeds 31-byte BLE budget"));
    }
    Bluefruit.Advertising.restartOnDisconnect(false);

    // Apple recommends an exact 20 ms fast interval, followed by one of its
    // listed slow intervals. 1285 ms (2056 * 0.625 ms) is the longest Apple
    // Accessory Design Guidelines advertising interval.
    Bluefruit.Advertising.setInterval(
        FAST_ADVERTISING_INTERVAL,
        SLOW_ADVERTISING_INTERVAL
    );
    Bluefruit.Advertising.setFastTimeout(FAST_ADVERTISING_TIMEOUT_SECONDS);

    if (!Bluefruit.Advertising.start(0)) {
        return failBleSetup(F("advertising did not start"));
    }

    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.println(F("[BLE] Advertising: 20 ms (30 s), then 1285 ms"));
    }
    return true;
}

void bleEventCallback(ble_evt_t *event)
{
    if (event == nullptr) {
        return;
    }

    crashLog::updateBleStackWatermark();
    switch (event->header.evt_id) {
        case BLE_GAP_EVT_CONNECTED: {
            crashLog::setBleEvtPhase(crashLog::BlePhase::BleEvtConnected);
            const uint16_t connectionHandle = event->evt.gap_evt.conn_handle;
            beginConnectionSession(connectionHandle);
            crashLog::recordEvent(
                crashLog::EventType::BleConnected,
                crashLog::TaskTag::BleEvt,
                connectionHandle,
                connectionGeneration
            );
            crashLog::setBleEvtPhase(crashLog::BlePhase::Idle);
            diagnostics::wakeLoop();
            return;
        }

        case BLE_GAP_EVT_DISCONNECTED: {
            crashLog::setBleEvtPhase(crashLog::BlePhase::BleEvtDisconnected);
            const uint16_t connectionHandle = event->evt.gap_evt.conn_handle;
            const uint8_t reason =
                event->evt.gap_evt.params.disconnected.reason;

            // Never call Serial.print() inside the high-priority BLE task:
            // defer disconnect logging to loop() via atomics.
            lastDisconnectMs.store(millis(), std::memory_order_relaxed);
            lastDisconnectReason.store(reason, std::memory_order_relaxed);
            disconnectLogPending.store(true, std::memory_order_release);

            crashLog::recordEvent(
                crashLog::EventType::BleDisconnected,
                crashLog::TaskTag::BleEvt,
                connectionHandle,
                reason
            );
            endConnectionSession(connectionHandle);
            crashLog::setBleEvtPhase(crashLog::BlePhase::Idle);
            diagnostics::wakeLoop();
            return;
        }

        case BLE_GAP_EVT_CONN_SEC_UPDATE: {
            crashLog::setBleEvtPhase(crashLog::BlePhase::BleEvtSecUpdate);
            const uint16_t connectionHandle = event->evt.gap_evt.conn_handle;
            const uint32_t connectionState = activeConnectionState.load(
                std::memory_order_acquire
            );
            if (
                connectionHandleFromState(connectionState)
                    != connectionHandle
            ) {
                crashLog::setBleEvtPhase(crashLog::BlePhase::Idle);
                return;
            }

            const ble_gap_conn_sec_mode_t &securityMode =
                event->evt.gap_evt.params.conn_sec_update.conn_sec.sec_mode;
            const bool secured =
                securityMode.sm == 1
                && securityMode.lv >= 2;
            encryptedConnectionState.store(
                secured ? connectionState : NO_CONNECTION_STATE,
                std::memory_order_release
            );
            lovenseService::setLinkSecured(secured);
            crashLog::recordEvent(
                crashLog::EventType::BleSecUpdate,
                crashLog::TaskTag::BleEvt,
                connectionHandle,
                secured ? 1UL : 0UL
            );
            crashLog::setBleEvtPhase(crashLog::BlePhase::Idle);
            diagnostics::wakeLoop();
            return;
        }

        case BLE_GAP_EVT_AUTH_STATUS: {
            crashLog::setBleEvtPhase(crashLog::BlePhase::BleEvtSecUpdate);
            const uint16_t connectionHandle = event->evt.gap_evt.conn_handle;
            const uint32_t connectionState = activeConnectionState.load(
                std::memory_order_acquire
            );
            if (
                connectionHandleFromState(connectionState)
                    == connectionHandle
            ) {
                const uint8_t status =
                    event->evt.gap_evt.params.auth_status.auth_status;
                if (status != BLE_GAP_SEC_STATUS_SUCCESS) {
                    crashLog::recordEvent(
                        crashLog::EventType::BleSecUpdate,
                        crashLog::TaskTag::BleEvt,
                        connectionHandle,
                        0x80000000UL | status
                    );
                    authFailureStatus.store(status, std::memory_order_relaxed);
                    authFailedConnectionState.store(
                        connectionState,
                        std::memory_order_release
                    );
                    diagnostics::wakeLoop();
                }
            }
            crashLog::setBleEvtPhase(crashLog::BlePhase::Idle);
            return;
        }

        case BLE_GAP_EVT_CONN_PARAM_UPDATE: {
            const uint16_t connectionHandle = event->evt.gap_evt.conn_handle;
            const uint32_t connectionState = activeConnectionState.load(
                std::memory_order_acquire
            );
            if (
                connectionHandleFromState(connectionState)
                    == connectionHandle
            ) {
                const ble_gap_conn_params_t &params =
                    event->evt.gap_evt.params.conn_param_update.conn_params;
                negotiatedIntervalUnits.store(
                    params.max_conn_interval,
                    std::memory_order_relaxed
                );
                negotiatedSlaveLatency.store(
                    params.slave_latency,
                    std::memory_order_relaxed
                );
                negotiatedSupTimeoutUnits.store(
                    params.conn_sup_timeout,
                    std::memory_order_relaxed
                );
                connParamLogPending.store(true, std::memory_order_release);
                diagnostics::wakeLoop();
            }
            return;
        }

        case BLE_GAP_EVT_ADV_SET_TERMINATED:
            advCheckRequested.store(true, std::memory_order_release);
            diagnostics::wakeLoop();
            return;

        default:
            return;
    }
}

void flushDeferredBleLogs()
{
    if (disconnectLogPending.exchange(false, std::memory_order_acq_rel)) {
        const uint32_t disconnectedAt = lastDisconnectMs.load(
            std::memory_order_relaxed
        );
        const uint8_t reason = lastDisconnectReason.load(
            std::memory_order_relaxed
        );
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.print(F("[BLE] Disconnected at "));
            Serial.print(disconnectedAt);
            Serial.print(F(" ms; reason = 0x"));
            printHexByte(reason);
            Serial.println();
        }
    }

    if (connParamLogPending.exchange(false, std::memory_order_acq_rel)) {
        const uint16_t intervalUnits = negotiatedIntervalUnits.load(
            std::memory_order_relaxed
        );
        const uint16_t latency = negotiatedSlaveLatency.load(
            std::memory_order_relaxed
        );
        const uint16_t timeoutUnits = negotiatedSupTimeoutUnits.load(
            std::memory_order_relaxed
        );
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.print(F("[BLE] Negotiated: "));
            Serial.print((static_cast<uint32_t>(intervalUnits) * 5UL) / 4UL);
            Serial.print(F(" ms, lat "));
            Serial.print(latency);
            Serial.print(F(", sup "));
            Serial.print(static_cast<uint32_t>(timeoutUnits) * 10UL);
            Serial.println(F(" ms"));
        }
    }
}

void updateAdvertisingRestart(unsigned long now)
{
    const bool disconnected =
        connectionHandleFromState(
            activeConnectionState.load(std::memory_order_acquire)
        ) == BLE_CONN_HANDLE_INVALID;

    if (!disconnected) {
        advCheckRequested.store(false, std::memory_order_relaxed);
        return;
    }

    // Advertising health watchdog: if disconnected and no restart is scheduled,
    // verify advertising is still running (both on ADV_SET_TERMINATED and
    // periodically) so the pendant can never silently stop advertising.
    if (!advertisingRestartPending) {
        const bool eventCheck = advCheckRequested.exchange(
            false,
            std::memory_order_acq_rel
        );
        if (eventCheck || static_cast<long>(now - nextAdvWatchdogAt) >= 0) {
            nextAdvWatchdogAt = now + ADV_WATCHDOG_INTERVAL_MS;
            if (!Bluefruit.Advertising.isRunning()) {
                advertisingRestartPending = true;
                advertisingRestartAt = now;
                if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                    Serial.println(F("[BLE] Adv stopped unexpectedly; restarting"));
                }
            }
        }
    }

    if (
        !advertisingRestartPending
        || static_cast<long>(now - advertisingRestartAt) < 0
    ) {
        return;
    }

    advertisingRestartPending = false;
    if (
        connectionHandleFromState(
            activeConnectionState.load(std::memory_order_acquire)
        ) != BLE_CONN_HANDLE_INVALID
    ) {
        return;
    }

    crashLog::setLoopPhase(crashLog::LoopPhase::BleAdvRestart);
    const bool restarted = Bluefruit.Advertising.start(0);
    crashLog::recordEvent(
        crashLog::EventType::BleAdvRestart,
        crashLog::TaskTag::Loop,
        restarted ? 1 : 0
    );
    if (!restarted) {
        advertisingRestartPending = true;
        advertisingRestartAt = now + ADVERTISING_RESTART_DELAY_MS;
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[BLE] Advertising restart failed; retrying"));
        }
        signalBleError();
        return;
    }

    nextAdvWatchdogAt = now + ADV_WATCHDOG_INTERVAL_MS;
    nextStatusAt = now;
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.println(F("[BLE] Advertising restarted"));
    }
}

void notificationCallback(AncsNotification_t *notification)
{
    if (notification == nullptr) {
        return;
    }

    crashLog::updateCallbackStackWatermark();
    const uint32_t connectionState = activeConnectionState.load(
        std::memory_order_acquire
    );
    if (
        connectionHandleFromState(connectionState) == BLE_CONN_HANDLE_INVALID
        || readyConnectionState.load(std::memory_order_acquire)
            != connectionState
    ) {
        return;
    }

    notificationProcessing.store(true, std::memory_order_release);
    if (
        !connectionStateMatches(connectionState)
        || readyConnectionState.load(std::memory_order_acquire)
            != connectionState
    ) {
        notificationProcessing.store(false, std::memory_order_release);
        return;
    }
    crashLog::setAncsCbPhase(crashLog::BlePhase::AncsCallbackEnter);
    notificationProcessor::processNotification(ancsClient, notification);
    crashLog::setAncsCbPhase(crashLog::BlePhase::Idle);
    notificationProcessing.store(false, std::memory_order_release);
}

} // namespace

bool begin()
{
    bleInitialized = false;

    // A large MTU moves occasional ANCS attributes in fewer packets. Idle
    // radio duty cycle is controlled by the GAP intervals negotiated after
    // ANCS setup completes.
    Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
    if (!Bluefruit.begin()) {
#ifdef USE_TINYUSB
        restoreUsbPowerEventsAfterBluefruitFailure();
#endif
        return failBleSetup(F("Bluefruit stack initialization failed"));
    }

    // Enable REG1 internal DC-DC buck converter (external inductors fitted on
    // XIAO nRF52840; never enable REG0/DCDCEN0) and low-power System ON sleep.
    (void)sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
    (void)sd_power_mode_set(NRF_POWER_MODE_LOWPWR);

    Bluefruit.autoConnLed(false);
    Bluefruit.setTxPower(TX_POWER_DBM);
    Bluefruit.setName(lovenseService::advertisedName());

    if (
        !Bluefruit.Periph.setConnIntervalMS(
            CONNECTION_INTERVAL_MIN_MS,
            CONNECTION_INTERVAL_MAX_MS
        )
        || !Bluefruit.Periph.setConnSlaveLatency(CONNECTION_SLAVE_LATENCY)
        || !Bluefruit.Periph.setConnSupervisionTimeoutMS(
            CONNECTION_SUPERVISION_TIMEOUT_MS
        )
    ) {
        return failBleSetup(F("BLE low-power connection setup failed"));
    }

    // Explicitly select Just Works capabilities. Bonding is enabled by default
    // and the Bluefruit stack stores the generated keys in InternalFS.
    Bluefruit.Security.setIOCaps(false, false, false);
    Bluefruit.setEventCallback(bleEventCallback);

    if (!beginBatteryService()) {
        return false;
    }

    if (lovenseService::ENABLE_LOVENSE_EMULATION) {
        lovenseService::setCachedBatteryPercent(currentBatteryLevel);
        if (!lovenseService::begin()) {
            if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                Serial.println(F("[LVS] Init failed; continuing ANCS-only"));
            }
        }
    }

    if (!ancsClient.begin()) {
        return failBleSetup(F("ANCS client initialization failed"));
    }
    ancsClient.setNotificationCallback(notificationCallback);

    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.println(F("[BLE] Ready: 15-30 ms, lat 30, 6000 ms, REG1 DCDC"));
    }

    if (!startAdvertising()) {
        return false;
    }

    const unsigned long now = millis();
    nextStatusAt = now + SEARCH_LED_INTERVAL_MS;
    nextAdvWatchdogAt = now + ADV_WATCHDOG_INTERVAL_MS;
    nextLowBatteryLedAt = now + LOW_BATTERY_LED_INTERVAL_MS;
    bleInitialized = true;
    return true;
}

void update()
{
    if (!bleInitialized) {
        return;
    }

    const unsigned long now = millis();
    flushDeferredBleLogs();
    updateBatteryService(now);
    updateAncsSetup(now);
    updateAdvertisingRestart(now);

    if (static_cast<long>(now - nextLowBatteryLedAt) >= 0) {
        nextLowBatteryLedAt = now + LOW_BATTERY_LED_INTERVAL_MS;

        if (currentBatteryLevel < LOW_BATTERY_PERCENT) {
            if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                Serial.print(F("[BATTERY] Low battery: "));
                Serial.print(currentBatteryLevel);
                Serial.println('%');
            }
            diagnostics::blinkLed(
                LED_RED,
                1,
                diagnostics::LedFeedback::Essential
            );
        }
    }

    if (static_cast<long>(now - nextStatusAt) >= 0) {
        nextStatusAt = now + SEARCH_LED_INTERVAL_MS;

        if (
            connectionHandleFromState(
                activeConnectionState.load(std::memory_order_acquire)
            ) == BLE_CONN_HANDLE_INVALID
            && Bluefruit.Advertising.isRunning()
        ) {
            if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
                Serial.println(F("[BLE] Advertising; waiting for iPhone"));
            }
            diagnostics::blinkLed(
                LED_BLUE,
                1,
                diagnostics::LedFeedback::Essential,
                SEARCH_LED_ON_MS,
                SEARCH_LED_ON_MS
            );
        }
    }
}

void clearBonds()
{
    if (!bleInitialized) {
        return;
    }

    if (
        connectionHandleFromState(
            activeConnectionState.load(std::memory_order_acquire)
        ) != BLE_CONN_HANDLE_INVALID
    ) {
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[SEC] Disconnect before clearing bonds"));
        }
        return;
    }

    Bluefruit.Periph.clearBonds();
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.println(F("[SEC] Bonds cleared; Forget This Device on iPhone"));
    }
    diagnostics::blinkLed(LED_RED, 2);
}

void retryAncsConnection()
{
    if (!bleInitialized) {
        return;
    }

    const unsigned long now = millis();
    readyConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_release
    );
    authFailedConnectionState.store(
        NO_CONNECTION_STATE,
        std::memory_order_release
    );
    consecutiveAncsFailures = 0;
    connParamUpdatePending = false;
    cleanupDisconnectAttemptCount = 0;
    cleanupDisconnectRetryAt = now;

    const uint32_t connectionState = activeConnectionState.load(
        std::memory_order_acquire
    );
    const uint16_t connectionHandle = connectionHandleFromState(
        connectionState
    );
    if (connectionHandle == BLE_CONN_HANDLE_INVALID) {
        // Avoid forcing an unnecessary extra disconnect when already cleanly
        // disconnected unless stale ANCS handles remain open.
        cleanupOnNextConnection = ancsClient.discovered();
        if (advertisingRestartPending) {
            advertisingRestartAt = now;
        } else if (!Bluefruit.Advertising.isRunning()) {
            advertisingRestartPending = true;
            advertisingRestartAt = now;
        }
        if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
            Serial.println(F("[ANCS] Retry reset; advertising ready"));
        }
        diagnostics::wakeLoop();
        return;
    }

    cleanupOnNextConnection = true;
    ancsSetupState = AncsSetupState::Failed;
    if (diagnostics::serialReadyFor(SERIAL_LOG_MIN_BYTES)) {
        Serial.println(F("[ANCS] Manual BLE reconnect requested"));
    }
    diagnostics::wakeLoop();
}

unsigned long nextWakeMs(unsigned long now)
{
    if (!bleInitialized) {
        return 60000UL;
    }

    const uint32_t connectionState = activeConnectionState.load(
        std::memory_order_acquire
    );
    if (
        connectionState != managedConnectionState
        || disconnectLogPending.load(std::memory_order_acquire)
        || connParamLogPending.load(std::memory_order_acquire)
        || advCheckRequested.load(std::memory_order_acquire)
    ) {
        return 0;
    }

    const uint16_t connectionHandle = connectionHandleFromState(
        connectionState
    );
    if (
        connectionHandle != BLE_CONN_HANDLE_INVALID
        && !cleanupOnNextConnection
    ) {
        if (
            authFailedConnectionState.load(std::memory_order_acquire)
                == connectionState
        ) {
            return 0;
        }
        if (
            ancsSetupState == AncsSetupState::Idle
            && encryptedConnectionState.load(std::memory_order_acquire)
                == connectionState
        ) {
            return 0;
        }
    }

    unsigned long bestMs = 60000UL;

    tightenWakeMs(bestMs, now, nextChargingStatusUpdateAt);
    if (batterySampleDeferred) {
        if (!hapticManager::isActive()) {
            bestMs = 0;
        } else if (250UL < bestMs) {
            bestMs = 250UL;
        }
    } else {
        tightenWakeMs(bestMs, now, nextBatteryLevelUpdateAt);
    }

    tightenWakeMs(bestMs, now, nextLowBatteryLedAt);

    if (connectionHandle == BLE_CONN_HANDLE_INVALID) {
        if (advertisingRestartPending) {
            tightenWakeMs(bestMs, now, advertisingRestartAt);
        } else {
            tightenWakeMs(bestMs, now, nextAdvWatchdogAt);
        }
        tightenWakeMs(bestMs, now, nextStatusAt);
    } else if (cleanupOnNextConnection) {
        if (!recoveryDisconnectExpected) {
            if (notificationProcessing.load(std::memory_order_acquire)) {
                if (50UL < bestMs) {
                    bestMs = 50UL;
                }
            } else {
                tightenWakeMs(bestMs, now, cleanupDisconnectRetryAt);
            }
        }
    } else if (ancsSetupState == AncsSetupState::Idle) {
        tightenWakeMs(bestMs, now, pairingDeadlineAt);
    } else if (ancsSetupState == AncsSetupState::Waiting) {
        if (notificationProcessing.load(std::memory_order_acquire)) {
            if (50UL < bestMs) {
                bestMs = 50UL;
            }
        } else {
            tightenWakeMs(bestMs, now, nextAncsSetupAt);
        }
    } else if (ancsSetupState == AncsSetupState::Ready && connParamUpdatePending) {
        if (notificationProcessing.load(std::memory_order_acquire)) {
            if (50UL < bestMs) {
                bestMs = 50UL;
            }
        } else {
            tightenWakeMs(bestMs, now, nextConnParamUpdateAt);
        }
    }

    return bestMs;
}

} // namespace bleManager

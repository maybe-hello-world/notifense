#include "notification_processor.h"

#include <string.h>

#include "crash_log.h"
#include "diagnostics.h"
#include "haptic_manager.h"

namespace notificationProcessor {
namespace {

constexpr hapticManager::HapticPattern DEFAULT_NOTIFICATION_PATTERN =
    hapticManager::HapticPattern::Default;
constexpr hapticManager::HapticPattern IMPORTANT_NOTIFICATION_PATTERN =
    hapticManager::HapticPattern::Important;

struct AppHapticRule {
    const char *appId;
    hapticManager::HapticPattern pattern;
};

struct CategoryHapticRule {
    uint8_t categoryId;
    hapticManager::HapticPattern pattern;
};

// App-specific haptic pattern rules (played via DRV2605L 8-slot sequencer).
constexpr AppHapticRule APP_HAPTIC_RULES[] = {
    {"com.google.Gmail", hapticManager::HapticPattern::Gmail},
    {"com.google.Calendar", hapticManager::HapticPattern::Calendar},
    {"com.openai.chat", hapticManager::HapticPattern::ChatGpt},
    {"com.hammerandchisel.discord", hapticManager::HapticPattern::Discord},
    {"ph.telegra.Telegraph", hapticManager::HapticPattern::Telegram},
};

// Sparse category mapping.
// ANCS category IDs correspond to the CATEGORY_NAMES table:
// 0 Other
// 1 Incoming Call
// 2 Missed Call
// 3 Voice Mail
// 4 Social
// 5 Schedule
// 6 Email
// 7 News
// 8 Health/Fitness
// 9 Business/Finance
// 10 Location
// 11 Entertainment
constexpr CategoryHapticRule CATEGORY_HAPTIC_RULES[] = {
    {1, hapticManager::HapticPattern::IncomingCall}, // Incoming Call
    {2, hapticManager::HapticPattern::MissedCall},   // Missed Call
};

const char *const EVENT_NAMES[] = {
    "Added",
    "Modified",
    "Removed"
};

const char *const CATEGORY_NAMES[] = {
    "Other",
    "Incoming Call",
    "Missed Call",
    "Voice Mail",
    "Social",
    "Schedule",
    "Email",
    "News",
    "Health and Fitness",
    "Business and Finance",
    "Location",
    "Entertainment"
};

const AppHapticRule *findAppRule(const NotificationDetails &notification)
{
    if (notification.appIdLength == 0) {
        return nullptr;
    }

    for (const auto &rule : APP_HAPTIC_RULES) {
        const size_t ruleLength = strlen(rule.appId);

        if (
            notification.appIdLength == ruleLength
            && memcmp(notification.appId, rule.appId, ruleLength) == 0
        ) {
            return &rule;
        }
    }

    return nullptr;
}

const CategoryHapticRule *findCategoryRule(uint8_t categoryId)
{
    for (const auto &rule : CATEGORY_HAPTIC_RULES) {
        if (rule.categoryId == categoryId) {
            return &rule;
        }
    }

    return nullptr;
}

} // namespace

void decideNotificationAction(const NotificationDetails &notification)
{
    // Ignore silent or pre-existing notifications.
    if (notification.preExisting || notification.silent) {
        return;
    }

    // Only react to newly-added notifications.
    if (notification.eventId != ANCS_EVT_NOTIFICATION_ADDED) {
        return;
    }

    crashLog::setAncsCbPhase(crashLog::BlePhase::AncsHapticQueue);

    // Important notifications get a distinct pre-notification pattern.
    if (notification.important) {
        hapticManager::playPattern(IMPORTANT_NOTIFICATION_PATTERN);
    }

    // 1. App-specific rule has highest priority.
    if (const AppHapticRule *rule = findAppRule(notification)) {
        hapticManager::playPattern(rule->pattern);
        return;
    }

    // 2. Otherwise try category-specific rule.
    if (const CategoryHapticRule *rule =
            findCategoryRule(notification.categoryId)) {
        hapticManager::playPattern(rule->pattern);
        return;
    }

    // 3. Otherwise default notification pattern.
    hapticManager::playPattern(DEFAULT_NOTIFICATION_PATTERN);
}

// Internal parsing, printing, and dispatch code below is not intended for
// modification when changing notification-to-haptic behavior.

namespace {

const char *eventName(uint8_t eventId)
{
    if (eventId < (sizeof(EVENT_NAMES) / sizeof(EVENT_NAMES[0]))) {
        return EVENT_NAMES[eventId];
    }
    return "Unknown";
}

const char *categoryName(uint8_t categoryId)
{
    if (categoryId < (sizeof(CATEGORY_NAMES) / sizeof(CATEGORY_NAMES[0]))) {
        return CATEGORY_NAMES[categoryId];
    }
    return "Unknown";
}

bool shouldFetchAttributes(const NotificationDetails &notification)
{
    return notification.eventId == ANCS_EVT_NOTIFICATION_ADDED
        && !notification.preExisting
        && !notification.silent;
}

void loadNotificationAttributes(
    BLEAncs &ancsClient,
    NotificationDetails &notification
)
{
    crashLog::setAncsCbPhase(crashLog::BlePhase::AncsGetAppId);
    notification.appIdLength = ancsClient.getAppID(
        notification.uid,
        notification.appId,
        sizeof(notification.appId) - 1
    );

    if (notification.appIdLength >= sizeof(notification.appId)) {
        notification.appIdLength = sizeof(notification.appId) - 1;
    }
    notification.appId[notification.appIdLength] = '\0';

    if (notification.appIdLength > 0) {
        crashLog::setLastAppId(notification.appId, notification.appIdLength);
    }
}

void printNotificationDetails(const NotificationDetails &notification)
{
    // This runs on the priority-2 ada_callback task. Guard every write with
    // serialReadyFor() so a stalled USB reader can never block and starve
    // loop_task or SoftDevice deferred handlers.
    if (!shouldFetchAttributes(notification)) {
        if (!diagnostics::serialReadyFor(64)) {
            return;
        }
        Serial.print(
            notification.eventId == ANCS_EVT_NOTIFICATION_REMOVED
                ? F("[ANCS] Removed cat=")
                : F("[ANCS] Ignored evt=")
        );
        if (notification.eventId != ANCS_EVT_NOTIFICATION_REMOVED) {
            Serial.print(notification.eventId);
            Serial.print(F(" cat="));
        }
        Serial.print(notification.categoryId);
        Serial.print(F(" uid="));
        Serial.print(notification.uid);
        Serial.print(F(" pre="));
        Serial.print(notification.preExisting ? 1 : 0);
        Serial.print(F(" sil="));
        Serial.println(notification.silent ? 1 : 0);
        return;
    }

    if (!diagnostics::serialReadyFor(48)) {
        return;
    }
    Serial.println();
    Serial.println(F("========== iOS notification =========="));

    if (!diagnostics::serialReadyFor(48)) {
        return;
    }
    Serial.print(F("[ANCS] Event: "));
    Serial.print(eventName(notification.eventId));
    Serial.print(F(" ("));
    Serial.print(notification.eventId);
    Serial.println(')');

    if (!diagnostics::serialReadyFor(56)) {
        return;
    }
    Serial.print(F("[ANCS] Category: "));
    Serial.print(categoryName(notification.categoryId));
    Serial.print(F(" ("));
    Serial.print(notification.categoryId);
    Serial.println(')');

    if (!diagnostics::serialReadyFor(48)) {
        return;
    }
    Serial.print(F("[ANCS] Count: "));
    Serial.print(notification.categoryCount);
    Serial.print(F(", UID: "));
    Serial.println(notification.uid);

    if (!diagnostics::serialReadyFor(56)) {
        return;
    }
    Serial.print(F("[ANCS] Flags: sil="));
    Serial.print(notification.silent ? 1 : 0);
    Serial.print(F(" imp="));
    Serial.print(notification.important ? 1 : 0);
    Serial.print(F(" pre="));
    Serial.print(notification.preExisting ? 1 : 0);
    Serial.print(F(" pos="));
    Serial.print(notification.positiveAction ? 1 : 0);
    Serial.print(F(" neg="));
    Serial.println(notification.negativeAction ? 1 : 0);

    const size_t appLineLen = 20U + (
        notification.appIdLength > 0 ? notification.appIdLength : 13U
    );
    if (diagnostics::serialReadyFor(appLineLen)) {
        Serial.print(F("[ANCS] App ID: "));
        Serial.println(
            notification.appIdLength > 0 ? notification.appId : "<unavailable>"
        );
    }

    if (diagnostics::serialReadyFor(44)) {
        Serial.println(F("======================================"));
    }
}

} // namespace

void processNotification(
    BLEAncs &ancsClient,
    const AncsNotification_t *notification
)
{
    if (notification == nullptr) {
        return;
    }

    // Stored statically rather than on the 3 KB ada_callback task stack;
    // Bluefruit dispatches ANCS notification callbacks sequentially on one task.
    static NotificationDetails details;
    memset(&details, 0, sizeof(details));

    details.eventId = notification->eventID;
    details.categoryId = notification->categoryID;
    details.categoryCount = notification->categoryCount;
    details.uid = notification->uid;
    details.silent = notification->eventFlags.silent;
    details.important = notification->eventFlags.important;
    details.preExisting = notification->eventFlags.preExisting;
    details.positiveAction = notification->eventFlags.positiveAction;
    details.negativeAction = notification->eventFlags.NegativeAction;

    const unsigned long startedAt = millis();
    const uint16_t evtCat = static_cast<uint16_t>(
        (static_cast<uint16_t>(details.eventId) << 8) | details.categoryId
    );
    crashLog::recordEvent(
        crashLog::EventType::AncsNotifRecv,
        crashLog::TaskTag::AncsCb,
        evtCat,
        details.uid
    );

    if (shouldFetchAttributes(details)) {
        loadNotificationAttributes(ancsClient, details);
        const uint16_t lenInfo = static_cast<uint16_t>(
            (details.appIdLength & 0xFFU) << 8
        );
        const uint32_t flagInfo =
            (details.silent ? 0x01UL : 0UL)
            | (details.important ? 0x02UL : 0UL)
            | (details.preExisting ? 0x04UL : 0UL);
        crashLog::recordEvent(
            crashLog::EventType::AncsNotifAttrs,
            crashLog::TaskTag::AncsCb,
            lenInfo,
            flagInfo
        );
    }

    printNotificationDetails(details);
    crashLog::setAncsCbPhase(crashLog::BlePhase::AncsDecideAction);
    decideNotificationAction(details);
    crashLog::recordEvent(
        crashLog::EventType::AncsNotifDone,
        crashLog::TaskTag::AncsCb,
        static_cast<uint16_t>(details.uid & 0xFFFFUL),
        millis() - startedAt
    );
}

} // namespace notificationProcessor

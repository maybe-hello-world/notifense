#pragma once

#include <Arduino.h>
#include <bluefruit.h>

namespace notificationProcessor {

constexpr uint8_t ATTRIBUTE_BUFFER_SIZE = 128;

// Extra ANCS text attribute buffers (appName, title, subtitle, message, date)
// are omitted while text fetching is disabled to save 640 B of static RAM.
struct NotificationDetails {
    uint8_t eventId;
    uint8_t categoryId;
    uint8_t categoryCount;
    uint32_t uid;

    bool silent;
    bool important;
    bool preExisting;
    bool positiveAction;
    bool negativeAction;

    char appId[ATTRIBUTE_BUFFER_SIZE];
    uint16_t appIdLength;
};

void decideNotificationAction(const NotificationDetails &notification);
void processNotification(
    BLEAncs &ancsClient,
    const AncsNotification_t *notification
);

} // namespace notificationProcessor

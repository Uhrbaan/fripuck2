#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "commands_builder.h"
#include "commands.h"
#include <freertos/queue.h>

#include "network/tcp.h"
#include "notify.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Commands, x)

static const char* TAG = "NOTIFY";

/** Longest message kept in a notification. */
#define NOTIFY_MAX_MESSAGE 255

/** Static builder: notifications are rare and always built from task context. */
static flatcc_builder_t notify_builder;
static bool notify_builder_ready = false;

/**
 * @brief Builds a one-command CommandBatch carrying a Notification and queues it for TCP.
 */
static void notify_send_text(FripuckProtocol_Commands_ErrorCode_enum_t code, const char* filename, int8_t slot,
                             const char* message) {
    if (tcp_transmit_queue == NULL) {
        ESP_LOGW(TAG, "TCP link not initialised, dropping notification: %s", message ? message : "");
        return;
    }

    if (!notify_builder_ready) {
        if (flatcc_builder_init(&notify_builder) != 0) {
            ESP_LOGE(TAG, "Could not initialise the FlatBuffer builder");
            return;
        }
        notify_builder_ready = true;
    }

    int err = 0;
    err |= ns(CommandBatch_start_as_root)(&notify_builder);
    err |= ns(CommandBatch_timestamp_add)(&notify_builder, (uint64_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));

    err |= ns(Notification_start)(&notify_builder);
    err |= ns(Notification_code_add)(&notify_builder, code);
    if (message != NULL && message[0] != '\0') {
        err |= ns(Notification_message_create_str)(&notify_builder, message);
    }
    if (filename != NULL && filename[0] != '\0') {
        err |= ns(Notification_filename_create_str)(&notify_builder, filename);
    }
    err |= ns(Notification_slot_add)(&notify_builder, slot);
    ns(Notification_ref_t) notification = ns(Notification_end)(&notify_builder);

    // One command per batch. Command.Command is a union: "Notification_add" writes
    // both the type tag and the value in one call.
    err |= ns(Command_start)(&notify_builder);
    err |= ns(Command_command_Notification_add)(&notify_builder, notification);
    ns(Command_ref_t) command = ns(Command_end)(&notify_builder);

    err |= ns(CommandBatch_commands_start)(&notify_builder);
    if (ns(CommandBatch_commands_push)(&notify_builder, command) == 0) err |= 1;
    err |= ns(CommandBatch_commands_end)(&notify_builder);

    // End the flatbuffer
    if (ns(CommandBatch_end_as_root)(&notify_builder) == 0) err |= 1;

    if (err != 0) {
        ESP_LOGE(TAG, "Could not build the notification");
        flatcc_builder_reset(&notify_builder);
        return;
    }

    size_t size = 0;
    void* buffer = flatcc_builder_finalize_buffer(&notify_builder, &size);

    if (buffer == NULL || size == 0 || size > sizeof(((request_queue_item*)0)->buffer)) {
        ESP_LOGW(TAG, "Notification could not be built (%u bytes), dropped", (unsigned)size);
        flatcc_builder_reset(&notify_builder);
        return;
    }

    static request_queue_item item;
    memcpy(item.buffer, buffer, size);
    item.size = size;
    flatcc_builder_free(buffer);

    if (xQueueSend(tcp_transmit_queue, &item, pdMS_TO_TICKS(10)) != pdTRUE) {
        ESP_LOGW(TAG, "TCP transmit queue full, notification dropped");
    } else {
        ESP_LOGI(TAG, "Notification sent (code %d): %s", (int)code, message ? message : "");
    }

    flatcc_builder_reset(&notify_builder);
}

void notify_send(FripuckProtocol_Commands_ErrorCode_enum_t code, const char* filename, int8_t slot,
                 const char* message) {
    notify_send_text(code, filename, slot, message);
}

void notify_printf(FripuckProtocol_Commands_ErrorCode_enum_t code, const char* filename, int8_t slot, const char* fmt,
                   ...) {
    char message[NOTIFY_MAX_MESSAGE];
    va_list args;
    va_start(args, fmt);
    vsnprintf(message, sizeof(message), fmt, args);
    va_end(args);

    notify_send_text(code, filename, slot, message);
}

#ifndef SRC_NOTIFY_H
#define SRC_NOTIFY_H

#include <stdint.h>

#include "commands_reader.h"

/**
 * @brief Sends a Notification packet to the connected host over TCP.
 *
 * Used for anything the user must learn about but that is not sensor data: a file
 * that could not be written, a Lua script that does not compile, a script that
 * failed at boot. The packet is a one-command `CommandBatch` carrying a
 * `Notification` and is queued on the TCP transmitter; it is silently dropped when
 * no host is connected.
 *
 * @param code     Machine-readable error code (from `commands.fbs`).
 * @param filename File concerned, may be `NULL`.
 * @param slot     Selector slot, `-1` if unrelated.
 * @param message  Human readable detail (format string is NOT supported: plain text).
 */
void notify_send(FripuckProtocol_Commands_ErrorCode_enum_t code, const char* filename, int8_t slot,
                 const char* message);

/**
 * @brief Sends a Notification built from a printf-style format string.
 *
 * Convenience wrapper for messages that contain numbers (Lua line numbers, byte
 * counts, ...). The formatted text is truncated to fit one TCP packet.
 *
 * @param code     Machine-readable error code.
 * @param filename File concerned, may be `NULL`.
 * @param slot     Selector slot, `-1` if unrelated.
 * @param fmt      printf format string.
 * @param ...      Format arguments.
 */
void notify_printf(FripuckProtocol_Commands_ErrorCode_enum_t code, const char* filename, int8_t slot,
                   const char* fmt, ...) __attribute__((format(printf, 4, 5)));

#endif

#ifndef LUA_VM_CONSOLE_H
#define LUA_VM_CONSOLE_H

#include <lua.h>

#include "commands_reader.h"

/**
 * @file
 * @brief Sends the Lua VM's output (print + runtime errors) to the host over TCP.
 *
 * The VM has no terminal: without this, `print()` goes to the ESP32 console and a
 * runtime error only reaches the ESP log, so a student running a script from
 * Python learns nothing. Every line written here leaves the robot as one
 * `ConsoleLine` command in a `CommandBatch`, tagged as @ref Stream_Stdout or
 * @ref Stream_Stderr. The host receives them through `robot.console` /
 * `robot.on_console(fn)` and can print them as if they had run locally.
 *
 * Writes are line-buffered: text is cut at `\n` and one packet carries one whole
 * line. A line that does not end yet is kept in a small buffer and only sent when
 * it is terminated or when it gets too long, so `print("a" .. b)` costs one packet.
 *
 * @section console_limits Limits
 * The output rate is capped (see @ref CONSOLE_MAX_LINES_PER_SECOND). When a script
 * prints faster than that, the excess is dropped and a single
 * "(output truncated)" line is sent, once per second at most. Errors also go to
 * the ESP log, so they stay visible when no host is connected.
 *
 * @section console_tasks Concurrency
 * All functions must be called from the Lua VM task, which is the only task that
 * ever touches the Lua state.
 */

/** Number of lines allowed per second before the output is truncated. */
#define CONSOLE_MAX_LINES_PER_SECOND 50

/** Longest line kept in the line buffer; longer output is cut into several lines. */
#define CONSOLE_LINE_MAX 180

/**
 * @brief Installs the VM's output redirection into `L`.
 *
 * Replaces the global `print` with a C function that formats its arguments the
 * same way the standard library does and sends the result one line at a time.
 * Must be called after `luaL_openlibs()` and before any script runs.
 *
 * @param L Lua state whose output is to be redirected.
 */
void lua_console_install(lua_State* L);

/**
 * @brief Appends raw characters to the output line buffer.
 *
 * Characters are accumulated until a newline, at which point the complete line is
 * sent as a `ConsoleLine`. Used by `print` and by the VM to report errors.
 *
 * @param stream @ref Stream_Stdout for `print`, @ref Stream_Stderr for errors.
 * @param text   Bytes to append; may contain any number of newlines.
 * @param length Number of bytes in @p text.
 */
void lua_console_write(FripuckProtocol_Commands_Stream_enum_t stream, const char* text, size_t length);

/**
 * @brief Sends whatever is left in the line buffer.
 *
 * Errors do not always end with a newline: call this after reporting one so the
 * text does not sit in the buffer until the next print.
 *
 * @param stream Stream tag used for the flushed line.
 */
void lua_console_flush(FripuckProtocol_Commands_Stream_enum_t stream);

#endif

#ifndef SRC_LUA_CHECK_H
#define SRC_LUA_CHECK_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Compiles a Lua source buffer without executing it.
 *
 * Used at upload time: a script with a syntax error would otherwise only be
 * discovered at the next boot, long after the student stopped watching the console.
 * On failure a Notification carrying the line-numbered Lua error is sent to the host.
 *
 * @param source    File content.
 * @param length    Content length in bytes.
 * @param filename  File name, used in the error message.
 * @param slot      Selector slot, used in the error message.
 * @return `0` if the source compiles (or is not a Lua file), `-1` on a syntax error.
 */
int lua_source_check(const uint8_t* source, size_t length, const char* filename, int8_t slot);

#endif

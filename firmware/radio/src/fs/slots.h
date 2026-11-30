#ifndef SRC_SLOT_PATH_H
#define SRC_SLOT_PATH_H

#include <stddef.h>
#include <stdint.h>

#include "storage.h"

/**
 * @brief Directory holding the files of one selector slot.
 *
 * Single source of truth for the slot layout: the upload handler writes there and
 * the Lua VM boots from there. Slots are named in **hexadecimal** after the
 * selector label (``/lfs/0`` ... ``/lfs/F``), which is also how the radio logs and
 * reports the selector position.
 *
 * @param slot Selector slot, 0 to 15.
 * @param out  Destination buffer.
 * @param size Capacity of @p out.
 * @return `0` on success, `-1` if the slot is invalid or @p out is too small.
 */
int slot_directory(uint8_t slot, char* out, size_t size);

/**
 * @brief Path of the boot script of one slot (``<slot dir>/init.lua``).
 *
 * @param slot Selector slot, 0 to 15.
 * @param out  Destination buffer.
 * @param size Capacity of @p out.
 * @return `0` on success, `-1` if the slot is invalid or @p out is too small.
 */
int slot_boot_script(uint8_t slot, char* out, size_t size);

/** @brief Number of selector slots. */
#define SLOT_COUNT 16

#endif

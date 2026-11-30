#include <stdio.h>

#include "slots.h"

int slot_directory(uint8_t slot, char* out, size_t size) {
    if (slot >= SLOT_COUNT || out == NULL) return -1;
    // Hexadecimal: the selector is numbered 0-F, so the directory matches the label.
    if (snprintf(out, size, STORAGE_MOUNT_POINT "/%X", (unsigned)slot) < 0) return -1;
    return 0;
}

int slot_boot_script(uint8_t slot, char* out, size_t size) {
    if (slot >= SLOT_COUNT || out == NULL) return -1;
    if (snprintf(out, size, STORAGE_MOUNT_POINT "/%X/init.lua", (unsigned)slot) < 0) return -1;
    return 0;
}

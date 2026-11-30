#include <stdio.h>

#include "slots.h"

int slot_directory(uint8_t slot, char* out, size_t size) {
    if (slot >= SLOT_COUNT || out == NULL) return -1;
    // Decimal: the selector value is a plain number shown to the user as such.
    if (snprintf(out, size, "/lfs/%u", (unsigned)slot) < 0) return -1;
    return 0;
}

int slot_boot_script(uint8_t slot, char* out, size_t size) {
    if (slot >= SLOT_COUNT || out == NULL) return -1;
    if (snprintf(out, size, "/lfs/%u/init.lua", (unsigned)slot) < 0) return -1;
    return 0;
}

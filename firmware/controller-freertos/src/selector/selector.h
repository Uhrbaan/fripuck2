/**
 * @file selector.h
 * @brief Reads the 16-position rotary selector of the e-puck2.
 *
 * Four GPIO inputs (`SEL_0`..`SEL_3`) are read as a 4-bit binary value. The value is
 * published with every telemetry packet by the telemetry task and is used by the
 * radio chip to decide which Lua boot slot (`/lfs/<X>/init.lua`) to load.
 *
 * There is no lifecycle and no start/stop: reading is a single GPIO access.
 */

#pragma once

#include <stdint.h>

/**
 * @brief Reads the current selector position.
 * @return The position, `0` to `15`.
 */
uint8_t get_selector(void);

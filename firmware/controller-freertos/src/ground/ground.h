/**
 * @file ground.h
 * @brief Ground and cliff sensors (three downward + two edge sensors, I2C `0x60`).
 *
 * A small companion chip returns 21 bytes per reading:
 *
 * | Bytes | Content |
 * |---|---|
 * | 0–5 | three ground values (`delta`), big-endian |
 * | 6–11 | three ground ambient values, big-endian |
 * | 12 | software revision of the companion chip (skipped) |
 * | 13–16 | two cliff values (`delta`), big-endian |
 * | 17–20 | two cliff ambient values, big-endian |
 *
 * The module polls at 25 Hz and pushes one `GroundData` sample per reading to
 * telemetry (sensor id 2). A failed I2C read skips the sample instead of publishing
 * garbage.
 */

#ifndef SRC_GROUND_H
#define SRC_GROUND_H

#include "sensors_builder.h"

/**
 * @brief Starts polling the ground sensors. Idempotent.
 *
 * Probes the chip once before creating the task: if it does not answer, the call
 * fails and nothing is registered.
 *
 * @param argument Unused, may be `NULL`.
 * @return `HAL_OK` on success (or already running), `HAL_ERROR` if the sensor does
 *         not answer or the task/telemetry sensor could not be created.
 */
int ground_start(void* argument);

/**
 * @brief Stops polling, unregisters the telemetry sensor and clears the buffer.
 *
 * Safe to call when not running; `ground_start()` can be called again.
 */
void ground_stop(void);

#endif

/**
 * @file tof.h
 * @brief VL53L0X laser time-of-flight distance sensor (front of the robot).
 *
 * The sensor is configured by `tof_init()` (in the boot path, on the shared I2C bus)
 * and then sampled by a task started with `tof_start()`. Each sample carries the
 * distance in millimetres and a timestamp, and is pushed to telemetry (sensor id 3).
 *
 * The VL53L0X runs in continuous ranging mode: `tof_get_last_distance()` only reads
 * the last completed measurement, it does not start a new one.
 */

#ifndef SRC_TOF_H
#define STC_TOF_H

#include <inttypes.h>
#include <stm32f4xx_hal_i2c.h>
#include "flatcc/flatcc.h"
#include "sensors_builder.h"
#include <cmsis_os.h>

/** One distance sample as stored in the telemetry ring buffer. */
struct tof_reading_t {
    uint16_t distance;        /**< Distance in millimetres. */
    uint16_t timestamp_offset;/**< Sampling time, ms, truncated to 16 bits. */
};

/**
 * @brief Packs the TOF ring buffer into a FlatBuffer vector.
 *
 * @warning Not implemented; TOF telemetry is packed by `telemetry.c` through the
 * generic ring-buffer path.
 *
 * @param builder FlatBuffers builder to append to.
 * @param limit   Maximum number of samples to pack.
 * @return Number of samples packed.
 */
uint32_t pack_tof_to_vector(flatcc_builder_t* builder, uint32_t limit);

/**
 * @brief Starts sampling the TOF into the telemetry ring buffer. Idempotent.
 *
 * @param argument Sampling period hint, as a pointer to one of @ref tof_accuracy
 *        (`(void*)TOF_HIGH_SPEED`); `NULL` selects `TOF_HIGH_SPEED`.
 * @return `HAL_OK` on success (or already running), `HAL_ERROR` if the task or the
 *         telemetry sensor could not be created.
 */
int tof_start(void* argument);

/**
 * @brief Stops sampling and unregisters the sensor.
 *
 * The VL53L0X itself keeps ranging; `tof_start()` can be called again.
 */
void tof_stop(void);

/** @brief Accuracy configurations of the TOF; the values are the measurement time in µs. */
enum tof_accuracy {
    TOF_LONG_RANGE = 33000,   /**< Long range, lower quality. */
    TOF_HIGH_ACCURACY = 200000,/**< Slowest, best quality. */
    TOF_HIGH_SPEED = 20000,   /**< Fast, default. */
};

/**
 * @brief Configures the VL53L0X and starts continuous ranging.
 *
 * Call once during boot, after `i2c_init()`. The sensor must be reachable, otherwise
 * the function fails and the TOF module cannot be started later.
 *
 * @param i2c_handle I2C handle (the shared `hi2c1`).
 * @param accuracy   Accuracy/range preset.
 * @return `0` on success, `-1` on any configuration error (an LED is set).
 */
int tof_init(I2C_HandleTypeDef* i2c_handle, enum tof_accuracy accuracy);

/**
 * @brief Reads the most recent measurement without starting a new one.
 *
 * @param out_distance_mm Receives the distance in millimetres.
 * @return `0` if the measurement is valid, non-zero if the target is out of range
 *         (the value should then be ignored).
 */
int tof_get_last_distance(uint16_t* out_distance_mm);

#endif

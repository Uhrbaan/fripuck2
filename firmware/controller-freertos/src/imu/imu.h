/**
 * @file imu.h
 * @brief Inertial measurement unit (MPU-9250 or ICM-20948) sampling.
 *
 * A task reads the sensor every 40 ms through the MPU-9250 driver in
 * `lib/mpu9250` (the ICM-20948 is not handled by this firmware version), packs the
 * result in an `ImuData` sample (accelerometer m/s², gyroscope rad/s, magnetometer
 * µT, temperature °C, timestamp) and pushes it to telemetry (sensor id 6).
 *
 * The I2C read happens outside the data mutex so the telemetry task is never blocked
 * by bus latency; only the copy into the ring buffer is protected.
 *
 * The magnetometer reads 0: the e-puck2-F4 board revision leaves the MPU-9250
 * auxiliary I2C (and therefore the magnetometer) unusable.
 */

#ifndef SRC_IMU_H
#define SRC_IMU_H

#include "sensors_builder.h"

/**
 * @brief Starts the IMU task. Idempotent.
 *
 * Checks that the sensor answers, configures it (±2 g, ±250 dps, 100 Hz sample
 * divider), registers the telemetry sensor and starts the sampling task.
 *
 * @return `HAL_OK` on success (or already running), `HAL_ERROR` if the sensor does
 *         not answer or the configuration/task creation fails.
 * @note `i2c_init()` must have run first.
 */
int imu_start(void);

/**
 * @brief Stops the sampling task, unregisters the telemetry sensor and clears the buffer.
 *
 * Safe to call when not running; `imu_start()` can be called again.
 */
void imu_stop(void);

/**
 * @brief Packs the IMU ring buffer into a FlatBuffer vector.
 *
 * @warning Not implemented; IMU telemetry is packed by `telemetry.c` through the
 * generic ring-buffer path.
 *
 * @param builder FlatBuffers builder to append to.
 * @param limit   Maximum number of samples to pack.
 * @return Number of samples packed.
 */
uint32_t pack_imu_to_vector(flatcc_builder_t* builder, uint32_t limit);

#endif

/**
 * @file telemetry.h
 * @brief Sensor registration and packetisation for the radio link.
 *
 * Every module that produces periodic data registers here. The telemetry task then
 * builds `SensorBatch` FlatBuffers packets (one per SPI transaction) out of the
 * registered ring buffers and sends them to the radio chip, which forwards them over
 * UDP.
 *
 * ## Choosing what to send
 *
 * For each packet the task picks the sensor with the highest
 * `priority + age` that has data and has not been packed yet in this packet, appends
 * as many consecutive samples as fit in the byte budget, and repeats until the packet
 * is full or the sensors are exhausted. Audio has its own cap
 * (`MAX_AUDIO_BYTES_PER_PACKET` in `telemetry_conf.h`) and is packed as one sensor for
 * all its channels.
 *
 * ## Adding a sensor
 *
 * 1. Add a case for your sensor id in `generic_pack()` (or a dedicated packer for
 *    non-ring-buffer data, like audio).
 * 2. Call `register_sensor()` from your module's `*_start()`, and `unregister_sensor()`
 *    from `*_stop()`.
 * 3. Keep the ring buffer's `write_pointer` wrapped with `% max_elem`.
 */

#ifndef TELEMETRY_LIB_H
#define TELEMETRY_LIB_H

#include <inttypes.h>
#include <cmsis_os.h>
#include "telemetry_conf.h"

/**
 * @brief Ring buffer description handed to the telemetry task.
 *
 * The producer owns `buffer` and `write_pointer`; telemetry reads the samples between
 * `*read_pointer` and `*write_pointer` and then advances `*read_pointer`. The mutex is
 * held while packing and while the producer writes.
 */
struct sensor_fb_data {
    osMutexId_t data_mutex_id; /**< Mutex protecting buffer and pointers. */
    uint32_t* read_pointer;    /**< Consumer position (advanced by telemetry). */
    uint32_t* write_pointer;   /**< Producer position (advanced by the producer). */
    uint32_t max_elem;         /**< Ring buffer capacity, in elements. */
    uint32_t elem_size;        /**< Size of one element, in bytes. */
    uint16_t align;            /**< Alignment of one element (2 or 4). */
    int id;                    /**< Sensor id: selects the packing code. */
    const void* buffer;        /**< Ring buffer start. May be NULL for custom packers (audio). */
};

/** @brief Identifier returned by `register_sensor()`, used to unregister the sensor. */
typedef int telemetry_sensor_id;

/**
 * @brief Registers a sensor with the telemetry task.
 *
 * Fails if every slot is used (see `TELEMETRY_SENSOR_LIST_SIZE`).
 *
 * @param out      Optional: receives the id to pass to `unregister_sensor()`.
 * @param priority Base priority; higher values are picked first.
 * @param age_step Value added to the age at every packet, so idle sensors slowly gain
 *                 priority. Audio uses `10.0 / 0.5`, the other sensors `5.0 / 0.1`.
 * @param fb_data  Ring buffer description.
 * @return `HAL_OK` on success, `HAL_ERROR` if no slot is free.
 */
int register_sensor(telemetry_sensor_id* out, float priority, float age_step, struct sensor_fb_data fb_data);

/**
 * @brief Frees the slot of a registered sensor.
 * @param id Value returned by `register_sensor()`.
 */
void unregister_sensor(telemetry_sensor_id id);

/**
 * @brief Starts the telemetry task that packages sensor data in the background.
 * @param argument Unused, may be `NULL`.
 */
void telemetry_start_task(void* argument);

#endif

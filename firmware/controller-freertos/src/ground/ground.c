/**
 * This file has been adapted from GCtronic's implementation.
 */

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_conf.h"

#include <main.h>
#include "ground.h"
#include <string.h>
#include <stdbool.h>
#include <cmsis_os.h>

#include <flatcc/flatcc.h>
#include "sensors_builder.h"

#include "i2c/i2c.h"
#include "telemetry/telemetry.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Sensors, x)

#define GROUND_ADDR 0x60
#define MAX_GND_SAMPLES 10
#define GROUND_SAMPLE_PERIOD_MS 40

static osThreadId_t task_handle = NULL;
static const osThreadAttr_t task_attributes = {
    .name = "ground task",
    .stack_size = 1024,
    .priority = (osPriority_t)osPriorityNormal,
};

static osMutexId_t data_mutex = NULL;
static ns(GroundData_t) buffer[MAX_GND_SAMPLES] = {0};
static uint32_t write_pointer = 0;
static uint32_t read_pointer = 0;

static volatile bool ground_running = false;
static bool ground_sensor_registered = false;
static telemetry_sensor_id ground_sensor_id = 0;

static void ground_task(void* argument) {
    uint8_t temp[21];

    while (1) {
        if (i2c_read_reg(GROUND_ADDR, 0, temp, sizeof(temp)) != HAL_OK) {
            osDelay(pdMS_TO_TICKS(GROUND_SAMPLE_PERIOD_MS));
            continue;
        }

        osMutexAcquire(data_mutex, osWaitForever);
        ns(GroundData_t)* p = &buffer[write_pointer % MAX_GND_SAMPLES];

        // Layout: 3x ground delta (0..5), 3x ground ambient (6..11), software
        // revision (12), 2x cliff delta (13..16), 2x cliff ambient (17..20).
        // Ground
        p->delta.g0 = (uint16_t)(temp[1] & 0xff) + ((uint16_t)temp[0] << 8);
        p->delta.g1 = (uint16_t)(temp[3] & 0xff) + ((uint16_t)temp[2] << 8);
        p->delta.g2 = (uint16_t)(temp[5] & 0xff) + ((uint16_t)temp[4] << 8);
        p->ambient.g0 = (uint16_t)(temp[7] & 0xff) + ((uint16_t)temp[6] << 8);
        p->ambient.g1 = (uint16_t)(temp[9] & 0xff) + ((uint16_t)temp[8] << 8);
        p->ambient.g2 = (uint16_t)(temp[11] & 0xff) + ((uint16_t)temp[10] << 8);
        // Cliff
        p->delta.cliff0 = (uint16_t)(temp[14] & 0xff) + ((uint16_t)temp[13] << 8);
        p->delta.cliff1 = (uint16_t)(temp[16] & 0xff) + ((uint16_t)temp[15] << 8);
        p->ambient.cliff0 = (uint16_t)(temp[18] & 0xff) + ((uint16_t)temp[17] << 8);
        p->ambient.cliff1 = (uint16_t)(temp[20] & 0xff) + ((uint16_t)temp[19] << 8);

        p->timestamp_offset = (uint16_t)pdTICKS_TO_MS(HAL_GetTick());
        osMutexRelease(data_mutex);

        // Producers must wrap identically to generic_pack()'s read pointer.
        write_pointer = (write_pointer + 1) % MAX_GND_SAMPLES;

        osDelay(pdMS_TO_TICKS(GROUND_SAMPLE_PERIOD_MS));
    }
}

int ground_start(void* argument) {
    if (ground_running) return HAL_OK;  // idempotent

    // Create a mutex so we can't read/modify the data while it is being updated
    if (data_mutex == NULL) {
        static const osMutexAttr_t mutex_attributes = {"GROUND_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL,
                                                       0};
        data_mutex = osMutexNew(&mutex_attributes);
        if (data_mutex == NULL) return HAL_ERROR;
    }

    // Probe the sensor before starting the task so a missing device fails cleanly.
    uint8_t probe[21];
    if (i2c_read_reg(GROUND_ADDR, 0, probe, sizeof(probe)) != HAL_OK) return HAL_ERROR;

    memset(buffer, 0, sizeof(buffer));
    read_pointer = 0;
    write_pointer = 0;

    ground_running = true;
    task_handle = osThreadNew(ground_task, argument, &task_attributes);
    if (task_handle == NULL) {
        ground_running = false;
        return HAL_ERROR;
    }

    int err = register_sensor(&ground_sensor_id, 5.0, 0.1,
                              (struct sensor_fb_data){
                                  .align = 2,
                                  .elem_size = sizeof(ns(GroundData_t)),
                                  .buffer = &buffer,
                                  .max_elem = MAX_GND_SAMPLES,
                                  .read_pointer = &read_pointer,
                                  .write_pointer = &write_pointer,
                                  .data_mutex_id = data_mutex,
                                  .id = 2,
                              });
    if (err != HAL_OK) {
        ground_running = false;
        // Make sure the task is not holding the data mutex when it is deleted.
        if (data_mutex != NULL) osMutexAcquire(data_mutex, osWaitForever);
        vTaskDelete(task_handle);
        task_handle = NULL;
        if (data_mutex != NULL) osMutexRelease(data_mutex);
        return HAL_ERROR;
    }
    ground_sensor_registered = true;

    return HAL_OK;
}

void ground_stop(void) {
    ground_running = false;

    if (task_handle != NULL) {
        // Make sure the task is not holding the data mutex when it is deleted,
        // otherwise the mutex would stay locked forever.
        if (data_mutex != NULL) osMutexAcquire(data_mutex, osWaitForever);
        vTaskDelete(task_handle);
        task_handle = NULL;
        if (data_mutex != NULL) osMutexRelease(data_mutex);
    }

    if (ground_sensor_registered) {
        unregister_sensor(ground_sensor_id);
        ground_sensor_registered = false;
    }

    read_pointer = 0;
    write_pointer = 0;
    memset(buffer, 0, sizeof(buffer));
}

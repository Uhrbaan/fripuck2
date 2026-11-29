#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_conf.h"

#include <main.h>
#include "imu.h"
#include "mpu9250.h"
#include <string.h>
#include <stdbool.h>
#include <cmsis_os.h>

#include <flatcc/flatcc.h>
#include "sensors_builder.h"

#include "telemetry/telemetry.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Sensors, x)

#define MAX_IMU_SAMPLES 30
#define IMU_SAMPLE_PERIOD_MS 40

static osMutexId_t imu_data_mutex = NULL;
static ns(ImuData_t) imu_buffer[MAX_IMU_SAMPLES] = {0};
static uint32_t write_pointer = 0;
static uint32_t read_pointer = 0;

static volatile bool imu_running = false;
static bool imu_sensor_registered = false;
static telemetry_sensor_id imu_sensor_id = 0;

static osThreadId_t imu_task_handle = NULL;
static const osThreadAttr_t imu_task_attributes = {
    .name = "imu_task",
    .stack_size = 1024,
    .priority = (osPriority_t)osPriorityNormal,
};

static void imu_task(void* argument) {
    int16_t gyro_raw[3] = {0};
    int16_t acc_raw[3] = {0};
    int16_t gyro_offset[3] = {0};
    int16_t acc_offset[3] = {0};
    int16_t roll = 0;
    int16_t pitch = 0;
    uint8_t status = 0;
    float gyro[3];
    float acc[3];
    float magnet[3];
    float temperature = 0.0f;

    while (1) {
        // Read outside the data mutex: an I2C transaction must not block the
        // telemetry task while it is trying to package the buffer.
        if (mpu9250_read(gyro, acc, &temperature, magnet, gyro_raw, acc_raw, gyro_offset, acc_offset, &status, &roll,
                         &pitch) == HAL_OK) {
            ns(ImuData_t) sample;
            memset(&sample, 0, sizeof(sample));
            sample.accelerometer.x = acc[0];
            sample.accelerometer.y = acc[1];
            sample.accelerometer.z = acc[2];
            sample.gyroscope.x = gyro[0];
            sample.gyroscope.y = gyro[1];
            sample.gyroscope.z = gyro[2];
            sample.magnetometer.x = magnet[0];
            sample.magnetometer.y = magnet[1];
            sample.magnetometer.z = magnet[2];
            sample.temperature = temperature;
            sample.timestamp_offset = (uint16_t)pdTICKS_TO_MS(HAL_GetTick());

            osMutexAcquire(imu_data_mutex, osWaitForever);
            imu_buffer[write_pointer % MAX_IMU_SAMPLES] = sample;
            osMutexRelease(imu_data_mutex);

            // Producers must wrap identically to generic_pack()'s read pointer.
            write_pointer = (write_pointer + 1) % MAX_IMU_SAMPLES;
        }

        osDelay(pdMS_TO_TICKS(IMU_SAMPLE_PERIOD_MS));  // FIXME: lower it
    }
}

/** Starts polling the IMU unit
 * You need to start the i2c bus before starting the IMU.
 */
int imu_start(void) {
    if (imu_running) return HAL_OK;  // idempotent

    // Create a mutex so we can't read/modify the data while it is being updated
    if (imu_data_mutex == NULL) {
        static const osMutexAttr_t mutex_attributes = {"imu_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL, 0};
        imu_data_mutex = osMutexNew(&mutex_attributes);
        if (imu_data_mutex == NULL) return HAL_ERROR;
    }

    // Check if reachable and configure
    if (!mpu9250_ping()) return HAL_ERROR;
    if (mpu9250_setup(MPU9250_ACC_FULL_RANGE_2G | MPU9250_GYRO_FULL_RANGE_250DPS | MPU9250_SAMPLE_RATE_DIV(100)) !=
        HAL_OK) {
        return HAL_ERROR;
    }

    memset(imu_buffer, 0, sizeof(imu_buffer));
    read_pointer = 0;
    write_pointer = 0;

    imu_running = true;
    imu_task_handle = osThreadNew(imu_task, NULL, &imu_task_attributes);
    if (imu_task_handle == NULL) {
        imu_running = false;
        return HAL_ERROR;
    }

    int err = register_sensor(&imu_sensor_id, 6.0, 0.2,
                              (struct sensor_fb_data){
                                  .align = 4,
                                  .elem_size = sizeof(ns(ImuData_t)),
                                  .buffer = &imu_buffer,
                                  .max_elem = MAX_IMU_SAMPLES,
                                  .read_pointer = &read_pointer,
                                  .write_pointer = &write_pointer,
                                  .data_mutex_id = imu_data_mutex,
                                  .id = 6,
                              });
    if (err != HAL_OK) {
        imu_running = false;
        // Make sure the task is not holding the data mutex when it is deleted.
        if (imu_data_mutex != NULL) osMutexAcquire(imu_data_mutex, osWaitForever);
        vTaskDelete(imu_task_handle);
        imu_task_handle = NULL;
        if (imu_data_mutex != NULL) osMutexRelease(imu_data_mutex);
        return HAL_ERROR;
    }
    imu_sensor_registered = true;

    return HAL_OK;
}

void imu_stop(void) {
    imu_running = false;

    if (imu_task_handle != NULL) {
        // Make sure the task is not holding the data mutex when it is deleted,
        // otherwise the mutex would stay locked forever.
        if (imu_data_mutex != NULL) osMutexAcquire(imu_data_mutex, osWaitForever);
        vTaskDelete(imu_task_handle);
        imu_task_handle = NULL;
        if (imu_data_mutex != NULL) osMutexRelease(imu_data_mutex);
    }

    if (imu_sensor_registered) {
        unregister_sensor(imu_sensor_id);
        imu_sensor_registered = false;
    }

    read_pointer = 0;
    write_pointer = 0;
    memset(imu_buffer, 0, sizeof(imu_buffer));
}

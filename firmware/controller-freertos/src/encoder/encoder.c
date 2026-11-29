#include "encoder.h"

#include <string.h>
#include <stdbool.h>

#include "cmsis_os.h"

#include <flatcc/flatcc.h>
#include "sensors_builder.h"

#include "motors/motors.h"
#include "telemetry/telemetry.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Sensors, x)

/* The e-puck2 has no wheel position feedback: ENC_L_INT/ENC_R_INT are "give me the
 * next step" requests from the motor driver, not an encoder signal. The only truth
 * we have is how many steps we commanded the steppers to take, so this module
 * counts the microsteps the motor driver applies (see motor_step_callback).
 *
 * Two counters per wheel are kept, each one a running total that never decreases:
 *  - forward  - steps commanded forward
 *  - backward - steps commanded backward
 * Their difference is the signed position; their sum is the total distance
 * travelled whatever the direction. */
#define MAX_ENCODER_SAMPLES 10
#define ENCODER_SAMPLE_PERIOD_MS 40

static osMutexId_t encoder_data_mutex = NULL;
static ns(EncoderData_t) encoder_buffer[MAX_ENCODER_SAMPLES] = {0};
static uint32_t write_pointer = 0;
static uint32_t read_pointer = 0;

/* Written from the TIM3/TIM4 update interrupt, read from the sampling task. */
static volatile uint32_t left_forward_steps = 0;
static volatile uint32_t left_backward_steps = 0;
static volatile uint32_t right_forward_steps = 0;
static volatile uint32_t right_backward_steps = 0;

static volatile bool encoder_running = false;
static bool encoder_sensor_registered = false;
static telemetry_sensor_id encoder_sensor_id = 0;

static osThreadId_t encoder_task_handle = NULL;
static const osThreadAttr_t encoder_task_attributes = {
    .name = "encoder_task",
    .stack_size = 512,
    .priority = (osPriority_t)osPriorityNormal,
};

/** @brief ISR callback for every microstep applied by the motor drivers. */
static void encoder_step_callback(enum motor_name motor, int8_t direction) {
    if (!encoder_running) return;

    if (direction > 0) {
        if (motor == MOTOR_LEFT) {
            left_forward_steps++;
        } else {
            right_forward_steps++;
        }
    } else {
        if (motor == MOTOR_LEFT) {
            left_backward_steps++;
        } else {
            right_backward_steps++;
        }
    }
}

static void encoder_task(void* argument) {
    while (1) {
        // A single 32-bit volatile load each, so the four values are consistent
        // with each other up to one microstep.
        uint32_t lf = left_forward_steps;
        uint32_t lb = left_backward_steps;
        uint32_t rf = right_forward_steps;
        uint32_t rb = right_backward_steps;

        osMutexAcquire(encoder_data_mutex, osWaitForever);
        ns(EncoderData_t)* p = &encoder_buffer[write_pointer];
        // One step is two microsteps.
        p->left_forward = lf / 2;
        p->left_backward = lb / 2;
        p->right_forward = rf / 2;
        p->right_backward = rb / 2;
        p->timestamp_offset = (uint16_t)pdTICKS_TO_MS(HAL_GetTick());
        p->flags = 0;
        osMutexRelease(encoder_data_mutex);

        // Producers must wrap identically to generic_pack()'s read pointer.
        write_pointer = (write_pointer + 1) % MAX_ENCODER_SAMPLES;

        osDelay(pdMS_TO_TICKS(ENCODER_SAMPLE_PERIOD_MS));
    }
}

int encoder_start(void) {
    if (encoder_running) return HAL_OK;  // idempotent

    // Create a mutex so we can't read/modify the data while it is being updated
    if (encoder_data_mutex == NULL) {
        static const osMutexAttr_t mutex_attributes = {"encoder_data_mutex", osMutexRecursive | osMutexPrioInherit,
                                                       NULL, 0};
        encoder_data_mutex = osMutexNew(&mutex_attributes);
        if (encoder_data_mutex == NULL) return HAL_ERROR;
    }

    // Counters are running totals for the lifetime of the module: they are only
    // reset on the first start, never on a stop/start cycle.
    read_pointer = 0;
    write_pointer = 0;
    memset(encoder_buffer, 0, sizeof(encoder_buffer));

    // Set up the state before arming the ISR callback: it must not see
    // encoder_running before the mutex and buffer are ready.
    encoder_task_handle = osThreadNew(encoder_task, NULL, &encoder_task_attributes);
    if (encoder_task_handle == NULL) return HAL_ERROR;

    int err = register_sensor(&encoder_sensor_id, 5.0, 0.1,
                              (struct sensor_fb_data){
                                  .align = 4,
                                  .elem_size = sizeof(ns(EncoderData_t)),
                                  .buffer = &encoder_buffer,
                                  .max_elem = MAX_ENCODER_SAMPLES,
                                  .read_pointer = &read_pointer,
                                  .write_pointer = &write_pointer,
                                  .data_mutex_id = encoder_data_mutex,
                                  .id = 5,
                              });
    if (err != HAL_OK) {
        vTaskDelete(encoder_task_handle);
        encoder_task_handle = NULL;
        return HAL_ERROR;
    }
    encoder_sensor_registered = true;

    motor_register_step_callback(encoder_step_callback);
    encoder_running = true;

    return HAL_OK;
}

void encoder_stop(void) {
    encoder_running = false;
    motor_register_step_callback(NULL);

    if (encoder_task_handle != NULL) {
        // Make sure the task is not holding the data mutex when it is deleted,
        // otherwise the mutex would stay locked forever.
        if (encoder_data_mutex != NULL) osMutexAcquire(encoder_data_mutex, osWaitForever);
        vTaskDelete(encoder_task_handle);
        encoder_task_handle = NULL;
        if (encoder_data_mutex != NULL) osMutexRelease(encoder_data_mutex);
    }

    if (encoder_sensor_registered) {
        unregister_sensor(encoder_sensor_id);
        encoder_sensor_registered = false;
    }

    read_pointer = 0;
    write_pointer = 0;
    memset(encoder_buffer, 0, sizeof(encoder_buffer));
}

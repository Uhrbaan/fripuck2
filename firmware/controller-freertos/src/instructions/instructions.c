#include "instructions.h"
#include "opcodes.h"
#include <stdio.h>
#include <string.h>
#include <FreeRTOS.h>
#include <queue.h>
#include <cmsis_os.h>

#include "motors/motors.h"
#include "speakers/mml_player.h"
#include "leds/leds.h"
#include "main.h"
#include "core/adc.h"
#include "core/tim.h"
#include "prox/prox.h"
#include "tof/tof.h"
#include "imu/imu.h"
#include "ground/ground.h"
#include "encoder/encoder.h"

/* One lifecycle entry per hardware module driven by the enable mask. A module is
 * started when its mask bit appears and stopped when it disappears; bits whose
 * module does not exist yet keep a NULL entry and are accepted-and-ignored. */
struct module_lifecycle {
    const char* name;
    uint32_t mask;
    int (*start)(void);
    void (*stop)(void);
};

static int start_proximity(void) { return proximity_start(&htim2, &hadc1); }
static int start_ground(void) { return ground_start(NULL); }
static int start_tof(void) { return tof_start(NULL); }

static const struct module_lifecycle module_table[] = {
    {"proximity", MASK_PROXIMITY, start_proximity, proximity_stop},
    {"imu", MASK_IMU, imu_start, imu_stop},
    {"ground", MASK_GROUND, start_ground, ground_stop},
    {"encoders", MASK_ENCODERS, encoder_start, encoder_stop},
    {"tof", MASK_TOF, start_tof, tof_stop},
    // No driver yet: the bits are accepted and ignored on purpose.
    {"mode_selector", MASK_MODE_SELECTOR, NULL, NULL},
    {"ir_receiver", MASK_IR_RECEIVER, NULL, NULL},
    {"battery", MASK_BATTERY, NULL, NULL},
    {"camera", MASK_CAMERA, NULL, NULL},
    {"motors", MASK_MOTORS, NULL, NULL},
};
#define MODULE_TABLE_SIZE (sizeof(module_table) / sizeof(module_table[0]))

QueueHandle_t instruction_queue_handle = NULL;
osThreadId_t instruction_handler_task = NULL;
const osThreadAttr_t instruction_task_attributes = {
    .name = "instruction-handler-task", .priority = (osPriority_t)osPriorityNormal, .stack_size = 512 * 2};

/* The mask the robot should be in: the last enable command received. It starts
 * at 0, matching the boot state (nothing is started by main.c). */
static uint32_t desired_mask = 0;

/* Modules that should be running but whose start failed. They are retried on
 * every later command instead of being torn down and recreated. */
static uint32_t failed_mask = 0;

static void set_leds_from_mask(uint32_t mask) {
    set_led(LED_1, (mask & MASK_LED_1) != 0);
    set_led(LED_3, (mask & MASK_LED_3) != 0);
    set_led(LED_5, (mask & MASK_LED_5) != 0);
    set_led(LED_7, (mask & MASK_LED_7) != 0);
    set_led(LED_BODY, (mask & MASK_BODY_LED) != 0);
    set_led(LED_FRONT, (mask & MASK_FRONT_LED) != 0);
}

/**
 * Applies a new absolute enable mask.
 *
 * Only the bits that actually changed are acted upon, so sending the same full
 * mask twice (as the Lua API does when any single module changes) no longer
 * stops and restarts every module. A module whose start failed stays "wanted"
 * and is retried, without being stopped first.
 */
void enable_instruction(uint32_t new_mask) {
    const uint32_t previous_mask = desired_mask;
    const uint32_t changed = previous_mask ^ new_mask;
    desired_mask = new_mask;

    // LEDs are owned by the radio, but mirroring the bits here keeps the two
    // chips consistent if the LED driver ever moves to the controller.
    set_leds_from_mask(new_mask);

    for (size_t i = 0; i < MODULE_TABLE_SIZE; i++) {
        const struct module_lifecycle* m = &module_table[i];
        if (m->start == NULL || m->stop == NULL) continue;

        const bool wanted = (new_mask & m->mask) != 0;
        const bool was_wanted = (previous_mask & m->mask) != 0;
        const bool bit_changed = (changed & m->mask) != 0;
        const bool retry = wanted && (failed_mask & m->mask) != 0;

        if (wanted && (bit_changed || retry)) {
            // (Re)start only when the module became wanted, or when it failed and
            // is wanted again. A redundant start is harmless (start is idempotent).
            if (m->start() != HAL_OK) {
                failed_mask |= m->mask;
            } else {
                failed_mask &= ~m->mask;
            }
        } else if (!wanted && (bit_changed || was_wanted)) {
            m->stop();
            failed_mask &= ~m->mask;
        }
    }
}

void handle_instruction(unified_instruction_payload_t* payload) {
    switch (payload->opcode)  // switch on the opcode
    {
        case (ENABLE_ENABLE_OPCODE): {
            // The mask is absolute: it is the complete set of modules that must be
            // running after this instruction.
            enable_instruction(payload->mask);
            break;
        }

        case (MOVEMENT_OPCODE): {
            start_trajectory(payload->move_trajectory.distance, payload->move_trajectory.speed,
                             payload->move_trajectory.radius, payload->move_trajectory.accel,
                             payload->move_trajectory.decel, payload->move_trajectory.notify,
                             payload->move_trajectory.synchronous);
            break;
        }

        case (SOUND_OPCODE): {
            payload->sound.mml[MML_MAX_STR_LEN - 1] = '\0';
            mml_play(payload->sound.mml, (mml_play_mode_t)payload->sound.mode);
            break;
        }

        default:
            break;
    }
}

void instruction_handler(void* arguments) {
    static unified_instruction_payload_t payload = {0};
    for (;;) {
        if (xQueueReceive(instruction_queue_handle, &payload, portMAX_DELAY)) {
            handle_instruction(&payload);
        }
    }
}

int start_instruction_handler(size_t queue_length) {
    instruction_queue_handle = xQueueCreate(queue_length, sizeof(unified_instruction_payload_t));
    if (instruction_queue_handle == NULL) {
        return 1;
    }

    instruction_handler_task = osThreadNew(instruction_handler, NULL, &instruction_task_attributes);
    if (instruction_handler_task == NULL) {
        return 1;
    }

    return 0;
}

void prepare_and_send_instruction(uint8_t* data, uint16_t length) {
    if (length < 1) return;

    unified_instruction_payload_t payload = {0};
    size_t min_size = (sizeof(payload) > length ? length : sizeof(payload));
    memcpy(&payload, data, min_size);

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t err = xQueueSendFromISR(instruction_queue_handle, &payload, &xHigherPriorityTaskWoken);

    if (err != pdTRUE) {
        // QUEUE FULL! The handler task is too slow.
        // You might need to increase your queue length from 10 to 30.
        __BKPT(0);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

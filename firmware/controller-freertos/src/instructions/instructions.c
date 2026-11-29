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
#include "microphones/microphones.h"
#include "camera/camera.h"

/* One lifecycle entry per hardware module driven by the enable mask. A module is
 * started when its mask bit appears and stopped when it disappears; bits whose
 * module does not exist yet keep a NULL entry and are accepted-and-ignored.
 *
 * Nothing is started at boot: the first EnableCommand received defines the
 * initial state, so a script only pays for the modules it asks for.
 */
struct module_lifecycle {
    const char* name;
    uint32_t mask;
    int (*start)(uint32_t mask);
    void (*stop)(uint32_t mask);
};

static int start_proximity(uint32_t mask) {
    (void)mask;
    return proximity_start(&htim2, &hadc1);
}
static int start_imu(uint32_t mask) {
    (void)mask;
    return imu_start();
}
static int start_ground(uint32_t mask) {
    (void)mask;
    return ground_start(NULL);
}
static int start_encoders(uint32_t mask) {
    (void)mask;
    return encoder_start();
}
static int start_tof(uint32_t mask) {
    (void)mask;
    return tof_start(NULL);
}
static void stop_proximity(uint32_t mask) {
    (void)mask;
    proximity_stop();
}
static void stop_imu(uint32_t mask) {
    (void)mask;
    imu_stop();
}
static void stop_ground(uint32_t mask) {
    (void)mask;
    ground_stop();
}
static void stop_encoders(uint32_t mask) {
    (void)mask;
    encoder_stop();
}
static void stop_tof(uint32_t mask) {
    (void)mask;
    tof_stop();
}
static int start_motors(uint32_t mask) {
    (void)mask;
    return motors_start();
}
static void stop_motors(uint32_t mask) {
    (void)mask;
    motors_stop();
}
static int start_camera(uint32_t mask) {
    (void)mask;
    return camera_start();
}
static void stop_camera(uint32_t mask) {
    (void)mask;
    camera_stop();
}

/* Modules that should be running but whose start failed. They are retried on
 * every later command instead of being torn down and recreated. */
static uint32_t failed_mask = 0;

static uint32_t active_mics = 0;

/** @brief Applies the microphone bits of an enable mask.
 *
 * The four channels have one mask bit each but share the I2S/SPI capture
 * pipeline. Each channel has its own ring buffer and telemetry id
 * (SENSOR_ID_AUDIO + channel index), registered while the channel is wanted.
 */
static void apply_microphones(const uint32_t mask) {
    const uint32_t mic_bits = MASK_MIC_RIGHT | MASK_MIC_LEFT | MASK_MIC_FRONT | MASK_MIC_BACK;
    static const enum mic_channel channels[] = {MIC_CHANNEL_RIGHT, MIC_CHANNEL_LEFT, MIC_CHANNEL_FRONT,
                                                MIC_CHANNEL_BACK};
    static const uint32_t channel_masks[] = {MASK_MIC_RIGHT, MASK_MIC_LEFT, MASK_MIC_FRONT, MASK_MIC_BACK};

    const uint32_t wanted = mask & mic_bits;
    const uint32_t previous = active_mics;

    if (wanted == previous) return;

    if (previous == 0) {
        // First channel: bring the shared I2S/SPI capture pipeline up.
        if (microphones_start() != HAL_OK) {
            failed_mask |= mic_bits;
            return;
        }
    }

    for (size_t i = 0; i < sizeof(channels) / sizeof(channels[0]); i++) {
        if ((wanted & channel_masks[i]) == (previous & channel_masks[i])) continue;

        if (wanted & channel_masks[i]) {
            // Each channel owns a ring buffer; telemetry packs them all at once.
            if (!microphones_open_channel(channels[i])) {
                failed_mask |= channel_masks[i];
                continue;
            }
            if (microphones_start_audio_stream() != HAL_OK) {
                microphones_close_channel(channels[i]);
                failed_mask |= channel_masks[i];
                continue;
            }
            mic_channel_enable(channels[i]);
            failed_mask &= ~channel_masks[i];
        } else {
            mic_channel_disable(channels[i]);
            microphones_close_channel(channels[i]);
            failed_mask &= ~channel_masks[i];
        }
    }

    active_mics = wanted & ~failed_mask;
    if (active_mics == 0) {
        microphones_stop();
        microphones_stop_audio_stream();
    }
}

static const struct module_lifecycle module_table[] = {
    {"proximity", MASK_PROXIMITY, start_proximity, stop_proximity},
    {"imu", MASK_IMU, start_imu, stop_imu},
    {"ground", MASK_GROUND, start_ground, stop_ground},
    {"encoders", MASK_ENCODERS, start_encoders, stop_encoders},
    {"tof", MASK_TOF, start_tof, stop_tof},
    {"camera", MASK_CAMERA, start_camera, stop_camera},
    {"motors", MASK_MOTORS, start_motors, stop_motors},
    // No driver yet: the bits are accepted and ignored on purpose. Keeping the
    // entries makes this table the single list of known modules.
    {"mode_selector", MASK_MODE_SELECTOR, NULL, NULL},
    {"ir_receiver", MASK_IR_RECEIVER, NULL, NULL},
    {"battery", MASK_BATTERY, NULL, NULL},
};
#define MODULE_TABLE_SIZE (sizeof(module_table) / sizeof(module_table[0]))

QueueHandle_t instruction_queue_handle = NULL;
osThreadId_t instruction_handler_task = NULL;
const osThreadAttr_t instruction_task_attributes = {
    .name = "instruction-handler-task", .priority = (osPriority_t)osPriorityNormal, .stack_size = 512 * 2};

/* The mask the robot should be in: the last enable command received. It starts
 * at 0, matching the boot state (nothing is started by main.c). */
static uint32_t desired_mask = 0;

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

    // The four microphones share one pipeline but have one mask bit each.
    apply_microphones(new_mask);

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
            // Microphone channels share a pipeline, so they all get the new mask.
            if (m->start(new_mask) != HAL_OK) {
                failed_mask |= m->mask;
            } else {
                failed_mask &= ~m->mask;
            }
        } else if (!wanted && (bit_changed || was_wanted)) {
            m->stop(new_mask);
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

#ifndef SRC_COMMANDS_H
#define SRC_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>

#include <flatcc/flatcc_builder.h>
#include <freertos/FreeRTOS.h>

struct enable_modules_params {
    bool enable_mode_selector;
    bool enable_ir_receiver;
    bool enable_battery;
    bool enable_proximity;
    bool enable_ring_led_1;
    bool enable_ring_led_3;
    bool enable_ring_led_5;
    bool enable_ring_led_7;
    bool enable_body_led;
    bool enable_front_led;
    bool enable_tof;
    bool enable_imu;
    bool enable_camera;
    bool enable_motors;
    bool enable_ground;
};

void command_receive(const uint8_t* data, uint32_t length);
void command_enable_modules(struct enable_modules_params p);
void update_system_state(uint32_t enable_mask, uint32_t disable_mask);
void init_commands(QueueHandle_t instruction_queue);
void command_wheel_speed(float left, float right);
void command_move_trajectory(float speed, float distance, float radius, float accel, float decel, bool notify,
                             bool synchronous);
void command_play_sound(const char* mml, uint8_t mode);

/**
 * @brief Turns a builder holding one finished CommandBatch into a TCP packet.
 *
 * Ends the root table, finalizes the buffer and copies it into a transmit queue
 * item, so the caller never touches the TCP framing or the builder output buffer.
 * On success the caller must call `flatcc_builder_reset()` once it is done with
 * the builder. Nothing is queued when the TCP link is not initialised.
 *
 * @param builder    Builder on which `CommandBatch_start_as_root()` was called and
 *                   exactly one Command was pushed.
 * @param what       Short name used in log messages, e.g. "notification".
 * @return `true` when the packet was queued for transmission.
 */
bool tcp_send_command_batch(flatcc_builder_t* builder, const char* what);

#endif
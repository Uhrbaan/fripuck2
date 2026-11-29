/**
 * @file instructions.h
 * @brief Decodes the commands coming from the radio chip and applies them.
 *
 * The radio sends COBS-framed structs from `opcodes.h` (`ENABLE_ENABLE_OPCODE`,
 * `MOVEMENT_OPCODE`, `SOUND_OPCODE`). They are received in interrupt context by
 * `uart.c` and handed to `prepare_and_send_instruction()`, which only queues them;
 * a task (`instruction_handler`) then applies them one at a time.
 *
 * ## Enable mask
 *
 * The mask is **absolute**: it lists every module that must be running after the
 * instruction. `enable_instruction()` keeps the last mask received, diffs it, and only
 * starts/stops the modules whose bit changed. Modules whose start failed are retried
 * on later instructions. The module table in `instructions.c` is the single list of
 * known modules; bits without a driver yet (`mode_selector`, `ir_receiver`,
 * `battery`) are accepted and ignored.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Queues one instruction received from the radio chip.
 *
 * Intended to be called from the UART receive interrupt: it only copies the payload
 * into a queue and yields, never blocks.
 *
 * @param data   Decoded payload (an `opcodes.h` struct).
 * @param length Payload length; a payload shorter than the expected struct leaves the
 *               remaining fields at zero.
 * @warning A full queue trips a breakpoint: the handler task is too slow.
 */
void prepare_and_send_instruction(uint8_t* data, uint16_t length);

/**
 * @brief Creates the queue and starts the task that applies the instructions.
 *
 * Must run before the UART reception is armed, otherwise the first frames are
 * dropped (there is no queue yet).
 *
 * @param queue_length Maximum number of pending instructions (10 is enough).
 * @return `0` on success, `1` if the queue or the task could not be created.
 */
int start_instruction_handler(size_t queue_length);

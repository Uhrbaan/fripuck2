/**
 * @file uart.h
 * @brief COBS-framed UART link to the radio chip (USART3).
 *
 * This is the command channel: the ESP32 sends instructions down, and the
 * controller sends nothing user-visible back on it yet.
 *
 * ## Framing
 *
 * Every message is a struct from `opcodes.h`, COBS-encoded and terminated by a
 * single `0x00` byte. Reception is interrupt driven (`HAL_UARTEx_ReceiveToIdle_IT`):
 * each idle line (or half buffer) triggers `HAL_UARTEx_RxEventCallback()`, which
 * splits the bytes on `0x00`, decodes one frame at a time and forwards the decoded
 * payload to the callback given to `uart_init()`.
 *
 * Because COBS encoding is larger than the payload, the DMA buffer is sized for the
 * *encoded* frame (`UART_RX_ARMED_SIZE`); sizing it for the payload silently
 * truncated every long message.
 *
 * The reception path runs in interrupt context: the callback must only copy the
 * payload into a queue, never block. `instructions.c` implements exactly that.
 */

#ifndef UART_H
#define UART_H

#include "stm32f4xx_hal.h"
#include <inttypes.h>
#include "stm32f4xx_hal_usart.h"

/**
 * @brief Callback called for each complete frame received from the radio chip.
 *
 * Runs in interrupt context with the decoded (COBS-free) payload.
 *
 * @param data   Decoded payload, valid only during the call.
 * @param length Payload length in bytes.
 */
typedef void (*uart_callback_fn)(uint8_t* data, uint16_t length);

/**
 * @brief Starts the interrupt-driven reception of the radio link.
 *
 * Does not configure the peripheral: call `MX_USART3_UART_Init()` (CubeMX) first.
 * Register the callback before sending/receiving anything that matters; a frame
 * arriving while no callback is set is decoded and dropped.
 *
 * @param huart    UART handle (the CubeMX `huart3`).
 * @param function Callback for every received frame, see `uart_callback_fn`.
 */
void uart_init(UART_HandleTypeDef* huart, uart_callback_fn function);

/**
 * @brief Sends one message to the radio chip (blocking).
 *
 * The message is COBS-encoded, terminated and transmitted in polling mode: the call
 * blocks for the transfer time (~2.4 ms for a full 255-byte payload at 115200 baud).
 *
 * @param data   Payload, usually a struct from `opcodes.h`.
 * @param length Payload length, at most `OPCODES_BUF_MAX_SIZE`.
 * @return `HAL_OK` on success, `HAL_ERROR` on a null handle, oversized payload or
 *         encode/transmit failure.
 */
int uart_send(uint8_t* data, uint16_t length);

#endif  // UART_H

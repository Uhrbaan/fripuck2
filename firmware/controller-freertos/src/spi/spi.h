/**
 * @file spi.h
 * @brief SPI1 link to the radio chip (ESP32).
 *
 * SPI1 is used in master mode to push telemetry packets to the ESP32, which forwards
 * them over UDP. Each transfer is a small header (CRC32 + payload length) followed by
 * the payload, with `SPI1_CS_ESP32` (PA15) driven low, and zero padding up to a
 * 32-bit boundary.
 *
 * The bus is shared through a mutex, so `spi_radio_send()` can be called from any task
 * (currently the telemetry task).
 *
 * @warning Most of the historical API of this header is **not implemented** in the
 * FreeRTOS firmware (see the individual warnings). The encoder/MISO callback design
 * was replaced by `motors` + `encoder`; the I2S microphone helpers were replaced by
 * `microphones`. Only `spi_bus_init()` and `spi_radio_send()` are usable.
 */

#ifndef SPI_H
#define SPI_H

#include "stm32f4xx_hal.h"
#include <inttypes.h>
#include <stm32f4xx_hal_spi.h>
#include <stm32f4xx_hal_i2s.h>

/** Callback receiving a raw SPI payload (used by the radio data path). */
typedef void (*spi_callback_fn)(uint8_t* data, uint16_t length);

/** Callback receiving an I2S audio buffer. */
typedef void (*i2s_audio_callback_fn)(int16_t* buffer, uint16_t length);

/** Which wheel an encoder value belongs to. */
enum encoder_side { ENCODER_LEFT, ENCODER_RIGHT };

/**
 * @brief Initialises the SPI bus manager: creates its mutex.
 *
 * Does not configure the peripheral: call the CubeMX `MX_SPI1_Init()` first.
 *
 * @param hspi SPI handle (the CubeMX `hspi1`).
 */
void spi_bus_init(SPI_HandleTypeDef* hspi);

/**
 * @brief Sends one packet to the radio chip (blocking).
 *
 * Takes the bus mutex, asserts CS, writes the 8-byte header (CRC32 and length),
 * the payload and the padding, then releases CS.
 *
 * @param data   Packet payload (typically a FlatBuffer, size-prefixed).
 * @param length Payload length in bytes, at most `RADIO_MAX_PACKET_SIZE`.
 * @return `0` on success, `-1` if the mutex could not be taken or a transfer failed.
 */
int spi_radio_send(uint8_t* data, uint16_t length);

/**
 * @brief Registers a callback for data received from the radio chip.
 *
 * @warning Not implemented in this firmware: the STM32 is the SPI master and never
 * brings data back over MISO.
 */
void spi_radio_register_callback(spi_callback_fn callback);

/**
 * @brief Registers a callback polled with the encoder data.
 *
 * @warning Not implemented: the encoders are driven by `motors` and `encoder`.
 */
void spi_encoder_register_callback(spi_callback_fn callback, uint16_t polling_rate_ms);

/**
 * @brief Reads the value of one encoder over SPI.
 *
 * @warning Not implemented: the odometry comes from `encoder` (commanded steps).
 */
int16_t spi_encoder_get_value(enum encoder_side side);

/**
 * @brief Initialises the I2S microphones.
 *
 * @warning Not implemented: the microphones use I2S2/SPI3 directly, see `microphones`.
 */
void i2s_microphones_init(I2S_HandleTypeDef* hi2s2, I2S_HandleTypeDef* hi2s3);

/**
 * @brief Sets the callback of a microphone pair.
 *
 * @warning Not implemented, see `microphones`.
 */
void i2s_microphones_set_callback(uint8_t mic_pair_index, i2s_audio_callback_fn callback);

/**
 * @brief Starts the I2S audio DMA streams.
 * @warning Not implemented, see `microphones`.
 */
void i2s_microphones_start(void);

/**
 * @brief Stops the I2S audio DMA streams.
 * @warning Not implemented, see `microphones`.
 */
void i2s_microphones_stop(void);

#endif  // SPI_H

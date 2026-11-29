/**
 * @file microphones.h
 * @brief Microphone acquisition, IMA ADPCM compression, and telemetry ring-buffer interface.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "flatcc/flatcc.h"
#include "sensors_builder.h"
#include "compression.h"

/**
 * @brief Microphone channel indices.
 */
#define MIC_RIGHT 0
#define MIC_LEFT 1
#define MIC_BACK 2
#define MIC_FRONT 3

/** @brief Microphone channels, one enable mask bit each (see MASK_MIC_* in opcodes.h). */
enum mic_channel {
    MIC_CHANNEL_RIGHT = 0,
    MIC_CHANNEL_LEFT,
    MIC_CHANNEL_FRONT,
    MIC_CHANNEL_BACK,
    MIC_CHANNEL_COUNT,
};

/** @brief Mask of the channels currently enabled (bit i == enum mic_channel i). 0 = pipeline idle. */
uint32_t mic_channels_running(void);

/** @brief Enables one channel. The pipeline must already be running. Returns false on bad channel. */
bool mic_channel_enable(enum mic_channel channel);

/** @brief Disables one channel; its frames stop being queued for telemetry. */
void mic_channel_disable(enum mic_channel channel);

/** @brief Registers one channel with telemetry under its own sensor id (its own ring buffer).
 * Called when the channel is enabled; returns false on failure. */
bool microphones_register_channel(enum mic_channel channel, int telemetry_id);

/** @brief Unregisters one channel from telemetry and clears its ring buffer. */
void microphones_unregister_channel(enum mic_channel channel);

/** @brief Frames dropped (ring full) per channel since boot; a debug aid. */
extern volatile uint32_t audio_frames_dropped[MIC_CHANNEL_COUNT];

/** @brief Number of 16-bit PCM samples per 10 ms frame (16 kHz sample rate). */
#define AUDIO_FRAME_SAMPLES 160U

/** @brief Size in bytes of one IMA ADPCM compressed frame (4-byte header + 80 payload bytes). */
#define ADPCM_FRAME_BYTES ADPCM_ENCODED_SIZE(AUDIO_FRAME_SAMPLES)

/** @brief Number of usable frames stored in the telemetry ring buffer (80 ms capacity). */
#define AUDIO_USABLE_FRAMES 20U

/** @brief Total ring buffer slots (+1 sentinel slot for lock-free full/empty distinction). */
#define AUDIO_BUFFER_FRAMES (AUDIO_USABLE_FRAMES + 1U)

/** @brief Duration of a single audio frame in milliseconds. */
#define AUDIO_FRAME_PERIOD_MS 10U

/** @brief Telemetry sensor id of the first audio channel; the others follow (right, left, front, back). */
#define SENSOR_ID_AUDIO (7)
#define SENSOR_ID_AUDIO_COUNT (4)

/**
 * @brief Ring-buffer element holding one IMA ADPCM compressed audio frame and its telemetry metadata.
 */
typedef struct {
    uint8_t data[ADPCM_FRAME_BYTES];
    uint32_t capture_ms;
    FripuckProtocol_Sensors_AudioMetadata_t metadata;
} AudioFrame_t;

/**
 * @brief Callback signature invoked every 10 ms when a new 160-sample PCM frame is ready.
 * @param raw_bytes   Pointer to raw byte view of the PCM buffer (unused when compressing directly from pcm_samples).
 * @param pcm_samples Pointer to 160 int16_t PCM samples for the active channel.
 */
typedef void (*microphones_frame_cb_t)(const uint8_t* raw_bytes, const int16_t* pcm_samples, int channel);

/**
 * @brief Initializes PDM2PCM filters, ADPCM encoder state, RTOS primitives, and telemetry registration.
 * @param hi2s2  Pointer to I2S2 peripheral handle (Right/Left mics).
 * @param hspi3  Pointer to SPI3 peripheral handle (Front/Back mics).
 * @param htim9  Pointer to TIM9 handle generating the microphone PDM clock.
 * @return HAL_OK on success, or negative error code on failure.
 */
int microphones_init(I2S_HandleTypeDef* hi2s2, SPI_HandleTypeDef* hspi3, TIM_HandleTypeDef* htim9);

/**
 * @brief Resets ADPCM state, starts the processing task, enables PDM clock PWM, and starts DMA transfers.
 * @return HAL_OK if hardware and task started successfully, or HAL/RTOS error code otherwise.
 */
int microphones_start(void);

/**
 * @brief Stops I2S/SPI DMA streams, halts PDM clock PWM, and terminates the audio processing task.
 * The telemetry registration is kept so the module can be restarted with microphones_start().
 */
void microphones_stop(void);
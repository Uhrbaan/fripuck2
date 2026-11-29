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
#include "cmsis_os.h"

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

/** @brief Telemetry sensor id of the audio stream (all channels travel together). */
#define SENSOR_ID_AUDIO (7)

/** @brief Upper bound on the audio frames a single packet can carry (telemetry flag array size). */
#define MAX_AUDIO_FRAMES_PER_PACKET (AUDIO_BUFFER_FRAMES)

/**
 * @brief Ring-buffer element holding one IMA ADPCM compressed audio frame and its telemetry metadata.
 */
typedef struct {
    uint8_t data[ADPCM_FRAME_BYTES];
    uint32_t capture_ms;
    FripuckProtocol_Sensors_AudioMetadata_t metadata;
} AudioFrame_t;

/**
 * @brief One microphone channel as seen by the telemetry packer.
 *
 * All channels travel in the same packet, so the telemetry side owns the whole
 * audio stream. For each active channel it takes the channel mutex, reads
 * `buffer[*read_pointer .. *write_pointer[`, then advances `*read_pointer`.
 * `buffer`, `read_pointer` and `write_pointer` point into the microphones module
 * and stay valid as long as the channel is registered.
 */
struct mic_pack_view {
    osMutexId_t mutex;
    const AudioFrame_t* buffer;
    uint32_t* read_pointer;
    const uint32_t* write_pointer;
    uint32_t max_elem;
    FripuckProtocol_Sensors_AudioChannel_enum_t flatbuffer_channel;
};

/** @brief Opens a channel for telemetry (mutex + cleared ring buffer). Returns false on bad channel. */
bool microphones_open_channel(enum mic_channel channel);

/** @brief Closes a channel (stops queueing its frames and clears its ring buffer). */
void microphones_close_channel(enum mic_channel channel);

/** @brief Registers the single telemetry sensor that carries every audio channel. Idempotent. */
int microphones_start_audio_stream(void);

/** @brief Unregisters the audio telemetry sensor. */
void microphones_stop_audio_stream(void);

/** @brief Number of existing microphone channels (== MIC_CHANNEL_COUNT). */
uint32_t mic_channel_count(void);

/** @brief True if the channel is enabled and has a registered ring buffer. */
bool mic_channel_active(enum mic_channel channel);

/** @brief Fills `view` for an active channel. Returns false for an inactive/invalid channel. */
bool mic_channel_view(enum mic_channel channel, struct mic_pack_view* view);

/** @brief Frames dropped (ring full) per channel since boot; a debug aid. */
extern volatile uint32_t audio_frames_dropped[MIC_CHANNEL_COUNT];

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
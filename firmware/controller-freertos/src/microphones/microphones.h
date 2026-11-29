/**
 * @file microphones.h
 * @brief Four PDM microphones, IMA ADPCM compression and per-channel audio streams.
 *
 * ## Signal chain
 *
 * ```
 * I2S2 (Right/Left mics) ─┐
 *                         ├─► Channel_Demux ─► PDM_Filter (ST lib) ─► 160-sample PCM (10 ms)
 * SPI3 (Front/Back mics) ─┘                                            │
 *                                                                      ▼
 *                                        IMA ADPCM (84 B block) per channel ─► ring buffer
 *                                                                      │
 *                                                                      ▼
 *                                                    telemetry task (pack_audio(), id 7)
 * ```
 *
 * A dedicated task (`AudioProcessingTask`, realtime priority) drains the I2S/SPI DMA
 * every millisecond, filters all four channels, and every 10 ms hands each channel's
 * 160 PCM samples to the audio callback (`OnAudioFrameReady`), which compresses them
 * and stores the block in that channel's ring buffer.
 *
 * ## Channels and lifecycle
 *
 * The four channels are independent but share the I2C/SPI capture hardware:
 *
 * | Channel | Enable mask bit | Data source | ADPCM state | Ring buffer |
 * |---|---|---|---|---|
 * | Right | `MASK_MIC_RIGHT` | I2S2 | own | own |
 * | Left | `MASK_MIC_LEFT` | I2S2 | own | own |
 * | Front | `MASK_MIC_FRONT` | SPI3 | own | own |
 * | Back | `MASK_MIC_BACK` | SPI3 | own | own |
 *
 * `microphones_start()` starts the shared capture pipeline (only called when the
 * first channel is enabled), `microphones_stop()` stops it (last channel disabled).
 * `microphones_open_channel()` / `microphones_close_channel()` manage one channel's
 * ring buffer. `microphones_start_audio_stream()` registers the single telemetry
 * sensor that carries every channel: telemetry walks the channel buffers itself
 * through the `mic_pack_view` API.
 *
 * ## Bandwidth
 *
 * One channel produces 84 B per 10 ms (8.4 KB/s). Telemetry reserves at most
 * `MAX_AUDIO_BYTES_PER_PACKET` for audio in each packet, so enabling all four
 * channels will drop frames; enable only the channels you use.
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
 * @brief Legacy channel indices (kept for the microphone callback).
 * @deprecated Use @ref mic_channel.
 */
#define MIC_RIGHT 0   /**< Right channel index (legacy). */
#define MIC_LEFT 1    /**< Left channel index (legacy). */
#define MIC_BACK 2    /**< Back channel index (legacy). */
#define MIC_FRONT 3   /**< Front channel index (legacy). */

/** Microphone channels, one enable mask bit each (see `MASK_MIC_*` in `opcodes.h`). */
enum mic_channel {
    MIC_CHANNEL_RIGHT = 0, /**< Right microphone (I2S2). */
    MIC_CHANNEL_LEFT,      /**< Left microphone (I2S2). */
    MIC_CHANNEL_FRONT,     /**< Front microphone (SPI3). */
    MIC_CHANNEL_BACK,      /**< Back microphone (SPI3). */
    MIC_CHANNEL_COUNT      /**< Number of channels, not a valid channel. */
};

/** Number of 16-bit PCM samples per 10 ms frame (16 kHz sample rate). */
#define AUDIO_FRAME_SAMPLES 160U

/** Size in bytes of one IMA ADPCM compressed frame (4-byte header + 80 payload bytes). */
#define ADPCM_FRAME_BYTES ADPCM_ENCODED_SIZE(AUDIO_FRAME_SAMPLES)

/** Number of usable frames stored in each channel ring buffer (80 ms capacity). */
#define AUDIO_USABLE_FRAMES 20U

/** Total ring buffer slots per channel (+1 slot to distinguish full from empty). */
#define AUDIO_BUFFER_FRAMES (AUDIO_USABLE_FRAMES + 1U)

/** Duration of a single audio frame in milliseconds. */
#define AUDIO_FRAME_PERIOD_MS 10U

/** Telemetry sensor id of the audio stream (all channels travel together). */
#define SENSOR_ID_AUDIO (7)

/** Upper bound on the audio frames a single packet can carry (telemetry flag array size). */
#define MAX_AUDIO_FRAMES_PER_PACKET (AUDIO_BUFFER_FRAMES)

/** Ring-buffer element: one IMA ADPCM block plus its telemetry metadata. */
typedef struct {
    uint8_t data[ADPCM_FRAME_BYTES];              /**< ADPCM block (4-byte header + payload). */
    uint32_t capture_ms;                          /**< Capture time, in HAL ticks. */
    FripuckProtocol_Sensors_AudioMetadata_t metadata; /**< Offset/length/channel/timestamp for telemetry. */
} AudioFrame_t;

/**
 * @brief One microphone channel as seen by the telemetry packer.
 *
 * For each active channel, telemetry takes `mutex`, reads
 * `buffer[*read_pointer .. *write_pointer)` and then advances `*read_pointer`.
 * The pointers belong to the microphones module and stay valid while the channel is
 * open.
 */
struct mic_pack_view {
    osMutexId_t mutex;                                       /**< Channel data mutex. */
    const AudioFrame_t* buffer;                              /**< Ring buffer. */
    uint32_t* read_pointer;                                  /**< Reader position (telemetry advances it). */
    const uint32_t* write_pointer;                           /**< Writer position (capture task advances it). */
    uint32_t max_elem;                                       /**< Ring buffer capacity. */
    FripuckProtocol_Sensors_AudioChannel_enum_t flatbuffer_channel; /**< AudioChannel flag for the metadata. */
};

/** @brief Opens a channel for telemetry (creates its mutex, clears its ring buffer). */
bool microphones_open_channel(enum mic_channel channel);

/** @brief Closes a channel (stops queueing its frames, clears its ring buffer). */
void microphones_close_channel(enum mic_channel channel);

/** @brief Registers the single telemetry sensor that carries every audio channel. Idempotent. */
int microphones_start_audio_stream(void);

/** @brief Unregisters the audio telemetry sensor. */
void microphones_stop_audio_stream(void);

/** @brief Number of microphone channels (== @ref MIC_CHANNEL_COUNT). */
uint32_t mic_channel_count(void);

/** @brief True if the channel is enabled and has an open ring buffer. */
bool mic_channel_active(enum mic_channel channel);

/** @brief Fills @p view for an open channel. @return false for an inactive/invalid channel. */
bool mic_channel_view(enum mic_channel channel, struct mic_pack_view* view);

/** @brief Mask of the channels currently enabled (bit i == `enum mic_channel` i). 0 = pipeline idle. */
uint32_t mic_channels_running(void);

/** @brief Enables one channel (frames start being queued). Returns false on bad channel. */
bool mic_channel_enable(enum mic_channel channel);

/** @brief Disables one channel (frames stop being queued). */
void mic_channel_disable(enum mic_channel channel);

/** @brief Frames dropped (ring full) per channel since boot. Debug aid. */
extern volatile uint32_t audio_frames_dropped[MIC_CHANNEL_COUNT];

/**
 * @brief Audio callback: receives one 10 ms PCM frame of one channel.
 *
 * Called from the audio task for every filtered channel; implementations must drop
 * frames whose channel is disabled (see `OnAudioFrameReady()` in `microphones.c`).
 *
 * @param raw_bytes   Raw byte view of the PCM buffer (currently unused).
 * @param pcm_samples 160 signed 16-bit samples for @p channel.
 * @param channel     Channel index (`enum mic_channel`).
 */
typedef void (*microphones_frame_cb_t)(const uint8_t* raw_bytes, const int16_t* pcm_samples, int channel);

/**
 * @brief Initialises the PDM2PCM filters, the per-channel state and the RTOS objects.
 *
 * Does not start any capture: call `microphones_start()` when the first channel is
 * enabled. Called once from the boot path.
 *
 * @param hi2s2 I2S2 handle (Right/Left microphones).
 * @param hspi3 SPI3 handle (Front/Back microphones).
 * @param htim9 TIM9 handle generating the PDM clock.
 * @return `HAL_OK` on success, `HAL_ERROR` on a null handle.
 */
int microphones_init(I2S_HandleTypeDef* hi2s2, SPI_HandleTypeDef* hspi3, TIM_HandleTypeDef* htim9);

/**
 * @brief Starts the shared capture: resets the encoder states and ring buffers,
 * creates the audio task, then starts the PDM clock and the I2S/SPI DMA. Idempotent.
 *
 * @return `HAL_OK` on success (or already running), the HAL error of the failing
 *         start otherwise (the pipeline is stopped again before returning).
 */
int microphones_start(void);

/**
 * @brief Stops the capture: DMA, PDM clock, audio task. Open channels are kept
 * (their ring buffers are cleared) so they can be restarted.
 */
void microphones_stop(void);

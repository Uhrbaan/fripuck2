/**
 * @file compression.h
 * @brief IMA ADPCM (4-bit) audio block encoder.
 *
 * Wire format of one encoded block (one 10 ms frame, 160 samples):
 *
 * | Bytes | Content |
 * |---|---|
 * | 0–1 | initial predictor (int16, little endian), state before sample 0 |
 * | 2 | initial step index (0..88) |
 * | 3 | reserved (0x00) |
 * | 4..N | packed 4-bit nibbles, low nibble = even sample, high nibble = odd sample |
 *
 * The 4-byte header makes every frame independently decodable, so a frame lost over
 * the radio does not corrupt the following ones. `sensors/audio.py` on the Python
 * side implements the matching decoder.
 */

#pragma once

#include <stdint.h>
#include <stddef.h>

/** Size in bytes of the IMA ADPCM block state header. */
#define ADPCM_HEADER_BYTES 4U

/** Exact compressed size for an even number of PCM samples (header + 0.5 byte/sample). */
#define ADPCM_ENCODED_SIZE(num_samples) (ADPCM_HEADER_BYTES + ((num_samples) / 2U))

/** Persistent IMA ADPCM encoder state, one per audio channel. */
typedef struct {
    int16_t predictor; /**< Predicted PCM sample, -32768..32767. */
    int8_t step_index; /**< Index into the step-size table, 0..88. */
} adpcm_state_t;

/**
 * @brief Resets an encoder state to zero (start of a new stream).
 * @param state State to reset.
 */
void adpcm_init(adpcm_state_t* state);

/**
 * @brief Encodes a block of PCM samples into IMA ADPCM with a 4-byte state header.
 *
 * @param state       Persistent encoder state (shared across consecutive frames).
 * @param pcm_in      Input samples.
 * @param num_samples Number of samples, must be even (160 for one 10 ms frame).
 * @param adpcm_out   Output buffer of at least `ADPCM_ENCODED_SIZE(num_samples)` bytes.
 * @return Number of bytes written, or `0` on invalid arguments.
 */
size_t adpcm_encode_block(adpcm_state_t* state, const int16_t* pcm_in, size_t num_samples, uint8_t* adpcm_out);

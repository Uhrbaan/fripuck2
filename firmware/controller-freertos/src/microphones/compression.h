/**
 * @file compression.h
 * @brief IMA ADPCM (4-bit) audio block encoder interface.
 *
 * Wire format per encoded block:
 * - Bytes [0..1]: int16_t initial predictor (little-endian, state before sample 0)
 * - Byte  [2]   : uint8_t initial step_index (0..88)
 * - Byte  [3]   : uint8_t reserved (0x00)
 * - Bytes [4..N]: Packed 4-bit ADPCM nibbles (2 samples per byte: low nibble = even sample, high nibble = odd sample)
 */

#pragma once

#include <stdint.h>
#include <stddef.h>

/** @brief Size in bytes of the IMA ADPCM block state header. */
#define ADPCM_HEADER_BYTES 4U

/** @brief Computes exact compressed byte size for an even number of PCM samples (4-byte header + 0.5 bytes/sample). */
#define ADPCM_ENCODED_SIZE(num_samples) (ADPCM_HEADER_BYTES + ((num_samples) / 2U))

/**
 * @brief Persistent IMA ADPCM encoder state across consecutive audio frames.
 */
typedef struct {
    int16_t predictor; /**< Predicted PCM sample value (-32768 to 32767). */
    int8_t step_index; /**< Current index into step_size_table (0 to 88). */
} adpcm_state_t;

/**
 * @brief Resets the ADPCM encoder state to zero.
 * @param state Pointer to the encoder state structure to initialize.
 */
void adpcm_init(adpcm_state_t* state);

/**
 * @brief Encodes a block of 16-bit signed PCM samples into IMA ADPCM format with a 4-byte state header.
 *
 * Embeds the starting predictor and step index in the first 4 bytes so each frame is independently
 * decodable even if preceding packets are dropped over the radio link.
 *
 * @param state       Pointer to persistent encoder state across frames.
 * @param pcm_in      Input buffer of 16-bit signed PCM samples.
 * @param num_samples Number of PCM samples to encode (must be even, e.g., 160).
 * @param adpcm_out   Output buffer (must be at least ADPCM_ENCODED_SIZE(num_samples) bytes).
 * @return            Number of bytes written to adpcm_out, or 0 on invalid parameters.
 */
size_t adpcm_encode_block(adpcm_state_t* state, const int16_t* pcm_in, size_t num_samples, uint8_t* adpcm_out);
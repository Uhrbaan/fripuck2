/**
 * @file compression.c
 * @brief Standard Intel/IMA 4-bit ADPCM encoder implementation.
 */

#include "compression.h"

/** @brief Step-size index adjustment table indexed by the 4-bit ADPCM nibble. */
static const int8_t index_table[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};

/** @brief Standard IMA quantizer step-size table (89 entries). */
static const uint16_t step_size_table[89] = {
    7,    8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,    25,   28,
    31,   34,    37,    41,    45,    50,    55,    60,    66,    73,    80,    88,    97,    107,  118,
    130,  143,   157,   173,   190,   209,   230,   253,   279,   307,   337,   371,   408,   449,  494,
    544,  598,   658,   724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878, 2066,
    2272, 2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};

void adpcm_init(adpcm_state_t* state) {
    if (state != NULL) {
        state->predictor = 0;
        state->step_index = 0;
    }
}

/**
 * @brief Encodes a single 16-bit PCM sample into a 4-bit IMA ADPCM nibble and updates encoder state.
 * @param state  Pointer to active ADPCM state.
 * @param sample Input 16-bit signed PCM sample.
 * @return       4-bit ADPCM code (bit 3 = sign, bits [2..0] = magnitude).
 */
static inline uint8_t adpcm_encode_sample(adpcm_state_t* state, int16_t sample) {
    int32_t step = step_size_table[state->step_index];
    int32_t diff = (int32_t)sample - (int32_t)state->predictor;
    uint8_t nibble = 0;

    if (diff < 0) {
        nibble = 8;
        diff = -diff;
    }

    int32_t delta = step >> 3;

    if (diff >= step) {
        nibble |= 4;
        diff -= step;
        delta += step;
    }
    step >>= 1;
    if (diff >= step) {
        nibble |= 2;
        diff -= step;
        delta += step;
    }
    step >>= 1;
    if (diff >= step) {
        nibble |= 1;
        delta += step;
    }

    int32_t predictor = state->predictor;
    if (nibble & 8) {
        predictor -= delta;
    } else {
        predictor += delta;
    }

    /* Clamp reconstructed predictor to 16-bit signed range */
    if (predictor > 32767) {
        predictor = 32767;
    } else if (predictor < -32768) {
        predictor = -32768;
    }
    state->predictor = (int16_t)predictor;

    /* Update and clamp quantizer step index */
    int8_t idx = state->step_index + index_table[nibble];
    if (idx < 0) {
        idx = 0;
    } else if (idx > 88) {
        idx = 88;
    }
    state->step_index = idx;

    return nibble;
}

size_t adpcm_encode_block(adpcm_state_t* state, const int16_t* pcm_in, size_t num_samples, uint8_t* adpcm_out) {
    if (state == NULL || pcm_in == NULL || adpcm_out == NULL || (num_samples % 2U) != 0) {
        return 0;
    }

    /* Write 4-byte IMA ADPCM block header (encoder state prior to sample 0) */
    adpcm_out[0] = (uint8_t)(state->predictor & 0xFF);
    adpcm_out[1] = (uint8_t)((state->predictor >> 8) & 0xFF);
    adpcm_out[2] = (uint8_t)state->step_index;
    adpcm_out[3] = 0x00;

    size_t out_idx = ADPCM_HEADER_BYTES;

    /* Pack two 4-bit nibbles per byte (low nibble = even sample, high nibble = odd sample) */
    for (size_t i = 0; i < num_samples; i += 2) {
        uint8_t low_nibble = adpcm_encode_sample(state, pcm_in[i]);
        uint8_t high_nibble = adpcm_encode_sample(state, pcm_in[i + 1]);
        adpcm_out[out_idx++] = (uint8_t)((high_nibble << 4) | (low_nibble & 0x0F));
    }

    return out_idx;
}
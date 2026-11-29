/**
 * @file speaker.h
 * @brief Low-level tone generator on the DAC (PA5), with DMA-driven waveforms.
 *
 * The speaker is a simple mono amplifier (powered through `AUDIO_PWR`, active low)
 * fed by DAC channel 2. TIM6 triggers the DAC in circular DMA mode, playing one
 * period of the selected waveform; the timer period sets the frequency.
 *
 * This is the primitive used by the `mml_player` module to play melodies. Applications
 * normally drive the speaker through `mml_play()` rather than calling this directly.
 */

#ifndef SPEAKER_H
#define SPEAKER_H

#include <stdint.h>

/** Waveform played by the tone generator. */
typedef enum {
    WAVE_SINE = 0,     /**< Sine wave. */
    WAVE_TRIANGLE = 1, /**< Triangle wave. */
    WAVE_SQUARE = 2,   /**< Square wave. */
    WAVE_SAWTOOTH = 3  /**< Sawtooth wave. */
} speaker_waveform_t;

/**
 * @brief Initialises the DAC and puts the amplifier in standby.
 *
 * Called by `mml_player_init()`; do not call it a second time elsewhere.
 */
void speaker_init(void);

/**
 * @brief Sets the output volume.
 * @param volume 0 (silent) to 15 (maximum); values above 15 are clamped.
 */
void speaker_set_volume(uint8_t volume);

/**
 * @brief Selects the waveform used for subsequent tones.
 * @param wave Waveform; invalid values fall back to `WAVE_SINE`.
 */
void speaker_set_waveform(speaker_waveform_t wave);

/**
 * @brief Plays a continuous tone, starting the DMA stream if needed.
 *
 * Changes frequency without stopping the stream when it is already playing.
 *
 * @param freq Tone frequency in Hz; `0` mutes the speaker.
 */
void speaker_play_frequency(uint16_t freq);

/**
 * @brief Stops the tone, waits for the waveform to return to mid-scale and cuts it.
 *
 * Blocking for at most a few milliseconds (it waits for the DMA to reach the zero
 * crossing so that no click is audible).
 */
void speaker_mute(void);

/**
 * @brief Mutes the speaker and powers the amplifier off.
 */
void speaker_stop(void);

/**
 * @brief True while a tone is being generated.
 * @return `1` if playing, `0` otherwise.
 */
uint8_t speaker_is_playing(void);

#endif /* SPEAKER_H */

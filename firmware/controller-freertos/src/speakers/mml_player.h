/**
 * @file mml_player.h
 * @brief Asynchronous MML (Music Macro Language) melody player on FreeRTOS.
 *
 * ## How it works
 *
 * A dedicated FreeRTOS task reads ASCII scores from a queue and plays them note by
 * note. Sound is produced without CPU load by the DAC (PA5) in circular DMA driven by
 * TIM6, while the audio amplifier is powered on demand through `AUDIO_PWR` (PD7,
 * active low). Inter-note delays use `ulTaskNotifyTake()`, so a new song can interrupt
 * the current one instantly.
 *
 * ## MML syntax (lowercase notes, uppercase commands)
 *
 * | Syntax | Description | Example / default |
 * |---|---|---|
 * | `a` - `g` | English note names (A, B, C, D, E, F, G) | `c`, `f#`, `b-` |
 * | `do`..`si` | Solfège note names | `sol4`, `do#8` |
 * | `r` or `p` | Rest / pause | `r4`, `p8` |
 * | `#` / `+` / `-` | Accidentals: sharp (`#` or `+`), flat (`-`) | `c#`, `sol+`, `mi-` |
 * | `<n>` | Note length (`1`=whole, `4`=quarter, `8`=eighth, `16`) | `do8` (default: `L`) |
 * | `.` | Dotted note (+50 %, may be repeated) | `la4.`, `sol2..` |
 * | `&` | Tie: removes the gap before the next note | `do4 & do8` |
 * | `T<n>` | Tempo in beats per minute (30 to 400) | `T140` (default `T120`) |
 * | `O<n>` | Octave selection (`1` to `7`) | `O5` (default `O4`) |
 * | `>` / `<` | Octave up (`>`) or down (`<`) | `>do <sol` |
 * | `L<n>` | Default note length (`1` to `64`) | `L8` (default `L4`) |
 * | `V<n>` | Volume (`0` mute, `10` nominal max, `11`-`15` boost) | `V12` (default `V10`) |
 * | `Q<n>` | Articulation (`1` to `8`: `8`=legato, `7`=normal, `4`=staccato) | `Q6` (default `Q7`) |
 * | `[ ... ]<n>` | Repeats a block `<n>` times (max 2 nested levels) | `[do re mi]2` (default 2) |
 * | `I<n>` | Instrument / waveform (`0`=sine, `1`=triangle, `2`=square, `3`=sawtooth) | `I2` (default `I0`) |
 *
 * @note The controller plays what the radio sends. `SOUND_OPCODE` instructions carry the
 * MML string and the play mode.
 */

#pragma once

#include <stdint.h>

/** Behaviour when a melody is requested while another is playing. */
typedef enum {
    MML_PLAY_IF_FREE,  /**< Play only if no melody is currently playing. */
    MML_FORCE_REPLACE, /**< Interrupt the current melody and play immediately. */
    MML_QUEUE_NEXT     /**< Append the melody to the queue. */
} mml_play_mode_t;

/** Note naming convention understood by the parser. */
typedef enum {
    MML_NOTATION_AUTO,    /**< Accept both `a-g` and `do-si`. */
    MML_NOTATION_ENGLISH, /**< Only `a`, `b`, `c`, `d`, `e`, `f`, `g`. */
    MML_NOTATION_SOLFEGE  /**< Only `do`, `re`, `mi`, `fa`, `sol`, `la`, `si`. */
} mml_notation_t;

/**
 * @brief Initialises the speaker and starts the player task. Called once at boot.
 */
void mml_player_init(void);

/**
 * @brief Selects the note naming convention of the parser.
 * @param notation Convention to use; `MML_NOTATION_AUTO` accepts both.
 */
void mml_set_notation(mml_notation_t notation);

/**
 * @brief Queues or starts a melody. Non-blocking.
 *
 * The string is copied into an internal pool, so the caller's buffer can be reused
 * right after the call.
 *
 * @param mml_string MML score, terminated by `\0`.
 * @param mode       What to do when a melody is already playing.
 */
void mml_play(const char* mml_string, mml_play_mode_t mode);

/**
 * @brief Stops the current melody and empties the queue.
 */
void mml_stop(void);

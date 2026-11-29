/**
 * @file leds.h
 * @brief Driver for the six binary LEDs of the e-puck2 (four ring LEDs, body and front).
 *
 * The ring LEDs are red and driven directly by this MCU through GPIO (active low).
 * The four RGB LEDs at 45/135/225/315 degrees belong to the ESP32 and are not
 * handled here: colour commands travel to the radio chip and never reach the STM32.
 *
 * This module has no lifecycle: the GPIOs are configured by the CubeMX GPIO init and
 * the LEDs simply keep their state until told otherwise. There is no start/stop and
 * no telemetry.
 */

#ifndef LEDS_H
#define LEDS_H

#include <stdbool.h>

/** Maximum intensity of an RGB LED, in percent (used by the radio chip, not here). */
#define RGB_MAX_INTENSITY 100  // percentage

/** LEDs controllable from this MCU. */
typedef enum {
    LED_1,    /**< Ring LED facing front. */
    LED_3,    /**< Ring LED facing right. */
    LED_5,    /**< Ring LED facing back. */
    LED_7,    /**< Ring LED facing left. */
    LED_BODY, /**< Body LED under the robot. */
    LED_FRONT,/**< Front LED (output currently shares the body LED pin, see leds.c). */
    NUM_LED,  /**< Number of LEDs, not a valid LED. */
} led_name_t;

/**
 * @brief Turns one LED on or off.
 *
 * @param led_number LED to drive (LED_1 .. LED_FRONT). Values outside the enum are ignored.
 * @param value      `true` turns the LED on, `false` turns it off.
 */
void set_led(led_name_t led_number, bool value);

/**
 * @brief Inverts the current state of one LED.
 * @param led_number LED to toggle. Values outside the enum are ignored.
 */
void toggle_led(led_name_t led_number);

/**
 * @brief Turns every LED off.
 */
void clear_leds(void);

/* The RGB LEDs at 45/135/225/315 degrees are handled by the radio chip, which receives
 * the user commands directly; the STM32 never drives them. */

#endif

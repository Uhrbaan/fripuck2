# `leds` — binary LEDs

Drives the six LEDs that are wired to this MCU:

| LED_* | Physical LED | Pin |
|---|---|---|
| `LED_1` | ring LED, front | `LED1` |
| `LED_3` | ring LED, right | `LED3` |
| `LED_5` | ring LED, back | `LED5` |
| `LED_7` | ring LED, left | `LED7` |
| `LED_BODY` | body LED | `LED_BODY` |
| `LED_FRONT` | front LED | shares `LED_BODY` in the current GPIO map (front does not work yet) |

The four RGB LEDs at 45/135/225/315 degrees are owned by the **radio chip**: colour
commands (`SetLeds`) are handled there and never cross the UART. The controller still
mirrors the LED bits of the enable mask (`MASK_LED_*`) so both chips stay consistent.

## Files

- `leds.c` — the GPIO table and the three public functions.
- `leds.h` — the `led_name_t` enum and the API.

## Notes

- The pins are initialised by the CubeMX GPIO init; this module has no lifecycle.
- The LEDs are active low: `set_led(x, true)` writes the pin low.

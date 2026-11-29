/**
 * @file prox.h
 * @brief Eight infrared proximity sensors (TCRT1000), sampled through ADC1.
 *
 * ## Hardware model
 *
 * The e-puck2 has eight reflective sensors arranged around the body. Each is an IR
 * LED + phototransistor pair whose LED is driven through a common "pulse" line, two
 * sensors per line:
 *
 * | Pulse line | Sensors | Pin |
 * |---|---|---|
 * | `PULSE_0` | PROX0 + PROX4 | PB12 |
 * | `PULSE_1` | PROX1 + PROX5 | PB14 |
 * | `PULSE_2` | PROX2 + PROX6 | PE2 |
 * | `PULSE_3` | PROX3 + PROX7 | PE3 |
 *
 * The eight phototransistors are analog inputs on ADC1. The ADC is triggered by
 * TIM2 CH2 and the same timer switches the IR line off 40 µs later (CH1 compare
 * interrupt), which produces, per line, an *ambient* reading (LED off) and a
 * *reflected* reading (LED on). The eight lines cycle at ~800 Hz.
 *
 * ## Software model
 *
 * The DMA fills `adc_buffer[16]` (2 conversions per pulse event, 8 events per
 * cycle). When the 16th conversion completes, the DMA interrupt wakes
 * `proximity_task`, which copies the values into one `ProximityData` sample
 * (reflected + ambient arrays + timestamp) and pushes it to telemetry (sensor id 1).
 * The Python API reports `ambient - reflected`, normalised to 0 (far) .. 1 (close).
 *
 * ## Two pins are claimed outside CubeMX
 *
 * PB12 is the CubeMX `I2S2_WS` pin and PB14 is left in analog mode, but on the real
 * board they are `PULSE_0` and `PULSE_1`. The PDM microphones only need I2S2 CK/SD,
 * so `proximity_pulse_gpio_init()` reclaims both pins as push-pull outputs after the
 * CubeMX init functions have run (see `main.c`, `init_hardware()`).
 */

#ifndef SRC_PROX_H
#define SRC_PROX_H

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_conf.h"
#include "sensors_builder.h"

/**
 * @brief Packs the proximity ring buffer into a FlatBuffer vector.
 *
 * @warning Not implemented; proximity telemetry is packed by `telemetry.c` through
 * the generic ring-buffer path. Kept for reference only.
 *
 * @param builder FlatBuffers builder to append to.
 */
void pack_prox_to_vector(flatcc_builder_t* builder);

/**
 * @brief Reclaims PB12/PB14 (`PULSE_0`/`PULSE_1`) as push-pull outputs.
 *
 * Must run after `MX_I2S2_Init()` (which claims PB12 as `I2S2_WS`) and after
 * `MX_GPIO_Init()` (which leaves PB14 in analog mode). Called once by
 * `init_hardware()`; harmless to call again (it also forces all IR lines low).
 */
void proximity_pulse_gpio_init(void);

/**
 * @brief Starts proximity sampling. Idempotent.
 *
 * Registers the telemetry sensor (id 1), creates the task and then starts the
 * hardware (ADC DMA, TIM2 base + CH1 compare + CH2 PWM).
 *
 * @param tim2_handle TIM2 handle. Must be configured with a 1 MHz tick (~1 µs
 *        resolution), CH2 used as the ADC trigger and CH1 as the IR-off compare.
 *        The CubeMX `MX_TIM2_Init()` provides exactly that.
 * @param adc1_handle ADC1 handle in continuous DMA mode with the 16-rank proximity
 *        sequence from `MX_ADC1_Init()`.
 * @return `HAL_OK` on success, `HAL_OK` immediately if already running,
 *         `HAL_ERROR` on invalid handles or hardware failure.
 */
int proximity_start(TIM_HandleTypeDef* tim2_handle, ADC_HandleTypeDef* adc1_handle);

/**
 * @brief Stops proximity sampling and releases everything it acquired.
 *
 * Stops the timer channels and the ADC DMA, forces the IR lines off, deletes the
 * task under the data mutex, unregisters the telemetry sensor and clears the ring
 * buffer. Safe to call when not running; `proximity_start()` can be called again
 * afterwards.
 */
void proximity_stop(void);

#endif

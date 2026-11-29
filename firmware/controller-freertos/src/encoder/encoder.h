/**
 * @file encoder.h
 * @brief Wheel odometry from the steps commanded to the stepper motors.
 *
 * **There is no wheel position feedback on the e-puck2.** The `ENC_L_INT` /
 * `ENC_R_INT` lines are "give me the next step" requests from the motor driver, not
 * an encoder signal. What this module reports is therefore the number of steps the
 * firmware *commanded* each wheel to take: it cannot detect a stalling or slipping
 * wheel.
 *
 * ## Counting
 *
 * `motors.c` calls a registered callback for every microstep it applies (from the
 * TIM3/TIM4 interrupt). This module keeps four running totals that never decrease:
 * left/right × forward/backward. A sampling task converts them to steps (2
 * microsteps = 1 step) every 40 ms and pushes one `EncoderData` sample to telemetry
 * (sensor id 5).
 *
 * The two counters per wheel allow reconstructing both:
 * - the signed position: `forward - backward`;
 * - the total distance travelled: `forward + backward`.
 *
 * ## Lifecycle
 *
 * `encoder_start()` registers the telemetry sensor, starts the task and hooks the
 * motor step callback. `encoder_stop()` releases all of it. The counters are **not**
 * reset on stop, so a stop/start cycle never creates a discontinuity in the totals;
 * compare two samples to measure a displacement.
 */

#ifndef SRC_ENCODER_H
#define SRC_ENCODER_H

#include "stm32f4xx_hal.h"
#include "sensors_builder.h"

/**
 * @brief Starts counting commanded motor steps into the telemetry ring buffer.
 * Idempotent.
 *
 * @return `HAL_OK` on success (or already running), `HAL_ERROR` if the mutex, task or
 *         telemetry sensor could not be created.
 */
int encoder_start(void);

/**
 * @brief Stops sampling, unregisters the telemetry sensor and unhooks the step callback.
 *
 * The step counters are kept. Safe to call when not running.
 */
void encoder_stop(void);

#endif

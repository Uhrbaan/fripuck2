#ifndef SRC_ENCODER_H
#define SRC_ENCODER_H

#include "stm32f4xx_hal.h"
#include "sensors_builder.h"

/** @brief Starts sampling the commanded motor steps into the telemetry ring buffer.
 * Idempotent: calling it while already running returns HAL_OK.
 */
int encoder_start(void);

/** @brief Stops sampling and unregisters the sensor. The step counters are kept. */
void encoder_stop(void);

#endif

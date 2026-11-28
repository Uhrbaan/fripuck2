#ifndef SRC_PROX_H
#define SRC_PROX_H

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_conf.h"
#include "sensors_builder.h"

void pack_prox_to_vector(flatcc_builder_t* builder);
void proximity_pulse_gpio_init(void);
int proximity_start(TIM_HandleTypeDef* tim2_handle, ADC_HandleTypeDef* adc1_handle);
void proximity_stop(void);

#endif
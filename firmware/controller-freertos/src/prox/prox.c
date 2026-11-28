#include "prox.h"
#include "main.h"
#include "cmsis_os.h"

#include <string.h>
#include <stdbool.h>

#include "flatcc/flatcc.h"
#include "sensors_builder.h"

#include "telemetry/telemetry.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Sensors, x)

/* IR LED drive lines. Each line powers one pair of TCRT1000 sensors:
 * PULSE_0 -> PROX0+PROX4, PULSE_1 -> PROX1+PROX5,
 * PULSE_2 -> PROX2+PROX6, PULSE_3 -> PROX3+PROX7.
 * The PROX* pins themselves are photodiode analog inputs and must stay in
 * analog mode; they are sampled by ADC1. The TCRT1000 outputs are high
 * impedance: ADC1 must use a long sampling time (112 cycles, as in the legacy
 * firmware). The CubeMX default of 3 cycles reads almost zero. */
/* PB12/PB14 are PULSE_0/PULSE_1 on the e-puck2 board. PB12 is also the
 * CubeMX-assigned I2S2_WS pin, but the PDM microphones do not use WS (the
 * legacy board only routes CK/SD), so it is reclaimed here as a GPIO output.
 * PB14 is not assigned in the CubeMX project at all. */
#define PROX_PULSE_0_Pin GPIO_PIN_12
#define PROX_PULSE_0_GPIO_Port GPIOB
#define PROX_PULSE_1_Pin GPIO_PIN_14
#define PROX_PULSE_1_GPIO_Port GPIOB
#define PROX_PULSE_2_Pin PULSE_2_Pin
#define PROX_PULSE_2_GPIO_Port PULSE_2_GPIO_Port
#define PROX_PULSE_3_Pin PULSE_3_Pin
#define PROX_PULSE_3_GPIO_Port PULSE_3_GPIO_Port

struct port_pin_pair {
    GPIO_TypeDef* port;
    uint16_t pin;
};

enum pulse_state {
    CYCLE0_OFF,
    CYCLE0_ON,
    CYCLE1_OFF,
    CYCLE1_ON,
    CYCLE2_OFF,
    CYCLE2_ON,
    CYCLE3_OFF,
    CYCLE3_ON,
};

static TIM_HandleTypeDef* timer_handle = NULL;
static ADC_HandleTypeDef* adc_handle = NULL;

osThreadId_t proximity_task_handle = NULL;
static const osThreadAttr_t proximity_task_attributes = {
    .name = "proximity_task",
    .priority = (osPriority_t)osPriorityNormal,
};

static int pulse_state = 0;

/** Buffer filled by DMA with the 16 ADC conversions of one full 8-cycle sequence.
 * Odds/evens do not map directly to one sensor: the sequence reads a pair of
 * sensors per trigger, ambient first then reflected. See the index map in
 * ProximityTask.
 */
volatile uint16_t adc_buffer[16];

#define MAX_PROXIMITY_SAMPLES 10
static osMutexId_t prox_data_mutex;
static ns(ProximityData_t) proximity_buffer[MAX_PROXIMITY_SAMPLES] = {0};
static uint32_t write_pointer = 0;
static uint32_t read_pointer = 0;

static volatile bool proximity_running = false;
static bool proximity_sensor_registered = false;
static telemetry_sensor_id proximity_sensor_id = 0;

void proximity_timer_elapsed_cb(TIM_HandleTypeDef* htim);
void proximity_timer_channel1_disable_ir_cb(TIM_HandleTypeDef* htim);

void ProximityTask(void* argument) {
    while (1) {
        // Block indefinitely until the ADC DMA interrupt wakes this task
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!proximity_running) continue;

        ns(ProximityData_t)* p = &proximity_buffer[write_pointer % MAX_PROXIMITY_SAMPLES];

        osMutexAcquire(prox_data_mutex, osWaitForever);
        /* The ADC sequence reads each pair twice: first with the IR pulse off
         * (ambient), then with it on (reflected). ADC ranks are ordered as
         * CH12/CH9, CH13/CH8, CH14/CH10, CH15/CH11, each pair repeated for
         * ambient then reflected. This is the same mapping as the legacy
         * firmware (see sensors/proximity.c there). */
        p->proximity.a0 = adc_buffer[2];   // IR0 reflected
        p->proximity.a1 = adc_buffer[6];   // IR1 reflected
        p->proximity.a2 = adc_buffer[10];  // IR2 reflected
        p->proximity.a3 = adc_buffer[14];  // IR3 reflected
        p->proximity.a4 = adc_buffer[3];   // IR4 reflected
        p->proximity.a5 = adc_buffer[7];   // IR5 reflected
        p->proximity.a6 = adc_buffer[11];  // IR6 reflected
        p->proximity.a7 = adc_buffer[15];  // IR7 reflected

        p->ambient_light.a0 = adc_buffer[0];
        p->ambient_light.a1 = adc_buffer[4];
        p->ambient_light.a2 = adc_buffer[8];
        p->ambient_light.a3 = adc_buffer[12];
        p->ambient_light.a4 = adc_buffer[1];
        p->ambient_light.a5 = adc_buffer[5];
        p->ambient_light.a6 = adc_buffer[9];
        p->ambient_light.a7 = adc_buffer[13];

        // Set the time offset of that specific proximity packet
        p->timestamp_offset = (uint16_t)pdTICKS_TO_MS(HAL_GetTick());
        p->padding = 0;
        osMutexRelease(prox_data_mutex);

        // Producers must wrap identically to generic_pack()'s read pointer.
        write_pointer = (write_pointer + 1) % MAX_PROXIMITY_SAMPLES;
    }
}

static void proximity_ir_off(void) {
    HAL_GPIO_WritePin(PROX_PULSE_0_GPIO_Port, PROX_PULSE_0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PROX_PULSE_1_GPIO_Port, PROX_PULSE_1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PROX_PULSE_2_GPIO_Port, PROX_PULSE_2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PROX_PULSE_3_GPIO_Port, PROX_PULSE_3_Pin, GPIO_PIN_RESET);
}

/* Configure PULSE_0/PULSE_1 as push-pull outputs. This is done outside CubeMX
 * on purpose: PB12 is also the I2S2_WS pin, and CubeMX always routes WS on it,
 * which conflicts with PULSE_0. The PDM microphones do not use WS (only CK and
 * SD), so the pin is reclaimed after MX_I2S2_Init() has run. PB14 is left
 * analog by MX_GPIO_Init() and is reclaimed here as well. */
void proximity_pulse_gpio_init(void) {
    GPIO_InitTypeDef gpio = {0};

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    gpio.Pin = PROX_PULSE_0_Pin;
    HAL_GPIO_Init(PROX_PULSE_0_GPIO_Port, &gpio);

    gpio.Pin = PROX_PULSE_1_Pin;
    HAL_GPIO_Init(PROX_PULSE_1_GPIO_Port, &gpio);

    proximity_ir_off();
}

int proximity_start(TIM_HandleTypeDef* tim2_handle, ADC_HandleTypeDef* adc1_handle) {
    if (proximity_running) return HAL_OK;  // idempotent
    if (tim2_handle == NULL || adc1_handle == NULL) return HAL_ERROR;

    timer_handle = tim2_handle;
    adc_handle = adc1_handle;
    pulse_state = 0;

    // Create a mutex so we can't read/modify the data while it is being updated
    if (prox_data_mutex == NULL) {
        static const osMutexAttr_t mutex_attributes = {"prox_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL,
                                                       0};
        prox_data_mutex = osMutexNew(&mutex_attributes);
        if (prox_data_mutex == NULL) return HAL_ERROR;
    }

    memset(proximity_buffer, 0, sizeof(proximity_buffer));
    read_pointer = 0;
    write_pointer = 0;

    if (HAL_TIM_RegisterCallback(timer_handle, HAL_TIM_PERIOD_ELAPSED_CB_ID, proximity_timer_elapsed_cb) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_TIM_RegisterCallback(timer_handle, HAL_TIM_OC_DELAY_ELAPSED_CB_ID, proximity_timer_channel1_disable_ir_cb) !=
        HAL_OK) {
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        return HAL_ERROR;
    }

    proximity_task_handle = osThreadNew(ProximityTask, NULL, &proximity_task_attributes);
    if (proximity_task_handle == NULL) {
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_OC_DELAY_ELAPSED_CB_ID);
        return HAL_ERROR;
    }

    int err = register_sensor(&proximity_sensor_id, 5.0, 0.1,
                              (struct sensor_fb_data){
                                  .align = 2,
                                  .id = 1,
                                  .elem_size = sizeof(ns(ProximityData_t)),
                                  .buffer = &proximity_buffer,
                                  .max_elem = MAX_PROXIMITY_SAMPLES,
                                  .read_pointer = &read_pointer,
                                  .write_pointer = &write_pointer,
                                  .data_mutex_id = prox_data_mutex,
                              });
    if (err != HAL_OK) {
        vTaskDelete(proximity_task_handle);
        proximity_task_handle = NULL;
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_OC_DELAY_ELAPSED_CB_ID);
        return HAL_ERROR;
    }
    proximity_sensor_registered = true;

    // Start the hardware last so no interrupt can fire while the module state is
    // still being set up.
    proximity_running = true;
    err = HAL_ADC_Start_DMA(adc_handle, (uint32_t*)adc_buffer, 16);
    if (err == HAL_OK) err = HAL_TIM_Base_Start_IT(timer_handle);
    if (err == HAL_OK) err = HAL_TIM_OC_Start_IT(timer_handle, TIM_CHANNEL_1);
    if (err == HAL_OK) err = HAL_TIM_PWM_Start(timer_handle, TIM_CHANNEL_2);
    if (err != HAL_OK) {
        proximity_stop();
        return HAL_ERROR;
    }

    return HAL_OK;
}

void proximity_stop(void) {
    proximity_running = false;

    if (timer_handle != NULL) {
        HAL_TIM_Base_Stop_IT(timer_handle);
        HAL_TIM_OC_Stop_IT(timer_handle, TIM_CHANNEL_1);
        HAL_TIM_PWM_Stop(timer_handle, TIM_CHANNEL_2);
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        HAL_TIM_UnRegisterCallback(timer_handle, HAL_TIM_OC_DELAY_ELAPSED_CB_ID);
    }
    if (adc_handle != NULL) {
        HAL_ADC_Stop_DMA(adc_handle);
    }
    proximity_ir_off();

    if (proximity_task_handle != NULL) {
        // Make sure the task is not holding the data mutex when it is deleted,
        // otherwise the mutex would stay locked forever.
        if (prox_data_mutex != NULL) osMutexAcquire(prox_data_mutex, osWaitForever);
        vTaskDelete(proximity_task_handle);
        proximity_task_handle = NULL;
        if (prox_data_mutex != NULL) osMutexRelease(prox_data_mutex);
    }

    if (proximity_sensor_registered) {
        unregister_sensor(proximity_sensor_id);
        proximity_sensor_registered = false;
    }

    read_pointer = 0;
    write_pointer = 0;
    pulse_state = 0;
    memset(proximity_buffer, 0, sizeof(proximity_buffer));
}

/* Called when timer 2 elapsed.
Since we have a rate of 1 tick/µs and an ARR of 1250, this is triggered at a rate of 800 Hz.
Once the time has elapsed, the following happens after...

- 0µs: It immediately enables turns on the correct IR light if needed (on odd states)
- 260µs: Channel 2 gets activated which triggers ADC to read the value
- 300µs: Channel 1 gets activated which triggers the callback `HAL_TIM_OC_DelayElapsedCallback` and turns off the IR
lights.

The data is read twice (two cycles) for each pin, but in the first cycle, the ir light is on, and on the second cycle,
the ir light is off (reads the ambient light).
 */
void proximity_timer_elapsed_cb(TIM_HandleTypeDef* htim) {
    if (!proximity_running || timer_handle == NULL || htim->Instance != timer_handle->Instance) return;

    // Only turn LEDs on during odd states (Reflected). Even states are Ambient (leave off).
    switch (pulse_state) {
        case CYCLE0_ON:  // pair PROX0 + PROX4
            HAL_GPIO_WritePin(PROX_PULSE_0_GPIO_Port, PROX_PULSE_0_Pin, GPIO_PIN_SET);
            break;
        case CYCLE1_ON:  // pair PROX1 + PROX5
            HAL_GPIO_WritePin(PROX_PULSE_1_GPIO_Port, PROX_PULSE_1_Pin, GPIO_PIN_SET);
            break;
        case CYCLE2_ON:  // pair PROX2 + PROX6
            HAL_GPIO_WritePin(PROX_PULSE_2_GPIO_Port, PROX_PULSE_2_Pin, GPIO_PIN_SET);
            break;
        case CYCLE3_ON:  // pair PROX3 + PROX7
            HAL_GPIO_WritePin(PROX_PULSE_3_GPIO_Port, PROX_PULSE_3_Pin, GPIO_PIN_SET);
            break;
        default:
            break;  // Ambient states (0, 2, 4, 6): Do nothing
    }
}

// Gets called 300µs after TIM2 has elapsed to turn off all ir lights.
void proximity_timer_channel1_disable_ir_cb(TIM_HandleTypeDef* htim) {
    if (!proximity_running || timer_handle == NULL) return;
    if (htim->Instance == timer_handle->Instance && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        proximity_ir_off();

        // Move to next state
        pulse_state = (pulse_state + 1) % 8;
    }
}

// Once the program has done all 16 readings, this gets called
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (adc_handle == NULL || hadc->Instance != adc_handle->Instance) return;
    if (!proximity_running || proximity_task_handle == NULL) return;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Notify the FreeRTOS task that 16 samples are ready in the DMA buffer
    vTaskNotifyGiveFromISR(proximity_task_handle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
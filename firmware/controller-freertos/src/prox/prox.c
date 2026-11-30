#include "prox.h"
#include "main.h"
#include "cmsis_os.h"

#include <math.h>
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


/* Normalised proximity, 0.0 (nothing in front) .. 1.0 (touching).
 *
 * This is a C port of the algorithm the Python API used to run on the raw values
 * (fripuck2/sensors/sensors.py): the raw reading drifts with ambient light and
 * supply voltage, so each sensor keeps a slowly adapting baseline and the output is
 * the deviation from it, clipped to [0, 1] and gamma-corrected. Doing it here means
 * the radio and the host both receive one wall-clock-normalised number per sensor
 * instead of having to reproduce the filter.
 *
 * The sample struct still carries the reflected/ambient values: they cost nothing,
 * they are what you want when debugging a sensor.
 */
#define PROX_FULL_SCALE 3500.0f
#define PROX_DEADBAND 40.0f
#define PROX_GAMMA 0.5f
#define PROX_GATE 150.0f
#define PROX_FALL_RATE 0.05f         // baseline follows the signal down
#define PROX_RISE_RATE 0.002f        // baseline creeps up when nothing is near
#define PROX_RISE_RATE_GATED 0.0002f // ... and much slower when something is near

/** Last normalised values (debug: watch these in the debugger). */
float last_normalized[8];

static bool prox_baseline_valid = false;
static float prox_baseline[8];

/** @brief Resets the adaptive baseline (module start/stop). */
static void proximity_normalizer_reset(void) {
    prox_baseline_valid = false;
    for (int i = 0; i < 8; i++) prox_baseline[i] = 0.0f;
}

/**
 * @brief Converts one raw sample into eight 0..1 values (see the block comment).
 * @param ambient  Ambient values, index 0..7.
 * @param reflected Reflected values, index 0..7.
 * @param out      Normalised output, index 0..7.
 */
static void proximity_normalize(const uint16_t ambient[8], const uint16_t reflected[8], float out[8]) {
    for (int i = 0; i < 8; i++) {
        // Grows as an object gets closer: the reflected light lowers the voltage.
        float raw = (float)ambient[i] - (float)reflected[i];

        if (!prox_baseline_valid) {
            prox_baseline[i] = raw;
        } else {
            float err = raw - prox_baseline[i];
            float rate = (err < 0.0f) ? PROX_FALL_RATE : (err < PROX_GATE ? PROX_RISE_RATE : PROX_RISE_RATE_GATED);
            prox_baseline[i] += rate * err;
        }

        float delta = raw - prox_baseline[i];
        float x = (delta - PROX_DEADBAND) / (PROX_FULL_SCALE - PROX_DEADBAND);
        if (x < 0.0f) x = 0.0f;
        if (x > 1.0f) x = 1.0f;
        // x^0.5 without pulling in powf.
        out[i] = sqrtf(x);
    }
    prox_baseline_valid = true;
}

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
    // Rank of each sensor's reflected and ambient conversion inside adc_buffer.
    // Ranks are ordered CH12/CH9, CH13/CH8, CH14/CH10, CH15/CH11, each pair read
    // once with the IR off (ambient) then on (reflected). Same mapping as the
    // legacy firmware (sensors/proximity.c there).
    static const struct {
        uint8_t reflected;
        uint8_t ambient;
    } rank_map[8] = {{2, 0}, {6, 4}, {10, 8}, {14, 12}, {3, 1}, {7, 5}, {11, 9}, {15, 13}};

    while (1) {
        // Block indefinitely until the ADC DMA interrupt wakes this task
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!proximity_running) continue;

        ns(ProximityData_t)* p = &proximity_buffer[write_pointer % MAX_PROXIMITY_SAMPLES];

        osMutexAcquire(prox_data_mutex, osWaitForever);

        uint16_t amb[8];
        uint16_t ref[8];
        for (int i = 0; i < 8; i++) {
            ref[i] = adc_buffer[rank_map[i].reflected];
            amb[i] = adc_buffer[rank_map[i].ambient];
        }

        // Raw values: one array per unit of the struct, in sensor order.
        const uint16_t* reflected = &p->proximity.a0;
        const uint16_t* ambient = &p->ambient_light.a0;
        for (int i = 0; i < 8; i++) {
            ((uint16_t*)reflected)[i] = ref[i];
            ((uint16_t*)ambient)[i] = amb[i];
        }

        // Normalised values (0 = far, 1 = touching). See proximity_normalize().
        proximity_normalize(amb, ref, last_normalized);
        float* normalized = &p->normalized.a0;
        for (int i = 0; i < 8; i++) normalized[i] = last_normalized[i];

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
    proximity_normalizer_reset();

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
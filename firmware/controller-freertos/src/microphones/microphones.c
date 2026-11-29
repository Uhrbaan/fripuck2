#include "microphones.h"
#include "core/pdm2pcm.h"
#include "mic_processing.h"
#include "cmsis_os2.h"
#include "telemetry/telemetry.h"
#include <string.h>
#include "compression.h"

void OnAudioFrameReady(const uint8_t* raw_bytes, const int16_t* pcm_samples, int channel);

osThreadId_t xAudioTaskHandle = NULL;
microphones_frame_cb_t user_mic_frame_cb = OnAudioFrameReady;

extern uint16_t I2S_DMA_Buffer[256];
extern uint16_t SPI_DMA_Buffer[256];

static I2S_HandleTypeDef* i2s2_handle = NULL;
static SPI_HandleTypeDef* spi3_handle = NULL;
static TIM_HandleTypeDef* tim9_handle = NULL;

static AudioFrame_t audio_ring_buffer[AUDIO_BUFFER_FRAMES];
static uint32_t audio_write_ptr = 0;
static uint32_t audio_read_ptr = 0;
static osMutexId_t audio_mutex;

volatile bool microphones_running = false;
static bool audio_sensor_registered = false;
static telemetry_sensor_id audio_sensor_id = 0;

/* Bitmask of enabled channels (bit i == enum mic_channel i). */
static volatile uint32_t enabled_channels_mask = 0;

uint32_t mic_channels_running(void) { return enabled_channels_mask; }

bool mic_channel_enable(enum mic_channel channel) {
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return false;
    enabled_channels_mask |= (1U << channel);
    return true;
}

void mic_channel_disable(enum mic_channel channel) {
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return;
    enabled_channels_mask &= ~(1U << channel);
}

volatile uint32_t audio_frames_dropped = 0;

/* Persistent IMA ADPCM encoder state (use an array of 4 states if encoding all 4 mics). */
static adpcm_state_t adpcm_encoder_state;

/* The capture task is created with this priority. It must stay the highest one in
 * the system: it drains the I2S/SPI DMA buffers every millisecond. */
static const osThreadAttr_t audio_task_attributes = {
    .name = "MicProcTask",
    .stack_size = 1024 * 3,
    .priority = (osPriority_t)osPriorityRealtime,
};

/** @brief Phone-call style capture buffer used by the debugger to inspect a full second of audio. */
#define CAP_SAMPLES 16000
int16_t cap_buf[CAP_SAMPLES];
volatile uint32_t cap_pos = 0;

static void audio_ring_clear(void) {
    osMutexAcquire(audio_mutex, osWaitForever);
    audio_read_ptr = 0;
    audio_write_ptr = 0;
    memset(audio_ring_buffer, 0, sizeof(audio_ring_buffer));
    osMutexRelease(audio_mutex);
}

int microphones_init(I2S_HandleTypeDef* hi2s2, SPI_HandleTypeDef* hspi3, TIM_HandleTypeDef* htim9) {
    if (hi2s2 == NULL || hspi3 == NULL || htim9 == NULL) return HAL_ERROR;

    i2s2_handle = hi2s2;
    spi3_handle = hspi3;
    tim9_handle = htim9;

    __HAL_RCC_CRC_CLK_ENABLE();
    MX_PDM2PCM_Init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    // Create a mutex so we can't read/modify the data while it is being updated
    if (audio_mutex == NULL) {
        static const osMutexAttr_t audio_mutex_attr = {"audio_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL,
                                                       0};
        audio_mutex = osMutexNew(&audio_mutex_attr);
        if (audio_mutex == NULL) return HAL_ERROR;
    }

    adpcm_init(&adpcm_encoder_state);

    return HAL_OK;
}

int microphones_start(void) {
    if (microphones_running) return HAL_OK;  // idempotent
    if (i2s2_handle == NULL || spi3_handle == NULL || tim9_handle == NULL || audio_mutex == NULL) return HAL_ERROR;
    /* Reset predictor state on stream start/restart */
    adpcm_init(&adpcm_encoder_state);
    cap_pos = 0;
    audio_ring_clear();

    if (xAudioTaskHandle == NULL) {
        xAudioTaskHandle = osThreadNew((osThreadFunc_t)AudioProcessingTask, user_mic_frame_cb, &audio_task_attributes);
        if (xAudioTaskHandle == NULL) return HAL_ERROR;
    }

    int err = register_sensor(&audio_sensor_id, 10.0, 0.5,
                              (struct sensor_fb_data){
                                  .align = 2,
                                  .elem_size = sizeof(AudioFrame_t),
                                  .max_elem = AUDIO_BUFFER_FRAMES,
                                  .data_mutex_id = audio_mutex,
                                  .buffer = audio_ring_buffer,
                                  .read_pointer = &audio_read_ptr,
                                  .write_pointer = &audio_write_ptr,
                                  .id = SENSOR_ID_AUDIO,
                              });
    if (err != HAL_OK) {
        vTaskDelete(xAudioTaskHandle);
        xAudioTaskHandle = NULL;
        return HAL_ERROR;
    }
    audio_sensor_registered = true;

    // Start the hardware last so no interrupt can fire while the module state is
    // still being set up.
    microphones_running = true;

    err = HAL_TIM_PWM_Start(tim9_handle, TIM_CHANNEL_2);
    if (err == HAL_OK) err = HAL_I2S_Receive_DMA(i2s2_handle, I2S_DMA_Buffer, 256 / 2);
    if (err == HAL_OK) err = HAL_SPI_Receive_DMA(spi3_handle, (uint8_t*)SPI_DMA_Buffer, 256);
    if (err != HAL_OK) {
        microphones_stop();
        return err;
    }

    return HAL_OK;
}

void microphones_stop(void) {
    microphones_running = false;
    enabled_channels_mask = 0;

    if (i2s2_handle != NULL) HAL_I2S_DMAStop(i2s2_handle);
    if (spi3_handle != NULL) HAL_SPI_DMAStop(spi3_handle);
    if (tim9_handle != NULL) HAL_TIM_PWM_Stop(tim9_handle, TIM_CHANNEL_2);

    if (xAudioTaskHandle != NULL) {
        // Make sure the task is not holding the data mutex when it is terminated,
        // otherwise the mutex would stay locked forever.
        if (audio_mutex != NULL) osMutexAcquire(audio_mutex, osWaitForever);
        vTaskDelete(xAudioTaskHandle);
        xAudioTaskHandle = NULL;
        if (audio_mutex != NULL) osMutexRelease(audio_mutex);
    }

    if (audio_sensor_registered) {
        unregister_sensor(audio_sensor_id);
        audio_sensor_registered = false;
    }

    // The ring buffer is reset so a restart never replays stale audio to the user.
    if (audio_mutex != NULL) audio_ring_clear();
}

/**
 * @brief Compresses a 160-sample (10 ms) PCM frame into an 84-byte IMA ADPCM block and pushes it to the ring buffer.
 * @param channel Microphone channel the frame belongs to (enum mic_channel). Disabled channels are skipped.
 */
void OnAudioFrameReady(const uint8_t* raw_bytes, const int16_t* pcm_samples, int channel) {
    (void)raw_bytes;
    if (!microphones_running || audio_mutex == NULL) return;
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return;
    // Skip channels that are disabled (see mic_channel_enable()).
    if ((enabled_channels_mask & (1U << channel)) == 0) return;

    const uint32_t capture_ms = HAL_GetTick() - AUDIO_FRAME_PERIOD_MS;

    if (channel == MIC_CHANNEL_RIGHT && cap_pos + AUDIO_FRAME_SAMPLES <= CAP_SAMPLES) {
        memcpy(&cap_buf[cap_pos], pcm_samples, AUDIO_FRAME_SAMPLES * sizeof(int16_t));
        cap_pos += AUDIO_FRAME_SAMPLES;
    }

    /* Encode into a local stack buffer first so we never hold the mutex during encoding,
       and so encoder state stays continuous even if the ring buffer is full. */
    uint8_t encoded_buf[ADPCM_FRAME_BYTES];
    size_t encoded_bytes = adpcm_encode_block(&adpcm_encoder_state, pcm_samples, AUDIO_FRAME_SAMPLES, encoded_buf);
    if (encoded_bytes == 0) return;

    /* Wait up to 2 ms (2 ticks) instead of 0 so TelemetryTask never causes a dropped frame */
    if (osMutexAcquire(audio_mutex, 2) != osOK) {
        audio_frames_dropped++;
        return;
    }

    uint32_t next_write = (audio_write_ptr + 1) % AUDIO_BUFFER_FRAMES;

    if (next_write == audio_read_ptr) { /* Ring full: overwrite the oldest frame */
        audio_read_ptr = (audio_read_ptr + 1) % AUDIO_BUFFER_FRAMES;
        audio_frames_dropped++;
    }

    AudioFrame_t* frame = &audio_ring_buffer[audio_write_ptr];
    memset(frame->data, 0, sizeof(frame->data));
    memcpy(frame->data, encoded_buf, encoded_bytes);

    frame->capture_ms = capture_ms;
    frame->metadata.length = (uint16_t)encoded_bytes;
    frame->metadata.sample_count = AUDIO_FRAME_SAMPLES;
    frame->metadata.timestamp_offset = 0;
    frame->metadata.offset = 0;
    frame->metadata.channels = (channel == MIC_CHANNEL_RIGHT)   ? FripuckProtocol_Sensors_AudioChannel_Right
                               : (channel == MIC_CHANNEL_LEFT)  ? FripuckProtocol_Sensors_AudioChannel_Left
                               : (channel == MIC_CHANNEL_FRONT) ? FripuckProtocol_Sensors_AudioChannel_Front
                                                                : FripuckProtocol_Sensors_AudioChannel_Back;

    audio_write_ptr = next_write;

    osMutexRelease(audio_mutex);
}

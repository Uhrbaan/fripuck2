#include "microphones.h"
#include "core/pdm2pcm.h"
#include "mic_processing.h"
#include "cmsis_os2.h"
#include "telemetry/telemetry.h"
#include <string.h>
#include "compression.h"

void OnAudioFrameReady(const uint8_t* raw_bytes, const int16_t* pcm_samples);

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

volatile uint32_t audio_frames_dropped = 0;

/* Persistent IMA ADPCM encoder state (use an array of 4 states if encoding all 4 mics). */
static adpcm_state_t adpcm_encoder_state;

int microphones_init(I2S_HandleTypeDef* hi2s2, SPI_HandleTypeDef* hspi3, TIM_HandleTypeDef* htim9) {
    i2s2_handle = hi2s2;
    spi3_handle = hspi3;
    tim9_handle = htim9;

    __HAL_RCC_CRC_CLK_ENABLE();
    MX_PDM2PCM_Init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const osMutexAttr_t audio_mutex_attr = {"audio_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL, 0};
    audio_mutex = osMutexNew(&audio_mutex_attr);
    if (audio_mutex == NULL) return -1;

    adpcm_init(&adpcm_encoder_state);

    register_sensor(NULL, 10.0, 0.5,
                    (struct sensor_fb_data){.align = 2,
                                            .elem_size = sizeof(AudioFrame_t),
                                            .max_elem = AUDIO_BUFFER_FRAMES,
                                            .data_mutex_id = audio_mutex,
                                            .buffer = audio_ring_buffer,
                                            .read_pointer = &audio_read_ptr,
                                            .write_pointer = &audio_write_ptr,
                                            .id = SENSOR_ID_AUDIO});

    return HAL_OK;
}

int microphones_start(void) {
    /* Reset predictor state on stream start/restart */
    adpcm_init(&adpcm_encoder_state);

    if (xAudioTaskHandle == NULL) {
        const osThreadAttr_t task_attributes = {
            .name = "MicProcTask",
            .stack_size = 1024 * 3,
            .priority = (osPriority_t)osPriorityRealtime,
        };
        xAudioTaskHandle = osThreadNew((osThreadFunc_t)AudioProcessingTask, user_mic_frame_cb, &task_attributes);

        if (xAudioTaskHandle == NULL) return -1;
    }

    int err = HAL_OK;
    err = HAL_TIM_PWM_Start(tim9_handle, TIM_CHANNEL_2);
    if (err != HAL_OK) return err;

    err = HAL_I2S_Receive_DMA(i2s2_handle, I2S_DMA_Buffer, 256 / 2);
    if (err != HAL_OK) return err;

    err = HAL_SPI_Receive_DMA(spi3_handle, (uint8_t*)SPI_DMA_Buffer, 256);
    if (err != HAL_OK) return err;

    return HAL_OK;
}

void microphones_stop(void) {
    HAL_I2S_DMAStop(i2s2_handle);
    HAL_SPI_DMAStop(spi3_handle);
    HAL_TIM_PWM_Stop(tim9_handle, TIM_CHANNEL_2);

    if (xAudioTaskHandle != NULL) {
        osThreadTerminate(xAudioTaskHandle);
        xAudioTaskHandle = NULL;
    }
}

extern volatile uint32_t dbg_frames;

#define CAP_SAMPLES 16000
int16_t cap_buf[CAP_SAMPLES];
volatile uint32_t cap_pos = 0;

/**
 * @brief Compresses a 160-sample (10 ms) PCM frame into an 84-byte IMA ADPCM block and pushes it to the ring buffer.
 */
void OnAudioFrameReady(const uint8_t* raw_bytes, const int16_t* pcm_samples) {
    dbg_frames++;
    (void)raw_bytes;
    const uint32_t capture_ms = HAL_GetTick() - AUDIO_FRAME_PERIOD_MS;

    if (cap_pos + AUDIO_FRAME_SAMPLES <= CAP_SAMPLES) {
        memcpy(&cap_buf[cap_pos], pcm_samples, AUDIO_FRAME_SAMPLES * sizeof(int16_t));
        cap_pos += AUDIO_FRAME_SAMPLES;
    }

    /* Encode into a local stack buffer first so we never hold the mutex during encoding,
       and so encoder state stays continuous even if the ring buffer is full. */
    uint8_t encoded_buf[ADPCM_FRAME_BYTES];
    size_t encoded_bytes = adpcm_encode_block(&adpcm_encoder_state, pcm_samples, AUDIO_FRAME_SAMPLES, encoded_buf);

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
    memcpy(frame->data, encoded_buf, encoded_bytes);

    frame->capture_ms = capture_ms;
    frame->metadata.length = (uint32_t)encoded_bytes;
    frame->metadata.sample_count = AUDIO_FRAME_SAMPLES;
    frame->metadata.timestamp_offset = 0;
    frame->metadata.offset = 0;
    frame->metadata.channels = FripuckProtocol_Sensors_AudioChannel_Right;

    audio_write_ptr = next_write;

    osMutexRelease(audio_mutex);
}
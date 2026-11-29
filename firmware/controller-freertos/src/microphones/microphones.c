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

volatile bool microphones_running = false;
static bool audio_sensor_registered = false;
static telemetry_sensor_id audio_sensor_id = 0;

/* Bitmask of enabled channels (bit i == enum mic_channel i). */
static volatile uint32_t enabled_channels_mask = 0;

volatile uint32_t audio_frames_dropped[MIC_CHANNEL_COUNT] = {0};

/**
 * One independent stream per microphone. Every channel has its own ring buffer,
 * ADPCM encoder state and telemetry registration, so its frames are decoded and
 * timestamped on their own (a dropped frame of one channel never corrupts the
 * predictor of another).
 */
struct mic_stream {
    const char* name;
    FripuckProtocol_Sensors_AudioChannel_enum_t flatbuffer_channel;  // AudioMetadata.channels
    AudioFrame_t buffer[AUDIO_BUFFER_FRAMES];
    uint32_t read_ptr;
    uint32_t write_ptr;
    osMutexId_t mutex;
    adpcm_state_t encoder;
    bool sensor_registered;
};

static struct mic_stream streams[MIC_CHANNEL_COUNT] = {
    {.name = "right", .flatbuffer_channel = FripuckProtocol_Sensors_AudioChannel_Right},
    {.name = "left", .flatbuffer_channel = FripuckProtocol_Sensors_AudioChannel_Left},
    {.name = "front", .flatbuffer_channel = FripuckProtocol_Sensors_AudioChannel_Front},
    {.name = "back", .flatbuffer_channel = FripuckProtocol_Sensors_AudioChannel_Back},
};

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

/** @brief Drops the frames of one channel's ring buffer (called with the mutex held). */
static void stream_ring_clear(struct mic_stream* s) {
    s->read_ptr = 0;
    s->write_ptr = 0;
    memset(s->buffer, 0, sizeof(s->buffer));
}

/** @brief Brings one channel online: creates its mutex and resets its ring buffer/encoder. */
static int stream_open(struct mic_stream* s) {
    if (s->mutex == NULL) {
        static const osMutexAttr_t mutex_attr = {"audio_data_mutex", osMutexRecursive | osMutexPrioInherit, NULL, 0};
        s->mutex = osMutexNew(&mutex_attr);
        if (s->mutex == NULL) return HAL_ERROR;
    }

    osMutexAcquire(s->mutex, osWaitForever);
    stream_ring_clear(s);
    osMutexRelease(s->mutex);
    adpcm_init(&s->encoder);

    s->sensor_registered = true;
    return HAL_OK;
}

static void stream_close(struct mic_stream* s) {
    s->sensor_registered = false;
    if (s->mutex != NULL) {
        osMutexAcquire(s->mutex, osWaitForever);
        stream_ring_clear(s);
        osMutexRelease(s->mutex);
    }
}

uint32_t mic_channel_count(void) { return MIC_CHANNEL_COUNT; }

bool mic_channel_active(enum mic_channel channel) {
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return false;
    return streams[channel].sensor_registered;
}

bool mic_channel_view(enum mic_channel channel, struct mic_pack_view* view) {
    if (view == NULL || !mic_channel_active(channel)) return false;
    struct mic_stream* s = &streams[channel];
    view->mutex = s->mutex;
    view->buffer = s->buffer;
    view->read_pointer = &s->read_ptr;
    view->write_pointer = &s->write_ptr;
    view->max_elem = AUDIO_BUFFER_FRAMES;
    view->flatbuffer_channel = s->flatbuffer_channel;
    return true;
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

    for (int i = 0; i < MIC_CHANNEL_COUNT; i++) {
        adpcm_init(&streams[i].encoder);
    }

    return HAL_OK;
}

int microphones_start(void) {
    if (microphones_running) return HAL_OK;  // idempotent
    if (i2s2_handle == NULL || spi3_handle == NULL || tim9_handle == NULL) return HAL_ERROR;

    /* Reset predictor state on stream start/restart */
    for (int i = 0; i < MIC_CHANNEL_COUNT; i++) {
        adpcm_init(&streams[i].encoder);
        if (streams[i].mutex != NULL) {
            osMutexAcquire(streams[i].mutex, osWaitForever);
            stream_ring_clear(&streams[i]);
            osMutexRelease(streams[i].mutex);
        }
    }
    cap_pos = 0;

    if (xAudioTaskHandle == NULL) {
        xAudioTaskHandle = osThreadNew((osThreadFunc_t)AudioProcessingTask, user_mic_frame_cb, &audio_task_attributes);
        if (xAudioTaskHandle == NULL) return HAL_ERROR;
    }

    // Start the hardware last so no interrupt can fire while the module state is
    // still being set up.
    microphones_running = true;

    int err = HAL_TIM_PWM_Start(tim9_handle, TIM_CHANNEL_2);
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

    if (i2s2_handle != NULL) HAL_I2S_DMAStop(i2s2_handle);
    if (spi3_handle != NULL) HAL_SPI_DMAStop(spi3_handle);
    if (tim9_handle != NULL) HAL_TIM_PWM_Stop(tim9_handle, TIM_CHANNEL_2);

    if (xAudioTaskHandle != NULL) {
        // The task never holds a stream mutex for long, but take them all to be
        // sure none stays locked by a deleted task.
        for (int i = 0; i < MIC_CHANNEL_COUNT; i++) {
            if (streams[i].mutex != NULL) osMutexAcquire(streams[i].mutex, osWaitForever);
        }
        vTaskDelete(xAudioTaskHandle);
        xAudioTaskHandle = NULL;
        for (int i = 0; i < MIC_CHANNEL_COUNT; i++) {
            if (streams[i].mutex != NULL) osMutexRelease(streams[i].mutex);
        }
    }

    // Channels are intentionally left open (mutex + buffer) so a restart can
    // re-enable them without reallocating; their rings were cleared above.
}

bool microphones_open_channel(enum mic_channel channel) {
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return false;
    return stream_open(&streams[channel]) == HAL_OK;
}

void microphones_close_channel(enum mic_channel channel) {
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return;
    stream_close(&streams[channel]);
}

int microphones_start_audio_stream(void) {
    // One telemetry sensor covers all channels: the packer walks them itself.
    if (audio_sensor_registered) return HAL_OK;

    int err = register_sensor(&audio_sensor_id, 10.0, 0.5,
                              (struct sensor_fb_data){
                                  .align = 2,
                                  .elem_size = sizeof(AudioFrame_t),
                                  .max_elem = 0,  // unused: the audio packer walks per-channel buffers
                                  .data_mutex_id = NULL,
                                  .buffer = NULL,
                                  .read_pointer = NULL,
                                  .write_pointer = NULL,
                                  .id = SENSOR_ID_AUDIO,
                              });
    if (err != HAL_OK) return HAL_ERROR;
    audio_sensor_registered = true;
    return HAL_OK;
}

void microphones_stop_audio_stream(void) {
    if (audio_sensor_registered) {
        unregister_sensor(audio_sensor_id);
        audio_sensor_registered = false;
    }
}

/**
 * @brief Compresses a 160-sample (10 ms) PCM frame into an 84-byte IMA ADPCM block and pushes it to the ring buffer.
 * @param channel Microphone channel the frame belongs to (enum mic_channel). Disabled channels are skipped.
 */
void OnAudioFrameReady(const uint8_t* raw_bytes, const int16_t* pcm_samples, int channel) {
    (void)raw_bytes;
    if (!microphones_running) return;
    if (channel < 0 || channel >= MIC_CHANNEL_COUNT) return;
    // Skip channels that are disabled (see mic_channel_enable()).
    if ((enabled_channels_mask & (1U << channel)) == 0) return;

    struct mic_stream* s = &streams[channel];
    if (!s->sensor_registered || s->mutex == NULL) return;

    const uint32_t capture_ms = HAL_GetTick() - AUDIO_FRAME_PERIOD_MS;

    if (channel == MIC_CHANNEL_RIGHT && cap_pos + AUDIO_FRAME_SAMPLES <= CAP_SAMPLES) {
        memcpy(&cap_buf[cap_pos], pcm_samples, AUDIO_FRAME_SAMPLES * sizeof(int16_t));
        cap_pos += AUDIO_FRAME_SAMPLES;
    }

    /* Encode into a local stack buffer first so we never hold the mutex during encoding,
       and so the encoder state stays continuous even if the ring buffer is full. */
    uint8_t encoded_buf[ADPCM_FRAME_BYTES];
    size_t encoded_bytes = adpcm_encode_block(&s->encoder, pcm_samples, AUDIO_FRAME_SAMPLES, encoded_buf);
    if (encoded_bytes == 0) return;

    /* Wait up to 2 ms (2 ticks) instead of 0 so TelemetryTask never causes a dropped frame */
    if (osMutexAcquire(s->mutex, 2) != osOK) {
        audio_frames_dropped[channel]++;
        return;
    }

    uint32_t next_write = (s->write_ptr + 1) % AUDIO_BUFFER_FRAMES;

    if (next_write == s->read_ptr) { /* Ring full: drop the oldest frame */
        s->read_ptr = (s->read_ptr + 1) % AUDIO_BUFFER_FRAMES;
        audio_frames_dropped[channel]++;
    }

    AudioFrame_t* frame = &s->buffer[s->write_ptr];
    memset(frame->data, 0, sizeof(frame->data));
    memcpy(frame->data, encoded_buf, encoded_bytes);

    frame->capture_ms = capture_ms;
    frame->metadata.length = (uint16_t)encoded_bytes;
    frame->metadata.sample_count = AUDIO_FRAME_SAMPLES;
    frame->metadata.timestamp_offset = 0;
    frame->metadata.offset = 0;
    frame->metadata.channels = s->flatbuffer_channel;

    s->write_ptr = next_write;

    osMutexRelease(s->mutex);
}

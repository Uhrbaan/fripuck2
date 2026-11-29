/**
 * Sensors produce data which must pass through the telemetry service to be packaged as flatbuffers and sent over SPI.
 * To do so, sensors must first register to the telemetry service, with references to their internal read/write
 * counters. These are used to measure how much data is available to package.
 *
 * Then, in a loop:
 * 1. A sensor is picked according to base_priority + age
 * 2. The maximum available data from that sensor up to `limit` is packaged into a FB
 * 3. If no data remains, age is reset TODO: decide if only remove age partialy if *some* data remains
 * 4. If there is space left and is within time budget, package another sensor.
 * 5. Finalize FB packet and send
 * 6. repeat.
 */

#include <stm32f4xx_hal.h>
#include "stm32f4xx_hal_conf.h"

#include <stdio.h>

#include <flatcc/flatcc.h>
#include <sensors_builder.h>

#include "telemetry.h"
#include "spi_conf.h"
#include "leds/leds.h"
#include "microphones/microphones.h"
#include "selector/selector.h"

#include "fb_custom_emitter.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Sensors, x)

/**
 * Append the selected frames of a struct ring buffer to a FlatBuffers vector and
 * attach it to its SensorBatch field. All sensor buffers share this ring-buffer
 * layout, so TOF/proximity/ground/IMU differ only by their generated type name.
 *
 * TYPE  FlatBuffers struct name without the namespace, e.g. ProximityData
 * FIELD SensorBatch field name, e.g. proximity
 */
#define PACK_STRUCT_RING_BUFFER(TYPE, FIELD)                                                \
    do {                                                                                    \
        const ns(TYPE##_t)* src = (const ns(TYPE##_t)*)fb_data->buffer;                     \
        ns(TYPE##_vec_start)(builder);                                                      \
        if (start_idx < end_idx) {                                                          \
            ns(TYPE##_vec_append)(builder, &src[start_idx], end_idx - start_idx);           \
        } else { /* Wrapped: data is split across the array boundary */                     \
            ns(TYPE##_vec_append)(builder, &src[start_idx], fb_data->max_elem - start_idx); \
            if (end_idx > 0) {                                                              \
                ns(TYPE##_vec_append)(builder, &src[0], end_idx);                           \
            }                                                                               \
        }                                                                                   \
        ns(SensorBatch_##FIELD##_add)(builder, ns(TYPE##_vec_end)(builder));                \
    } while (0)

/* Audio travels as one logical sensor: every enabled channel is packed into the
 * same packet, each channel's frames in its own SensorBatch audio_channel_* blob,
 * plus one shared audio_metadata vector. It cannot use the generic per-sensor
 * macro: SensorBatch is a table and a field may only be written once per packet. */

/** @brief Appends the frames owned by `channel` to `blob_field`, filling the metadata vector. */
#define AUDIO_PACK_CHANNEL(blob_field, channel, n_frames)                                          \
    do {                                                                                           \
        ns(SensorBatch_##blob_field##_start)(builder);                                             \
        uint32_t blob_offset = 0;                                                                  \
        for (uint32_t k = 0; k < (n_frames); k++) {                                                \
            if (owners[k] != (channel)) continue;                                                  \
            AudioFrame_t* frame = (AudioFrame_t*)frames[k];                                        \
            flatbuffers_uint8_vec_append(builder, frame->data, frame->metadata.length);            \
            frame->metadata.offset = blob_offset;                                                  \
            blob_offset += frame->metadata.length;                                                 \
        }                                                                                          \
        ns(SensorBatch_##blob_field##_end)(builder);                                               \
    } while (0)

/**
 * Packs the audio sensor: one packet carries every enabled microphone channel.
 *
 * MAX_AUDIO_BYTES_PER_PACKET caps what audio takes from a packet, so the other
 * sensors always keep their share. The audio sensor has no ring buffer of its own
 * (fb_data->buffer == NULL): it walks the per-channel buffers of the microphones
 * module round-robin and advances their read pointers.
 */
void pack_audio(flatcc_builder_t* builder, struct sensor_fb_data* fb_data, int32_t budget, uint32_t* bytes_written,
                uint64_t base_timestamp) {
    (void)fb_data;
    const int32_t available_budget = (budget < MAX_AUDIO_BYTES_PER_PACKET) ? budget : MAX_AUDIO_BYTES_PER_PACKET;
    *bytes_written = 0;

    // Take every active channel: lock it and remember where its frames start.
    struct mic_pack_view views[MIC_CHANNEL_COUNT];
    uint32_t start_read[MIC_CHANNEL_COUNT] = {0};
    uint32_t remaining[MIC_CHANNEL_COUNT] = {0};
    uint32_t channels = 0;

    for (uint32_t ch = 0; ch < mic_channel_count(); ch++) {
        struct mic_pack_view v;
        if (!mic_channel_view((enum mic_channel)ch, &v)) continue;
        if (osMutexAcquire(v.mutex, osWaitForever) != osOK) continue;

        uint32_t rd = *v.read_pointer;
        uint32_t wr = *v.write_pointer;
        uint32_t avail = (wr >= rd) ? (wr - rd) : (v.max_elem - rd + wr);
        if (avail == 0) {
            osMutexRelease(v.mutex);
            continue;
        }

        views[channels] = v;
        start_read[channels] = rd;
        remaining[channels] = avail;
        channels++;
    }

    if (channels == 0) {
        return;
    }

    // Round-robin collection keeps the channels in step: one frame of each, repeat.
    const AudioFrame_t* frames[MAX_AUDIO_FRAMES_PER_PACKET];
    int8_t owners[MAX_AUDIO_FRAMES_PER_PACKET];
    uint32_t taken[MIC_CHANNEL_COUNT] = {0};
    uint32_t count = 0;
    int32_t used = 0;

    bool progress = true;
    while (progress && count < MAX_AUDIO_FRAMES_PER_PACKET) {
        progress = false;
        for (uint32_t i = 0; i < channels && count < MAX_AUDIO_FRAMES_PER_PACKET; i++) {
            if (taken[i] >= remaining[i]) continue;
            uint32_t idx = (start_read[i] + taken[i]) % views[i].max_elem;
            const AudioFrame_t* frame = &views[i].buffer[idx];
            int32_t size = (int32_t)sizeof(ns(AudioMetadata_t)) + (int32_t)frame->metadata.length;
            if (used + size > available_budget) {
                progress = false;  // budget full: the rest goes in the next packet
                break;
            }
            frames[count] = frame;
            owners[count] = (int8_t)i;
            taken[i]++;
            used += size;
            count++;
            progress = true;
        }
        if (progress) {
            bool any_left = false;
            for (uint32_t i = 0; i < channels; i++) any_left |= taken[i] < remaining[i];
            progress = any_left;
        }
    }

    if (count == 0) {
        for (uint32_t i = 0; i < channels; i++) osMutexRelease(views[i].mutex);
        return;
    }

    // One blob per channel (empty ones are skipped), then the single metadata vector.
    const uint32_t n_frames = count;
    for (uint32_t i = 0; i < channels; i++) {
        bool has = false;
        for (uint32_t k = 0; k < n_frames; k++) has |= (owners[k] == (int8_t)i);
        if (!has) continue;
        switch (views[i].flatbuffer_channel) {
            case FripuckProtocol_Sensors_AudioChannel_Right:
                AUDIO_PACK_CHANNEL(audio_channel_right, (int8_t)i, n_frames);
                break;
            case FripuckProtocol_Sensors_AudioChannel_Left:
                AUDIO_PACK_CHANNEL(audio_channel_left, (int8_t)i, n_frames);
                break;
            case FripuckProtocol_Sensors_AudioChannel_Front:
                AUDIO_PACK_CHANNEL(audio_channel_front, (int8_t)i, n_frames);
                break;
            case FripuckProtocol_Sensors_AudioChannel_Back:
                AUDIO_PACK_CHANNEL(audio_channel_back, (int8_t)i, n_frames);
                break;
            default:
                break;
        }
    }

    ns(SensorBatch_audio_metadata_start)(builder);
    for (uint32_t k = 0; k < n_frames; k++) {
        // metadata.offset was filled in by the blob pass above.
        AudioFrame_t* frame = (AudioFrame_t*)frames[k];
        // Wrapping 32-bit subtraction: tick counters wrap after ~49 days, clamp to uint16.
        int64_t delta = (int64_t)(frame->capture_ms - (uint32_t)base_timestamp);
        if (delta < 0) delta = 0;  // base was chosen newer than this frame
        if (delta > 0xFFFF) delta = 0xFFFF;
        frame->metadata.timestamp_offset = (uint16_t)delta;
        ns(AudioMetadata_vec_push)(builder, &frame->metadata);
    }
    ns(SensorBatch_audio_metadata_end)(builder);

    // Commit: advance every channel by the frames we took.
    for (uint32_t i = 0; i < channels; i++) {
        *views[i].read_pointer = (start_read[i] + taken[i]) % views[i].max_elem;
        osMutexRelease(views[i].mutex);
    }

    *bytes_written = (uint32_t)used;
}

static flatcc_builder_t builder;

/**
 * @return 0 if failed to add vector to table, negative number else (represending the offset if I am not mistaken
 * (built from back))
 * FIXME: Description
 */
void pack_audio(flatcc_builder_t* builder, struct sensor_fb_data* fb_data, int32_t budget, uint32_t* bytes_written,
                uint64_t base_timestamp);

void generic_pack(flatcc_builder_t* builder, struct sensor_fb_data* fb_data, int32_t budget, uint32_t* bytes_written,
                  uint64_t base_timestamp) {
    *bytes_written = 0;

    // Audio has no ring buffer of its own: it walks the microphone channels.
    if (fb_data->id == SENSOR_ID_AUDIO) {
        pack_audio(builder, fb_data, budget, bytes_written, base_timestamp);
        return;
    }

    osMutexAcquire(fb_data->data_mutex_id, osWaitForever);

    uint32_t read_idx = *(fb_data->read_pointer);
    uint32_t write_idx = *(fb_data->write_pointer);

    uint32_t available_frames =
        (write_idx >= read_idx) ? (write_idx - read_idx) : (fb_data->max_elem - read_idx + write_idx);
    // Ensure sensor producers wrap write_pointer identically:
    // *write_pointer = (*write_pointer + 1) % fb_data->max_elem;

    uint32_t frames_to_pack = 0;
    while (frames_to_pack < available_frames && (*bytes_written + fb_data->elem_size) <= budget) {
        frames_to_pack++;
        *bytes_written += fb_data->elem_size;
    }

    if (frames_to_pack == 0) {
        osMutexRelease(fb_data->data_mutex_id);
        return;
    }

    uint32_t start_idx = read_idx % fb_data->max_elem;
    // One past the last packed element. Based on what we actually pack, not on write_idx.
    uint32_t end_idx = (read_idx + frames_to_pack) % fb_data->max_elem;

    switch (fb_data->id) {
        // base_timestamp
        case 0: {
            break;
        }
            // proximity
        case 1: {
            PACK_STRUCT_RING_BUFFER(ProximityData, proximity);
            break;
        }
            // ground
        case 2: {
            PACK_STRUCT_RING_BUFFER(GroundData, ground);
            break;
        }
            // tof
        case 3: {
            PACK_STRUCT_RING_BUFFER(TofData, tof);
            break;
        }
        // battery
        case 4: {
            break;
        }
        // encoder
        case 5: {
            PACK_STRUCT_RING_BUFFER(EncoderData, encoder);
            break;
        }
        // imu
        case 6: {
            PACK_STRUCT_RING_BUFFER(ImuData, imu);
            break;
        }
        // audio (ids 7..10) is packed by pack_audio() above, as one sensor.
        // video_blob
        case 11: {
            break;
        }
        // video_metadata
        case 12: {
            break;
        }

        default:
            break;
    }

    *(fb_data->read_pointer) = (read_idx + frames_to_pack) % fb_data->max_elem;

    osMutexRelease(fb_data->data_mutex_id);
    // Commit: these frames are now in the batch. Stale audio is useless, so we don't wait for a send ACK.
}

struct sensor_info {
    float priority;
    float age;
    float age_step;
    bool registered;  // slot in use; do NOT infer this from fb_data: the audio sensor has no ring buffer
    bool ended;       // FB doesn't allow modifying vectors after they are ended. We have to check for it and reset it.
    struct sensor_fb_data fb_data;
};

#define TELEMETRY_SENSOR_LIST_SIZE 16
struct sensor_info registered_sensors[TELEMETRY_SENSOR_LIST_SIZE] = {0};

/** @brief Number of frames waiting in a plain ring buffer sensor. */
static uint32_t ring_available(const struct sensor_fb_data* fb) {
    uint32_t rd = *(fb->read_pointer);
    uint32_t wr = *(fb->write_pointer);
    return (wr >= rd) ? (wr - rd) : (fb->max_elem - rd + wr);
}

/**
 * @brief True if a registered sensor has something to send in this packet.
 *
 * Audio is special: it has no ring buffer of its own and sends whichever of its
 * channels have data (pack_audio() does the locking, this is only a peek).
 */
static bool sensor_has_data(const struct sensor_info* s) {
    if (s->fb_data.id == SENSOR_ID_AUDIO) {
        for (uint32_t ch = 0; ch < mic_channel_count(); ch++) {
            struct mic_pack_view v;
            if (!mic_channel_view((enum mic_channel)ch, &v)) continue;
            if (osMutexAcquire(v.mutex, 0) != osOK) continue;
            struct sensor_fb_data shape = {.read_pointer = v.read_pointer,
                                           .write_pointer = v.write_pointer,
                                           .max_elem = v.max_elem};
            bool has = ring_available(&shape) > 0;
            osMutexRelease(v.mutex);
            if (has) return true;
        }
        return false;
    }

    // A plain sensor: peek at its counters without taking the mutex (the producer
    // only moves write_pointer, so a stale read can at worst skip one packet).
    return ring_available(&s->fb_data) > 0;
}

int register_sensor(telemetry_sensor_id* out, float priority, float age_step, struct sensor_fb_data fb_data) {
    int i = 0;
    for (; i < TELEMETRY_SENSOR_LIST_SIZE; i++) {
        if (!registered_sensors[i].registered) {
            registered_sensors[i].priority = priority;
            registered_sensors[i].age = 0.0;
            registered_sensors[i].age_step = age_step;
            registered_sensors[i].ended = false;
            registered_sensors[i].registered = true;
            registered_sensors[i].fb_data = fb_data;
            break;
        }
    }

    if (i == TELEMETRY_SENSOR_LIST_SIZE) {
        return HAL_ERROR;  // Error, did not find place to put the sensor in.
    }

    if (out != NULL) *out = i;
    return HAL_OK;
}

void unregister_sensor(telemetry_sensor_id id) { memset(&registered_sensors[id], 0, sizeof(struct sensor_info)); }

struct sensor_info* update_age_and_pick_sensor() {
    struct sensor_info* s = NULL;
    float best_priority = 0;

    int i = 0;
    for (; i < TELEMETRY_SENSOR_LIST_SIZE; i++) {
        registered_sensors[i].age += registered_sensors[i].age_step;  // update age
        float priority = registered_sensors[i].age + registered_sensors[i].priority;

        // Only in-use slots that were not already packed in this packet and that
        // actually have data to send (the audio sensor is not a ring buffer).
        if (priority > best_priority && registered_sensors[i].registered && !registered_sensors[i].ended &&
            sensor_has_data(&registered_sensors[i])) {
            best_priority = priority;
            s = &registered_sensors[i];
        }
    }

    return s;
}

void un_end_sensors() {
    for (int i = 0; i < TELEMETRY_SENSOR_LIST_SIZE; i++) {
        registered_sensors[i].ended = false;
    }
}

/// @brief Packs ready sensor readings into a flatbuffer packet
/// @param builder Reference to the FB builder
/// @param budget Allowed size budget in bytes (max allowed data to pack). The budget should be a little smaller than
/// the max space, since the space used can exceed the allowed budget by one packet (thus it should be at least
/// sizeof(your largest packet) smaller).
/// @return The remainder of the budget
int32_t pack_loop(flatcc_builder_t* builder, int32_t budget, uint64_t base_timestamp) {
    uint32_t start_time = HAL_GetTick();
    uint32_t elapsed_time = HAL_GetTick() - start_time;
    uint32_t sensors_packed = 0;

    for (; budget > 0 && elapsed_time < MAX_TELEMETRY_DELAY_MS;) {
        elapsed_time = HAL_GetTick() - start_time;

        struct sensor_info* s = update_age_and_pick_sensor();
        if (s == NULL) {
            if (sensors_packed > 0) break;  // got some data, don't wait for sensors that are not ready
            // nothing yet, brief wait, then give up
            osDelay(1);
            elapsed_time = HAL_GetTick() - start_time;
            if (elapsed_time >= MAX_TELEMETRY_DELAY_MS) break;  // truly nothing, send empty or skip
            continue;
        }
        uint32_t bytes_written = 0;
        generic_pack(builder, &s->fb_data, budget, &bytes_written, base_timestamp);
        budget -= bytes_written;

        // FIXME: smarter age adjustment
        s->age = 0;
        s->ended = true;

        sensors_packed++;
    }

    return budget;
}

osThreadId_t telemetryTaskHandle;
const osThreadAttr_t telemetryTask_attributes = {
    .name = "telemetryTask",
    .priority = (osPriority_t)osPriorityNormal,
    .stack_size = 4000,
};

void TelemetryTask(void* argument) {
    uint32_t budget = 1100;

    for (;;) {
        // 1. Check for silent allocation failures!
        // with-size should ensure it is size prefixed
        if (ns(SensorBatch_start_as_root)(&builder) != 0) {
            __BKPT(0);  // If this hits, your custom emitter is out of memory pages
        }

        uint32_t now = osKernelGetTickCount();
        uint32_t base = (now > 1000) ? now - 1000 : 0;  // 1 s of slack so no sample is older than the base
        ns(SensorBatch_base_timestamp_add)(&builder, (uint64_t)base);

        ns(SensorBatch_selector_add)(&builder, get_selector());

        int32_t budget_remainder = pack_loop(&builder, budget, (uint64_t)base);
        // int32_t budget_remainder = 500;
        ns(SensorBatch_end_as_root)(&builder);

        // 2. ALWAYS extract the buffer to flush the emitter's memory
        size_t final_size;
        void* buf = get_final_buffer(&builder, &final_size);

        // 3. Only send if we actually packed data
        if (buf != NULL) {
            if (final_size <= RADIO_MAX_PACKET_SIZE) {
                spi_radio_send((uint8_t*)buf, final_size);
            } else {
                __BKPT(0);  // Handle oversized packets
            }
        }

        flatcc_builder_reset(&builder);
        reset_emitter(&builder);
        un_end_sensors();

        // if there is not much data to send, wait a little. If budget is low, wait less
        uint32_t delay_ms = (budget_remainder > 100) ? MAX_TELEMETRY_DELAY_MS : 1;  // 1ms minimum breather
        uint32_t next = osKernelGetTickCount() + pdMS_TO_TICKS(delay_ms);
        osDelayUntil(next);

        // FIXME: ideally, the stm and esp chip would have a handshake through a gpio pin, but until all sensors are
        // implemented, I'm not sure I have free pins available.
    }
}

void telemetry_start_task(void* argument) {
    init_flatbuffers(&builder);
    telemetryTaskHandle = osThreadNew(TelemetryTask, NULL, &telemetryTask_attributes);
    if (telemetryTaskHandle == NULL) set_led(4, true);
}
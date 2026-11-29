/**
 * @file mic_processing.h
 * @brief DMA capture, PDM→PCM filtering and the realtime audio task.
 *
 * Internal to the `microphones` module: `microphones.c` creates the task and
 * provides the frame callback. Nothing outside the module should call this.
 */

#pragma once

/**
 * @brief Realtime task draining the I2S2 and SPI3 DMA buffers.
 *
 * Waits for the half/full DMA events of both streams, demuxes the four channels,
 * runs the PDM filter, accumulates 160 samples per channel (10 ms) and calls the
 * frame callback for each of them. Must run at the highest priority: it has about
 * 1 ms of budget per iteration.
 *
 * @param argument Frame callback, cast to `microphones_frame_cb_t`.
 */
void AudioProcessingTask(void* argument);

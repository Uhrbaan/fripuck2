/**
 * @file camera.h
 * @brief Camera capture task (skeleton).
 *
 * @warning The pixel path (DCMI → telemetry `video_blob`) is not finished. What is
 * implemented is the module lifecycle: the capture task, the pixel clock (TIM5 CH1)
 * and the DCMI snapshot mode. Enabling `MASK_CAMERA` starts it, disabling it stops it,
 * so the module behaves like every other one while the feature is being built.
 */

#ifndef CAMERA_H
#define CAMERA_H

/**
 * @brief Starts the camera capture task (idempotent).
 *
 * @return `HAL_OK` on success (or already running), `HAL_ERROR` if the task could not
 *         be created.
 * @note The DCMI peripheral must be initialised by the CubeMX `MX_DCMI_Init()`.
 */
int camera_start(void);

/**
 * @brief Stops the capture task and halts the pixel clock and DCMI capture.
 */
void camera_stop(void);

#endif

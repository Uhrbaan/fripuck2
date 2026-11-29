#ifndef CAMERA_H
#define CAMERA_H

/** @brief Starts the camera capture task (idempotent).
 *
 * SKELETON: the pixel path (DCMI -> telemetry video_blob) is not finished yet;
 * this only owns the capture task and its clock/DMA lifetime so the enable
 * mask can drive it like every other module.
 */
int camera_start(void);

/** @brief Stops the capture task and halts the pixel clock. */
void camera_stop(void);

#endif
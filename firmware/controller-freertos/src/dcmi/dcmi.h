/**
 * @file dcmi.h
 * @brief DCMI / camera bring-up probes.
 *
 * Helper routines used while bringing the camera interface up: counting edges on the
 * pixel clock, HSYNC and VSYNC lines, checking the sensor's I2C presence and toggling
 * the XCLK output. They are debugging aids, not part of the normal boot path.
 */

#pragma once

#include "stdint.h"

/**
 * @brief Reconfigures the camera pins as inputs and counts signal edges.
 *
 * Results land in the global `xclk_edges`, `pclk_edges`, `href_edges` and
 * `vsync_edges` counters (visible in the debugger).
 */
void cam_signal_probe(void);

/**
 * @brief Toggles the camera master clock (TIM5 CH1) to check that XCLK reaches the
 * sensor.
 */
void xclk_test(void);

/**
 * @brief Waits for the camera to answer on I2C, then scans the bus.
 *
 * Uses the bit-banged scanner from `i2c/scan.h`.
 */
void scan_when_alive(void);

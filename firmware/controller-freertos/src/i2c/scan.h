/**
 * @file scan.h
 * @brief Bit-banged I2C bus scanners used during bring-up.
 *
 * These helpers drive SCL/SDA (PB8/PB9) manually to probe the bus without the I2C
 * peripheral, which is handy when the peripheral itself is suspected to be stuck.
 * They are debugging aids: nothing in the normal boot path calls them.
 */

#pragma once

/**
 * @brief Scans the bus with the bit-banged master and records answering addresses.
 *
 * Results are published in the global `bb_found[]` / `bb_n` variables (inspect them
 * in the debugger), and a probe log is printed over serial.
 */
void bb_scan(void);

/**
 * @brief Same as bb_scan(), but only checks that addresses do not NACK.
 */
void bb_scan_noack(void);

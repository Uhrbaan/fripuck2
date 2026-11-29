/**
 * @file i2c.h
 * @brief Shared, thread-safe I2C1 access for the sensors.
 *
 * All devices on the e-puck2 share one I2C1 bus:
 *
 * | Address | Device |
 * |---|---|
 * | `0x29` (`0x52` 8-bit) | VL53L0X time-of-flight sensor |
 * | `0x60` (`0xC0`) | ground / cliff sensors |
 * | `0x68` (`0xD0`) | IMU (MPU-9250 or ICM-20948) |
 * | `0x21` | camera (OV7670) |
 *
 * The bus is protected by a recursive mutex so a module can perform several
 * transactions atomically (`tof.c` takes it before the whole VL53L0X transaction).
 * Every driver goes through the two helpers below rather than calling the HAL
 * directly, so the mutex is always held.
 *
 * `i2c_init()` also clocks the bus free ("unstick" sequence) before the first scan:
 * a sensor that was reset while the master was mid-transfer can leave SDA low.
 */

#ifndef I2C_H
#define I2C_H

#include <inttypes.h>
#include "stm32f4xx_hal.h"
#include <stm32f4xx_hal_i2c.h>

/* Boot-time bus scan is opt-in (see i2c.c and the I2C_SCAN_ON_BOOT build flag). */
#ifndef I2C_SCAN_ON_BOOT
/** Enables the boot-time bus scan (`-D I2C_SCAN_ON_BOOT=1`); off by default. */
#define I2C_SCAN_ON_BOOT 0
#endif

/**
 * @brief Initialises the shared bus layer: creates the mutex and unsticks the bus.
 *
 * The peripheral itself must already be initialised by the CubeMX `MX_I2C1_Init()`.
 *
 * @param hi2c I2C handle to use (the CubeMX `hi2c1`).
 * @return `0` on success, non-zero if the mutex could not be created.
 */
int i2c_init(I2C_HandleTypeDef* hi2c);

/**
 * @brief Reads one or more bytes from a device register (8-bit register address).
 *
 * Takes the bus mutex for the duration of the transfer. With `DEBUG` defined, a
 * failed transfer also runs the bus recovery sequence once.
 *
 * @param dev_addr 7-bit device address.
 * @param reg      Register address.
 * @param buffer   Destination buffer, at least @p len bytes.
 * @param len      Number of bytes to read.
 * @return `HAL_OK` on success, a HAL error code otherwise (timeout, NACK, ...).
 */
HAL_StatusTypeDef i2c_read_reg(uint8_t dev_addr, uint8_t reg, uint8_t* buffer, uint16_t len);

/**
 * @brief Writes one or more bytes to a device register (8-bit register address).
 *
 * Takes the bus mutex for the duration of the transfer.
 *
 * @param dev_addr 7-bit device address.
 * @param reg      Register address.
 * @param data     Bytes to write.
 * @param len      Number of bytes to write.
 * @return `HAL_OK` on success, a HAL error code otherwise.
 */
HAL_StatusTypeDef i2c_write_reg(uint8_t dev_addr, uint8_t reg, uint8_t* data, uint16_t len);

/**
 * @brief De-initialises, un-sticks and re-initialises the I2C peripheral.
 *
 * Use it after a bus error to bring the devices back; takes the bus mutex.
 *
 * @param hi2c I2C handle to reset.
 */
void i2c_reset(I2C_HandleTypeDef* hi2c);

#if I2C_SCAN_ON_BOOT
/**
 * @brief Scans the bus for responding devices (bring-up aid, disabled by default).
 *
 * Enable with `-D I2C_SCAN_ON_BOOT=1`. The result is informational only and never
 * affects boot.
 *
 * @param out_device_list Optional: receives a pointer to an internal list of 8-bit addresses.
 * @param out_device_num  Optional: receives the number of devices found.
 * @param hi2c            Handle to scan, defaults to the one given to `i2c_init()`.
 * @return `HAL_OK` if at least one device answered, `HAL_ERROR` on an empty bus.
 */
int i2c_scan_bus(uint8_t** out_device_list, uint8_t* out_device_num, I2C_HandleTypeDef* hi2c);
#endif

#endif

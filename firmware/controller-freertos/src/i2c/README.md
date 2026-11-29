# `i2c` — shared I2C1 bus

Every I2C device of the e-puck2 sits on **I2C1**, shared by three drivers:

| Driver | Device | Address (7-bit) |
|---|---|---|
| `tof` | VL53L0X distance sensor | `0x29` |
| `ground` | ground + cliff sensors | `0x60` |
| `imu` | MPU-9250 / ICM-20948 | `0x68` |
| `camera` | OV7670 (or PO sensors) | `0x21` |

The bus is accessed through a recursive mutex (`i2c_mutex`), because some drivers need
several transactions to be atomic with respect to each other (the VL53L0X ranging
sequence, the MPU-9250 register bursts).

`i2c_init()` does three things: create the mutex, run `i2c_bus_clear()` (clock SCL
until SDA is released, to recover from a sensor that reset mid-frame) and re-init the
HAL peripheral. The peripheral itself comes from the CubeMX `MX_I2C1_Init()`.

## Files

| File | Role |
|---|---|
| `i2c.c` | Mutex, bus recovery, `i2c_read_reg` / `i2c_write_reg`, error callback |
| `i2c.h` | Public API and the device address table |
| `scan.c` / `scan.h` | Bit-banged bus scanner, debugging only |

## Rules for new drivers

- Never call `HAL_I2C_*` directly: go through `i2c_read_reg()` / `i2c_write_reg()` so
  the mutex is taken. Use `osMutexAcquire(i2c_mutex, osWaitForever)` around a
  multi-transaction sequence (the mutex is recursive).
- A missing device must return `HAL_ERROR`, never block or halt: modules fail softly
  and are retried by the enable mask.
- Set `-D I2C_SCAN_ON_BOOT=1` in `platformio.ini` only while bringing a board up.

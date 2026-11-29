# `tof` — time-of-flight distance sensor

Drives the front VL53L0X laser ranger (I2C `0x29`) through ST's API (bundled in
`lib/vl53l0x`).

## Shape

- `tof_init(&hi2c1, TOF_HIGH_SPEED)` runs **at boot** and configures the sensor
  (SPAD calibration, reference calibration, timing budget, continuous ranging). If it
  fails, the module cannot be started later and `StartDefaultTask()` asserts.
- `tof_start()` / `tof_stop()` follow the common module lifecycle: telemetry sensor
  registration, ring buffer and task are created on start, released on stop.
- Samples go to telemetry under id 3 (`TofData`), one every ~20 ms at high speed.

## Files

| File | Role |
|---|---|
| `tof.c` | VL53L0X setup, sampling task, lifecycle, packing |
| `tof.h` | Public API, `tof_accuracy` enum, sample struct |

## Notes

- The sensor keeps ranging in hardware; `tof_stop()` only stops the sampling task.
- `tof_get_last_distance()` returns non-zero when the target is out of range; that
  sample is not published.
- `pack_tof_to_vector()` is not implemented (telemetry packs the struct ring buffer).
- The VL53L0X shares the I2C bus with the IMU and the ground sensors; the
  transactions are serialised by the `i2c` mutex.

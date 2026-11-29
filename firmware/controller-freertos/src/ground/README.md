# `ground` — ground and cliff sensors

Three sensors under the body (ground) and two at the front/back edges (cliff), read
from a companion chip at I2C address `0x60`.

## Reading format

The chip returns 21 bytes; the layout is documented in `ground.h`. All values are
16-bit big-endian. Byte 12 is the companion firmware revision and is skipped.

## Lifecycle

- `ground_start()` probes the chip first, then polls at 25 Hz and pushes one
  `GroundData` (ambient + delta for ground and cliffs) to telemetry (id 2).
- `ground_stop()` deletes the task (under the data mutex), unregisters the sensor and
  clears the ring buffer.
- A failed I2C transaction skips the sample; it never publishes stale data.

## Files

| File | Role |
|---|---|
| `ground.c` | Polling task, byte layout decode, lifecycle |
| `ground.h` | Public API |

# `selector` — rotary selector

The e-puck2 has a 16-position selector whose four pins (`SEL_0`..`SEL_3`) are read as
a 4-bit binary value. This module is only a getter.

## Where the value is used

- **Telemetry**: `telemetry.c` adds it to every `SensorBatch` (`selector` field), so
  the radio and the laptop always know in which slot the robot is.
- **Radio chip**: after receiving the first sample, the ESP32 waits until the value
  is valid and loads `/lfs/<X>/init.lua` for the matching slot. See
  `firmware/radio/src/luavm/vm.c`.

## Files

- `selector.c` — reads the four GPIO pins.
- `selector.h` — `get_selector()`.

## Notes

- No lifecycle, no debounce: the selector is sampled when a telemetry packet is built.
- Moving the selector while the robot runs does not restart the slot; it only changes
  the value reported to the host.

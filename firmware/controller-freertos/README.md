# Fripuck2 controller firmware (FreeRTOS)

Firmware of the **STM32F407** that sits on the e-puck2 robot, next to an ESP32 ("the
radio chip"). This document is the generated Doxygen main page; see the folder
READMEs for details.

## What this chip does

- Runs the **sensors** (proximity, time of flight, IMU, ground, encoders, microphones,
  camera) and **packages their data** into FlatBuffers packets.
- Pushes those packets to the radio chip over **SPI**; the radio forwards them over UDP
  to the user's computer.
- Drives the **motors** (stepper motion control), the **speaker** and the binary LEDs.
- Receives **instructions** from the radio over **UART** (enable mask, trajectories,
  MML melodies) and applies them.

The radio chip owns Wi-Fi, the RGB LEDs and the Lua VM; the STM32 never talks to the
network.

## Architecture map

| Folder | Role |
|---|---|
| `src/core` | CubeMX generated peripheral init — **do not edit**, regenerate instead |
| `src/instructions` | UART command decoding, enable-mask dispatch, module table |
| `src/telemetry` | Sensor registration and packetisation |
| `src/uart` / `src/spi` | Links to the radio chip (commands down / telemetry up) |
| `src/prox`, `src/tof`, `src/imu`, `src/ground`, `src/encoder` | Sensor modules |
| `src/microphones` | Four PDM microphones and ADPCM audio |
| `src/camera`, `src/dcmi` | Camera capture (work in progress) and bring-up probes |
| `src/motors` | Steppers, trajectory profiler, kinematics |
| `src/speakers` | DAC tone generator and MML melody player |
| `src/leds`, `src/selector` | Simple peripherals |
| `src/i2c` | Shared I2C bus for TOF, IMU, ground and camera |
| `include` | Project headers (CubeMX ones and `telemetry_conf.h`) |

## Module lifecycle

Every module exposes the same shape:

```c
int  x_start(...);   // idempotent, HAL_OK if running or started, HAL_ERROR on failure
void x_stop(void);   // release everything (task, telemetry, hardware), safe if stopped
```

**Nothing is started at boot.** The first `EnableCommand` received from the radio
defines which modules run. The mask is absolute: each instruction lists every module
that must be running, and only the bits that changed are acted upon.

## Build

```bash
pio run                 # build
pio run -t upload       # flash through the Black Magic probe
doxygen Doxyfile        # generate this documentation into docs/html
```

See `platformio.ini` for the build flags (`-D E_PUCK2`, heap configuration, upload
port).

## Documentation in this folder

- `Doxyfile` — Doxygen configuration (this documentation).
- One `README.md` per module folder: what it encapsulates, its files, its lifecycle and
  its gotchas.
- Doxygen comments in the public headers (`src/*/*.h`).

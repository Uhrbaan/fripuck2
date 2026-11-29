# `include` — project-wide headers

| File | Role | Owner |
|---|---|---|
| `main.h` | Pin and peripheral handle defines | **CubeMX generated** |
| `stm32f4xx_hal_conf.h` | HAL feature selection | **CubeMX generated** |
| `FreeRTOSConfig.h` | FreeRTOS kernel configuration | CubeMX template, hand-tuned |
| `telemetry_conf.h` | Telemetry budgets and delays | hand-written |

## Rules

- `main.h`, `stm32f4xx_hal_conf.h` and `FreeRTOSConfig.h` come from STM32CubeMX
  (project `generated-stm-code.ioc`). Never add code outside the `USER CODE` blocks:
  the files are overwritten at each regeneration. Module-private defines belong in the
  module header instead.
- `FreeRTOSConfig.h` is worth a look when changing the scheduler: tick rate (1 kHz),
  heap size (`configTOTAL_HEAP_SIZE`), and the heap implementation selection
  (`build_src_filter` in `platformio.ini` keeps only `heap_4.c`).
- `telemetry_conf.h` is documented in the telemetry module; tune it there.

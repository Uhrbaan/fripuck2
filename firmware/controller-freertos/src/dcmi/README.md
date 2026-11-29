# `dcmi` — camera bring-up probes

Debug helpers for the camera interface (DCMI, TIM5 clock, I2C presence). They are
called manually while investigating the camera and never from the boot path.

| Function | Purpose |
|---|---|
| `cam_signal_probe()` | PCLK / HSYNC / VSYNC edge counters |
| `xclk_test()` | checks the master clock reaches the sensor |
| `scan_when_alive()` | waits for the sensor to answer, then scans the bus |

Results are stored in global `volatile` counters and are meant to be read from the
debugger. See the `camera` folder for the capture side.

# `camera` — camera capture (work in progress)

The e-puck2 camera (OV7670 or PO sensor) is captured through DCMI with the pixel clock
generated on TIM5 CH1.

## Status

**Skeleton.** The lifecycle is in place (task, clock, DCMI snapshot mode, counters),
but the pixel data is not yet published: there is no `video_blob`/`video_metadata`
packing in telemetry. The reserved telemetry ids are 11 (`video_blob`) and 12
(`video_metadata`).

Files prefixed with `_` (`_ov7670.c/h`, `_camera_common.h`) are a work-in-progress port
of the legacy sensor drivers and are not compiled into the current firmware.

## Files

| File | Role |
|---|---|
| `camera.c` | Capture task, DCMI callbacks and counters |
| `camera.h` | `camera_start()` / `camera_stop()` |
| `_ov7670.*`, `_camera_common.h` | WIP sensor drivers (not compiled) |

## Debugging

`g_frame_ready`, `g_frame_count`, `g_error_count`, `g_vsync_count`, `g_line_count` are
global counters you can watch in the debugger.

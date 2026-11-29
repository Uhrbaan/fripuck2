# `microphones` — four PDM microphones

Four digital (PDM) microphones: two on I2S2 (`Right`, `Left`) and two on SPI3
(`Front`, `Back`). All four share one PDM clock (TIM9) and are filtered on the fly by
ST's PDM2PCM library (`lib/PDM`).

## Pipeline

```
DMA (1 ms half-buffers) → demux per channel → PDM_Filter → 160 PCM samples (10 ms)
        → IMA ADPCM block (84 B) → per-channel ring buffer → telemetry (id 7, all channels)
```

- `mic_processing.c` owns the DMA callbacks and `AudioProcessingTask()`. It runs at
  realtime priority and must stay the highest-priority task in the system.
- `microphones.c` owns the compression, the ring buffers and the lifecycle.
- `compression.c/h` is a standalone IMA ADPCM codec (4-byte state header + nibbles);
  the Python API decodes the same format.

## Channels

| Channel | Mask bit | Data | Encoder state | Ring buffer |
|---|---|---|---|---|
| Right | `MASK_MIC_RIGHT` | I2S2 | own | own |
| Left | `MASK_MIC_LEFT` | I2S2 | own | own |
| Front | `MASK_MIC_FRONT` | SPI3 | own | own |
| Back | `MASK_MIC_BACK` | SPI3 | own | own |

The capture pipeline is shared: it starts when the first channel is enabled and stops
when the last one is disabled. Each channel is opened/closed individually.

## Bandwidth

84 B per channel per 10 ms (8.4 KB/s). Telemetry caps audio at
`MAX_AUDIO_BYTES_PER_PACKET` per packet (see `telemetry/README.md`), so enabling all
four channels will deliberately drop frames. Enable only what you need.

## Files

| File | Role |
|---|---|
| `microphones.c/h` | Compression, per-channel ring buffers, lifecycle, telemetry sensor |
| `mic_processing.c/h` | DMA callbacks, demux, PDM filtering, audio task |
| `compression.c/h` | IMA ADPCM encoder |

## Gotchas

- `microphones_init()` only prepares; nothing is captured until the first channel is
  enabled by the instruction handler.
- `OnAudioFrameReady()` is called for every channel, including disabled ones; it drops
  those.
- The channels' `AudioMetadata.channels` flag tells telemetry (and Python) which blob
  a frame belongs to.

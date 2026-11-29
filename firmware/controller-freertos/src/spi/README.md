# `spi` — link to the radio chip

SPI1 (master) carries the telemetry packets from the STM32 to the ESP32:

```
[ CRC32 (4 B) ][ payload length (4 B) ][ payload ... ][ zero padding to 32 bits ]
                                                     ^ CS = SPI1_CS_ESP32 (PA15)
```

The radio verifies the CRC, looks for sensor hooks (Lua) and forwards the packet over
UDP. See `firmware/radio/src/spi/spi.c` for the receiving side.

## Files

| File | Role |
|---|---|
| `spi_bus.c` | Mutex, CS handling, header + payload + padding transmit |
| `spi.h` | `spi_bus_init()`, `spi_radio_send()`, and historical declarations |

## Status

`spi_bus_init()` and `spi_radio_send()` are the only implemented functions. The rest of
the header (encoder polling over SPI, I2S microphone helpers, MISO callbacks) is a
leftover of an earlier design and is marked `@warning Not implemented` in the header.

## Gotchas

- `spi_radio_send()` is blocking and holds the SPI mutex for the whole transfer; the
  telemetry task is the only current caller.
- The payload must not exceed `RADIO_MAX_PACKET_SIZE` (1400 B, `spi_conf.h`), which
  leaves room for the UDP/IP headers.
- CS is driven manually around the transfer: a failed transmit must still release it.

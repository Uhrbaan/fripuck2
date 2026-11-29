# `uart` — command link to the radio chip

USART3 (PD8/PD9, 115200 baud) carries the **instructions** sent by the ESP32: enable
masks, movement trajectories and MML melodies. The protocol is defined in
`firmware/shared/communication/include/opcodes.h`.

```
ESP32 ──COBS(payload) 0x00──> STM32 ──> instructions.c (decode + queue)
```

## How a frame is received

1. The DMA receives into `uart_rx_raw_buffer` (sized for one **encoded** frame plus
   its delimiter).
2. An idle line (or a full buffer) triggers `HAL_UARTEx_RxEventCallback()`.
3. The interrupt walks the bytes, splits on `0x00`, COBS-decodes each frame and calls
   the user callback with the decoded payload.
4. The callback (`prepare_and_send_instruction` in `instructions/`) copies the
   payload into the instruction queue and returns immediately. Every frame found in
   the buffer is processed, so back-to-back commands are not lost.

## Files

| File | Role |
|---|---|
| `uart.c` | Reception ISR, COBS decode, framing-error counters, blocking send |
| `uart.h` | `uart_init()`, `uart_send()` and the callback type |

## Gotchas

- The receive buffer **must** be sized for the encoded frame. A COBS frame is longer
  than its payload (a 26-byte trajectory encodes to 29 bytes).
- `HAL_UARTEx_RxEventCallback` in this file must not be re-armed while the transfer
  is still armed; it only re-arms after a completed event or an error.
- `uart_framing_errors` / `uart_overrun_errors` are debug counters: watch them in the
  debugger when commands go missing.
- The radio also streams telemetry up the same wire in the original design; today the
  STM32→ESP32 direction is SPI only, so the UART is de facto command-only.

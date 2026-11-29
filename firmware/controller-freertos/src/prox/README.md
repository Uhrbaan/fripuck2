# `prox` — infrared proximity sensors

Eight TCRT1000 reflective sensors around the body, read through ADC1.

## Signal chain

```
TIM2 (1 MHz tick)
  update  ──► IR line ON (reflected phase) / stays OFF (ambient phase)
  CH2 @260µs ─► ADC1 trigger: 2 conversions (the two sensors of the line)
  CH1 @300µs ─► IR line OFF
ADC1 DMA ──► adc_buffer[16] (8 lines × ambient+reflected) ──► proximity_task ──► telemetry (id 1)
```

Pulse lines and their sensors:

| Line | Sensors | Pin | Configured by |
|---|---|---|---|
| `PULSE_0` | PROX0, PROX4 | PB12 | `proximity_pulse_gpio_init()` (CubeMX thinks it is `I2S2_WS`) |
| `PULSE_1` | PROX1, PROX5 | PB14 | `proximity_pulse_gpio_init()` (CubeMX leaves it analog) |
| `PULSE_2` | PROX2, PROX6 | PE2 | CubeMX GPIO |
| `PULSE_3` | PROX3, PROX7 | PE3 | CubeMX GPIO |

## Files

| File | Role |
|---|---|
| `prox.c` | Pulse state machine, DMA buffer → samples, start/stop, pulse-pin reclaim |
| `prox.h` | Public API |

## Things to know

- **ADC sampling time must be 112 cycles** (CubeMX setting). The phototransistor
  output is high impedance; the default 3 cycles reads almost zero.
- The reflected/ambient mapping is not the ADC rank order: `proximity.a{i}` comes from
  ranks `2,6,10,14,3,7,11,15` and `ambient_light.a{i}` from `0,4,8,12,1,5,9,13`.
- The Python API subtracts ambient from reflected, so a nearby object shows up as a
  *negative* delta before normalisation.
- `pack_prox_to_vector()` is dead code (telemetry packs the struct buffer itself);
  it is only kept as a reference.

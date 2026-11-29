# `instructions` — applying the radio's commands

Everything the robot *does* on command passes through here. The radio chip decodes
the user's Python/Lua API calls and sends three kinds of instruction over UART:

| Opcode | Payload | Handler |
|---|---|---|
| `ENABLE_ENABLE_OPCODE` | absolute 32-bit module mask | `enable_instruction()` |
| `MOVEMENT_OPCODE` | trajectory (speed, distance, radius, accel, decel, …) | `start_trajectory()` |
| `SOUND_OPCODE` | MML string + play mode | `mml_play()` |

## Flow

```
UART ISR ──► prepare_and_send_instruction()  (copy + xQueueSendFromISR)
                     │
                     ▼
            instruction_handler task ──► handle_instruction() ──► module start/stop, motion, sound
```

## The enable mask

The mask is **absolute**: "after this instruction these modules must be running". The
handler keeps the last mask, diffs it, and acts only on the bits that changed. A
module that failed to start is retried on the next instruction instead of being torn
down and recreated.

The module table is the single list of known modules:

| Mask bit | Module | Driver |
|---|---|---|
| `MASK_PROXIMITY` | proximity | `prox` |
| `MASK_TOF` | time of flight | `tof` |
| `MASK_IMU` | IMU | `imu` |
| `MASK_GROUND` | ground sensors | `ground` |
| `MASK_ENCODERS` | step odometry | `encoder` |
| `MASK_MIC_*` | one bit per microphone | `microphones` |
| `MASK_CAMERA` | camera | `camera` (skeleton) |
| `MASK_MOTORS` | motion control task | `motors` |
| `MASK_LED_*` | LEDs | radio owns them; mirrored here |
| `MASK_MODE_SELECTOR`, `MASK_IR_RECEIVER`, `MASK_BATTERY` | accepted, no driver yet | — |

**Nothing is started at boot**: `desired_mask` starts at 0, so the first instruction
defines the initial state.

## Files

| File | Role |
|---|---|
| `instructions.c` | Queue/task, opcode dispatch, module table and mask diffing |
| `instructions.h` | The two entry points |

## Gotchas

- `prepare_and_send_instruction()` runs in interrupt context: no blocking, no
  allocation.
- A full instruction queue trips `__BKPT()`; increase `queue_length` if that happens.
- Motor trajectories are queued into the motion task, not executed here.

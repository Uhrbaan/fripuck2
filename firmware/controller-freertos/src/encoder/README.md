# `encoder` — wheel odometry from commanded steps

The e-puck2 has **no wheel encoders**. The two `ENC_*_INT` pins are the motor driver
asking for the next step, not a feedback signal. What this module publishes is
therefore a *commanded* odometry: how many steps we told each stepper to take.

## How counting works

1. `motors.c` applies microsteps from the TIM3/TIM4 update interrupt and calls the
   callback registered by this module with `(motor, +1/-1)`.
2. The callback (ISR only) increments one of four `volatile uint32_t` totals:
   `left_forward`, `left_backward`, `right_forward`, `right_backward`.
3. A task converts the totals to steps (2 microsteps = 1 step) every 40 ms and pushes
   an `EncoderData` sample to telemetry (id 5).

From one sample you get:
- signed position = `forward - backward`;
- total distance travelled = `forward + backward`.

The counters are never reset while the robot runs, so measure a displacement by
subtracting two samples (one taken before a move, one after).

## Files

| File | Role |
|---|---|
| `encoder.c` | Step callback, sampling task, lifecycle |
| `encoder.h` | Public API |

## Related

- `motors` — owns the step interrupt and exposes `motor_register_step_callback()`.
- `../motors/kinematics.h` — conversion between steps and metres.

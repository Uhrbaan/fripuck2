# `motors` — steppers and motion control

## Hardware

| Motor | Timer | GPIO | Notes |
|---|---|---|---|
| Left | TIM3 | `MOT_L_IN1..4` (PE8..PE11) | half-step sequence |
| Right | TIM4 | `MOT_R_IN1..4` (PE12..PE15) | direction tables mirrored vs. left |

Each timer generates an update interrupt at `2 × steps/s`; the handler advances the
half-step sequence and the step counter. 2 microsteps = 1 step, 1000 steps per wheel
revolution, 41 mm wheel → ~0.129 mm per step.

## Layers

```
start_trajectory()          ← instruction handler / Python API (non-blocking, queues)
      │
motion_control_task (50 Hz) ← trapezoidal profile → calculate_wheel_speeds()
      │
robot_set_velocity()        → motor_set_direction() + motor_set_speed()
      │
TIM3/TIM4 ISR               → motor_microstep() → GPIO sequence + step callback
```

## Files

| File | Role |
|---|---|
| `motors.c` | Stepper driving, trajectory queue, motion control task, lifecycle |
| `motors.h` | Public API |
| `kinematics.c/h` | Steps ↔ metres, (velocity, radius) → wheel speeds |

## Lifecycle and idle behaviour

- `motors_init()` runs at boot and arms the timers; it does not move anything.
- `motors_start()` creates the control task; `start_trajectory()` also creates it on
  first use, so an idle robot never holds the motors energised.
- `motors_stop()` stops both wheels, deletes the task and drops queued trajectories.
  The `MASK_MOTORS` bit gates this.

## Gotchas

- `distance` is positive; backwards motion is expressed by the caller through the
  trajectory geometry (mirrored radius), see `start_trajectory()`.
- `start_trajectory()` returns immediately: it only enqueues.
- The step callback (used by `encoder`) runs in the timer interrupt: keep it minimal.

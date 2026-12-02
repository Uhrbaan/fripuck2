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

## Turns, and how the distance is measured

`motor_set_direction()` is **mirrored** for the right motor (it inverts the
direction for `MOTOR_RIGHT`), so `motor_get_steps()` does not count the two wheels
in the same sense. All distance measurements depend on this:

- `robot_distance_traveled()` uses `(-left + right) / 2`.
- `motion_control_task()` uses `|left - right| / 2` for straights and arcs, and
  `|right - left| / 2` for spins. These two are the same quantity written with the
  opposite sign; **do not change one without the other**, and without checking the
  counter convention on the hardware first: a wrong sign makes a trajectory stop
  after one or two control ticks, or never stop at all.

An in-place turn (`radius == 0`, and the microscopic `-0.0f` used for right spins)
must have **both** wheels turning in opposite directions. `robot_set_velocity()`
therefore maps a wheel at 0 steps/s to `MIN_TURN_STEPS_PER_SECOND` during a spin:
a halted wheel would make the robot pivot about it (turning more than asked) or,
after a preceding straight move, keep the old speed (it would keep going).

Known, not yet resolved: 90° turns are measured noticeably larger than 90° (about
105 mm of wheel travel instead of 42 mm, in one bench run), and a 180° turn needs
more than it should. The geometry constants (`WHEEL_DISTANCE_M = 53 mm`) explain
only part of it; the rest needs a bench measurement of the actual rotation
versus commanded angle before anything is changed here.


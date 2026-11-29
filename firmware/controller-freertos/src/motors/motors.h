/**
 * @file motors.h
 * @brief Stepper motors, motion control loop and trajectory profiling.
 *
 * ## Hardware
 *
 * Two bipolar steppers (left/right) driven in half-step mode through four GPIOs
 * each, with the step rate produced by a timer update interrupt:
 *
 * | Motor | Timer | Pins |
 * |---|---|---|
 * | Left | TIM3 | `MOT_L_IN1..4` (PE8..PE11) |
 * | Right | TIM4 | `MOT_R_IN1..4` (PE12..PE15) |
 *
 * One step is two microsteps. Speeds are expressed in steps per second, clamped to
 * `MAX_STEPS_PER_SECOND` (1200) by `motor_set_speed()`.
 *
 * There is no wheel feedback (see the `encoder` module): positions come from the
 * number of steps commanded.
 *
 * ## Motion control
 *
 * `start_trajectory()` queues a trapezoidal profile (accelerate, cruise, decelerate)
 * which a 50 Hz task turns into per-wheel velocities through `kinematics.h`. The task
 * is created lazily by `motors_start()` or by the first trajectory, so the robot stays
 * idle (and the motors unpowered) until it is actually driven.
 */

#ifndef MOTORS_H
#define MOTORS_H

#include <stdbool.h>
#include <stm32f4xx_hal.h>

/** Motors of the robot. */
enum motor_name {
    MOTOR_LEFT, /**< Left wheel stepper. */
    MOTOR_RIGHT,/**< Right wheel stepper. */
    NUM_MOTORS, /**< Number of motors, not a valid motor. */
};

/** Half-step sequence positions; `MICROSTEP_HALT` releases the coils. */
enum microstep_name {
    MICROSTEP_0, /**< Phase 0. */
    MICROSTEP_1, /**< Phase 1. */
    MICROSTEP_2, /**< Phase 2. */
    MICROSTEP_3, /**< Phase 3. */
    MICROSTEP_4, /**< Phase 4. */
    MICROSTEP_5, /**< Phase 5. */
    MICROSTEP_6, /**< Phase 6. */
    MICROSTEP_7, /**< Phase 7. */
    MICROSTEP_HALT = 8, /**< Coils off (motor not energised). */
};

/** Called for every microstep actually applied to a motor (2 microsteps = 1 step).
 *  @param motor     The motor that stepped.
 *  @param direction +1 for a forward microstep, -1 for a backward one.
 *
 *  Runs in the TIM3/TIM4 update interrupt: the callback must be ISR-safe and very cheap. */
typedef void (*motor_step_cb_t)(enum motor_name motor, int8_t direction);

/**
 * @brief Initialises both motors: registers the step timer callbacks and stops them.
 *
 * Does not start anything; called once from the boot path.
 *
 * @param hardware_timer_left  Timer producing the left step rate (CubeMX `htim3`).
 * @param hardware_timer_right Timer producing the right step rate (CubeMX `htim4`).
 */
void motors_init(TIM_HandleTypeDef* hardware_timer_left, TIM_HandleTypeDef* hardware_timer_right);

/**
 * @brief Sets the step rate of one motor, starting or stopping its timer.
 *
 * @param motor_number    Motor to drive.
 * @param steps_per_second Rate in steps/s, clamped to 1200. `0` stops the motor and
 *                         releases its coils (`MICROSTEP_HALT`).
 */
void motor_set_speed(enum motor_name motor_number, uint16_t steps_per_second);

/**
 * @brief Sets the rotation direction used by the next steps.
 *
 * The direction tables of the two motors are mirrored (their gearboxes are), so
 * `reversed == false` means "both wheels drive the robot forward".
 *
 * @param motor_number Motor to configure.
 * @param reversed     `true` to invert the direction.
 */
void motor_set_direction(enum motor_name motor_number, bool reversed);

/**
 * @brief Number of steps commanded to a motor since boot (signed, 2 microsteps = 1 step).
 * @param motor_number Motor to query.
 * @return The signed step count.
 */
int32_t motor_get_steps(enum motor_name motor_number);

/**
 * @brief Registers the callback invoked for every applied microstep.
 *
 * Used by the `encoder` module to build the odometry. Only one callback is supported; passing
 * `NULL` unregisters it.
 *
 * @param callback ISR-safe callback, or `NULL`.
 */
void motor_register_step_callback(motor_step_cb_t callback);

/**
 * @brief Enqueues a new motion trajectory for the robot to execute.
 *
 * This function dispatches a trajectory command to the motion control FreeRTOS queue.
 * If a motion is already in progress, calling this function will immediately preempt
 * the active trajectory and begin the new one. The underlying control loop uses a
 * trapezoidal motion profiler to guarantee smooth acceleration and deceleration.
 *
 * @param distance Target travel distance of the robot's center point, in m.
 *                 Must be positive. Pass `INFINITY` (from <math.h>) to move indefinitely.
 * @param speed    Maximum linear cruising velocity, in m/s. Negative values drive
 *                 backwards (implemented as a mirrored trajectory by the caller).
 * @param radius   Turn radius of the trajectory, in m.
 *                 - `INFINITY`: Travel in a perfectly straight line.
 *                 - `> 0`: Travel in an arc turning to the Left.
 *                 - `< 0`: Travel in an arc turning to the Right.
 *                 - `0`: Spin in-place (defaults to a Left turn).
 * @param accel    Linear acceleration rate, in m/s^2.
 * @param decel    Linear deceleration rate, in m/s^2.
 * @param notify   If `true`, triggers a callback/notification (e.g., to the Lua VM)
 *                 when the robot comes to a complete stop at the target distance.
 * @param synchronous `true` keeps the trajectory queued until the current one ends.
 *
 * @note **Edge Case: Continuous Motion**
 * If `distance` is set to `INFINITY`, the deceleration phase is never triggered. The
 * robot will accelerate to `speed` and maintain it until a new trajectory is queued.
 *
 * @note **Edge Case: Short Distances (Triangular Profile)**
 * If the requested `distance` is too short for the robot to reach the target `speed`
 * given the `accel` and `decel` rates, the profiler automatically truncates the cruise
 * phase. It will accelerate only as much as allowed before immediately decelerating
 * to stop precisely at the target mark.
 *
 * @note **Calculation: In-Place Turns**
 * When spinning in-place (`radius = 0`), the center of the robot does not move.
 * Therefore, the `distance` parameter must represent the arc length traveled by the
 * wheels, not the robot's center.
 * To turn a specific angle (in radians), calculate the distance as:
 * `Distance = Angle_in_radians * (WHEEL_DISTANCE_M / 2.0f)`
 *
 * @note **Edge Case: Right In-Place Turns**
 * Passing `radius = 0` is strictly evaluated as a Left spin by the kinematics engine.
 * To execute a Right spin in-place without altering the kinematics logic, pass a
 * microscopic negative radius (e.g., `radius = -0.00001f`).
 */
void start_trajectory(float distance, float speed, float radius, float accel, float decel, bool notify,
                      bool synchronous);

/**
 * @brief Starts the motion control task if it is not running yet.
 *
 * Called automatically by `start_trajectory()`. The motors are initialised at boot,
 * but the control loop only starts on the first movement so the robot stays idle
 * until it is actually driven.
 */
void motors_ensure_motion_task(void);

/**
 * @brief Starts the motion control task (idempotent). Motors must be initialised.
 * @return `HAL_OK` if the task runs, `HAL_ERROR` if it could not be created.
 */
int motors_start(void);

/**
 * @brief Stops both wheels, deletes the motion task and drops queued trajectories.
 *
 * Safe to call when not running.
 */
void motors_stop(void);

/** @brief True while the motion control task exists. */
bool motors_motion_task_running(void);

/* The two helpers below are thin wrappers kept for the demo sequence and the legacy
 * API; `start_trajectory()` is the entry point used by the instruction handler. */

/**
 * @brief Moves in a straight line or along an arc (wrapper around `start_trajectory`).
 * @param distance  Arc length in m.
 * @param speed     Cruise speed in m/s.
 * @param arc_radius Radius in m (`INFINITY` = straight).
 * @param accel     Acceleration in m/s^2.
 * @param decel     Deceleration in m/s^2.
 * @param notify    Notify on completion.
 * @param synchronous Wait for the current trajectory to finish first.
 */
void robot_move(float distance, float speed, float arc_radius, float accel, float decel, bool notify, bool synchronous);

/**
 * @brief Turns in place by an angle (wrapper around `start_trajectory`).
 * @param radians   Angle, positive = left turn.
 * @param speed     Linear wheel speed in m/s.
 * @param accel     Acceleration in m/s^2.
 * @param decel     Deceleration in m/s^2.
 * @param synchronous Wait for the current trajectory to finish first.
 */
void robot_turn(float radians, float speed, float accel, float decel, bool synchronous);

/**
 * @brief Queues the hard-coded demonstration sequence used during bring-up.
 */
void robot_move_demo_sequence(void);

#endif  // MOTORS_H

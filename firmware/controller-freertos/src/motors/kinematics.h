/**
 * @file kinematics.h
 * @brief Conversions between wheel speeds, steps and robot geometry.
 *
 * Geometry of the e-puck2 (measured, used by the motion profiler):
 *
 * | Constant | Value |
 * |---|---|
 * | Wheel diameter | 41 mm |
 * | Distance between wheels | 53 mm |
 * | Steps per wheel revolution | 1000 |
 *
 * One step therefore moves the wheel ~0.129 mm.
 */

#pragma once

#include <stdint.h>

/** Wheel diameter in metres. */
#define WHEEL_DIAMETER_M 0.041f
/** Distance between the two wheels in metres. */
#define WHEEL_DISTANCE_M 0.053f
/** Steps (not microsteps) per full wheel revolution. */
#define STEPS_PER_REV 1000.0f
#ifndef M_PI
/** Pi, provided when the C library does not define it. */
#define M_PI 3.14159265358979323846f
#endif

/** Metres travelled by the wheel per step. */
#define METERS_PER_STEP ((M_PI * WHEEL_DIAMETER_M) / STEPS_PER_REV)

/**
 * @brief Converts a step rate into a linear wheel speed.
 * @param steps_per_second Step rate.
 * @return Speed in m/s.
 */
float steps_to_mps(uint16_t steps_per_second);

/**
 * @brief Converts a linear wheel speed into a step rate (rounded).
 * @param meters_per_second Speed in m/s.
 * @return Step rate.
 */
uint16_t mps_to_steps(float meters_per_second);

/**
 * @brief Splits a (velocity, radius) trajectory into the two wheel speeds.
 *
 * Cases handled:
 * Inputs are the linear robot speed (in m/s, tangential wheel speed when spinning) and
 * the turn radius (in m):
 * 1. `radius == INFINITY`: straight line, both wheels at `velocity`.
 * 2. `radius == 0.0f`: spin in place to the left.
 * 3. `radius == -0.0f` (signbit set): spin in place to the right.
 * 4. otherwise: arc of the given radius.
 * The two output pointers receive the left and right wheel speeds in m/s.
 *
 * ```c
 * float vl, vr;
 * calculate_wheel_speeds(0.1f, 0.2f, &vl, &vr);   // gentle left arc
 * ```
 */
void calculate_wheel_speeds(float velocity, float radius, float* v_left, float* v_right);

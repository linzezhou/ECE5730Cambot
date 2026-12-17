/*
 * TB6612FNG dual motor driver: 20 kHz hardware PWM on one slice (A = left,
 * B = right), two direction pins per motor, shared STBY.
 *
 * Ownership: only the wheel-loop task calls motor_set(), so duty updates need
 * no locking. motor_enable() just drives STBY and may be called from any task
 * (later: the safety monitor).
 */
#ifndef CAMBOT_MOTOR_H
#define CAMBOT_MOTOR_H

#include <stdbool.h>

/* Configures PWM and direction pins; leaves the driver in standby, duty 0. */
void motor_init(void);

/* STBY pin: false = both outputs high-impedance regardless of duty. */
void motor_enable(bool on);

/*
 * Signed duty per wheel, -1..1; positive = forward (see robot.h polarity).
 * Clamped to +/- the duty limit. 0 = coast (IN1 = IN2 = low).
 */
void motor_set(float left, float right);

/* Cap applied by motor_set(), 0..1 (e.g. 6.0 V / measured battery voltage). */
void motor_set_duty_limit(float limit);
float motor_get_duty_limit(void);

#endif /* CAMBOT_MOTOR_H */

/*
 * Wheel-speed loop (500 Hz, highest application priority).
 *
 * Each iteration: read both encoders -> speed (low-pass filtered) -> apply the
 * latest command -> write PWM. This task is the only writer of motor duty.
 * Command modes:
 *   - duty:  open loop, for bench tests and system identification
 *   - speed: per-wheel PI + feedforward on wheel speed (gains in tuning.h)
 * Commands arrive through a one-slot mailbox (xQueueOverwrite), so the newest
 * command always wins and senders never block.
 *
 * Two trigger sources, selected at build time so their jitter can be compared:
 *   - default:                   hardware timer alarm -> ISR -> task notification
 *   - CAMBOT_WHEEL_TICK_TRIGGER: vTaskDelayUntil on the 1 kHz RTOS tick
 *
 * GP9 goes high when an iteration starts and low when it finishes, so the
 * logic analyser sees the period (rising edge to rising edge) and the
 * execution time (pulse width).
 */
#ifndef CAMBOT_WHEEL_LOOP_H
#define CAMBOT_WHEEL_LOOP_H

#include <stdint.h>

#include "FreeRTOS.h"

#define WHEEL_PERIOD_US     2000u   /* 500 Hz */

typedef struct {
    uint32_t iterations;     /* loop bodies executed */
    uint32_t missed_wakeups; /* periods where the task was still busy when the next trigger fired */
    uint32_t missed_alarms;  /* hardware alarm targets already in the past when re-armed (HW trigger only) */
} wheel_loop_stats_t;

typedef enum {
    WHEEL_MODE_DUTY = 0,
    WHEEL_MODE_SPEED,
} wheel_mode_t;

typedef struct {
    wheel_mode_t mode;
    int32_t count_l, count_r;   /* absolute encoder counts, forward positive */
    float speed_l, speed_r;     /* wheel speed, rad/s, low-pass filtered */
    float target_l, target_r;   /* speed setpoint, rad/s (speed mode; 0 in duty mode) */
    float duty_l, duty_r;       /* duty written this period, -1..1 */
} wheel_state_t;

/* Initialises motor + encoder drivers and creates the task. Motors stay in standby. */
void wheel_loop_start(UBaseType_t priority);

/* Commands; any task, never block, newest wins. Switching mode resets the PI integrators. */
void wheel_loop_set_duty(float left, float right);       /* open loop, -1..1 */
void wheel_loop_set_speed(float left, float right);      /* closed loop, rad/s */

/* Snapshots; safe to call from any task. */
wheel_loop_stats_t wheel_loop_get_stats(void);
wheel_state_t wheel_loop_get_state(void);

#ifdef CAMBOT_MOTOR_TEST
#include <stdbool.h>

/* One wheel-loop iteration, for step-response logs (test builds only). */
typedef struct {
    float target;               /* left setpoint: rad/s in speed mode, duty in duty mode */
    int32_t count_l, count_r;
    float speed_l, speed_r;
    float duty_l, duty_r;
} wheel_sample_t;

/* Record the next n iterations into buf; wheel_loop_log_done() turns true when it is full. */
void wheel_loop_log_start(wheel_sample_t *buf, uint32_t n);
bool wheel_loop_log_done(void);
#endif

#endif /* CAMBOT_WHEEL_LOOP_H */

/*
 * Motion supervisor: the single entry point for driving the robot.
 *
 * A command source (the text console now; binary frames / Wi-Fi later) calls
 * motion_command() with a body velocity and a time-to-live. The command is in
 * force for ttl_ms after it arrives; then the robot stops (duty 0, driver in
 * standby). Re-sending faster than the TTL keeps it moving, so losing the
 * command source stops the robot.
 *
 * The same task feeds the hardware watchdog (MOTION_WATCHDOG_MS) only while
 * the wheel loop keeps iterating: a hung wheel loop, or any task at or above
 * this task's priority spinning, resets the chip.
 *
 * Wheel guard: if a wheel sits at the duty limit without moving in the
 * commanded direction for MOTION_STALL_MS, the robot stops. That is a stalled
 * or blocked wheel, a dead motor connection, an encoder dropout or a polarity
 * error — in closed loop each of them drives the motor to full duty.
 */
#ifndef CAMBOT_MOTION_H
#define CAMBOT_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

#define MOTION_PERIOD_MS    20      /* expiry check / watchdog feed period */
#define MOTION_WATCHDOG_MS  500
#define MOTION_STALL_MS     100     /* at the duty limit and not following for this long -> stop */
#define MOTION_STALL_SPEED  0.5f    /* rad/s in the commanded direction counted as "moving" */

typedef struct {
    bool active;                /* a command is in force and the driver is enabled */
    float v, w;                 /* commanded body velocity: m/s, rad/s (+ = left turn) */
    float wheel_l, wheel_r;     /* wheel-speed setpoints after kinematics + limit, rad/s */
    uint32_t remaining_ms;      /* until the command expires (0 when stopped) */
    uint32_t timeouts;          /* stops caused by expiry, since boot */
    uint32_t stalls;            /* stops caused by the wheel guard, since boot */
} motion_status_t;

/* Call after wheel_loop_start(). Starts the hardware watchdog. */
void motion_start(UBaseType_t priority);

/* Any task; never blocks; the newest command wins. */
void motion_command(float v, float w, uint32_t ttl_ms);
void motion_stop(void);

motion_status_t motion_get_status(void);

#endif /* CAMBOT_MOTION_H */

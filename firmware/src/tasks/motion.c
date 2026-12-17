#include "tasks/motion.h"

#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/watchdog.h"

#include "queue.h"
#include "task.h"

#include "control/diff_drive.h"
#include "drivers/motor.h"
#include "robot.h"
#include "tasks/wheel_loop.h"

typedef struct {
    bool stop;
    float v, w;
    uint32_t ttl_ms;
} motion_cmd_t;

static QueueHandle_t s_cmd_mailbox;     /* length 1, written with xQueueOverwrite */
static motion_status_t s_status;        /* written only by motion_task */

static void stop_now(void)
{
    wheel_loop_set_duty(0.0f, 0.0f);    /* leaving speed mode also resets the PI integrators */
    motor_enable(false);
}

/* At the duty limit but not moving the commanded way (speed counted along the setpoint's sign). */
static bool not_following(float setpoint, float speed, float duty, float limit)
{
    float along = setpoint >= 0.0f ? speed : -speed;
    return setpoint != 0.0f && fabsf(duty) >= limit - 0.005f && along < MOTION_STALL_SPEED;
}

static void motion_task(void *arg)
{
    (void)arg;
    motion_status_t st = {0};
    absolute_time_t deadline = nil_time;
    uint32_t last_iter = wheel_loop_get_stats().iterations;
    uint32_t stall_ms_l = 0, stall_ms_r = 0;

    watchdog_enable(MOTION_WATCHDOG_MS, true);  /* pauses while a debugger halts the core */

    for (;;) {
        motion_cmd_t c;
        if (xQueueReceive(s_cmd_mailbox, &c, pdMS_TO_TICKS(MOTION_PERIOD_MS)) == pdPASS) {
            if (c.stop) {
                stop_now();
                st.active = false;
            } else {
                diff_drive_wheel_speeds(c.v, c.w, WHEEL_TRACK_M, WHEEL_RADIUS_M, WHEEL_SPEED_MAX,
                                        &st.wheel_l, &st.wheel_r);
                wheel_loop_set_speed(st.wheel_l, st.wheel_r);
                motor_enable(true);
                deadline = make_timeout_time_ms(c.ttl_ms);
                st.active = true;
                st.v = c.v;
                st.w = c.w;
            }
        }

        if (st.active && time_reached(deadline)) {
            stop_now();
            st.active = false;
            st.timeouts++;
        }

        if (st.active) {
            wheel_state_t w = wheel_loop_get_state();
            float lim = motor_get_duty_limit();
            stall_ms_l = not_following(st.wheel_l, w.speed_l, w.duty_l, lim) ? stall_ms_l + MOTION_PERIOD_MS : 0;
            stall_ms_r = not_following(st.wheel_r, w.speed_r, w.duty_r, lim) ? stall_ms_r + MOTION_PERIOD_MS : 0;
            if (stall_ms_l >= MOTION_STALL_MS || stall_ms_r >= MOTION_STALL_MS) {
                stop_now();
                st.active = false;
                st.stalls++;
                printf("!! motion stopped: %s%sat full duty but not turning (%.2f / %.2f rad/s): "
                       "blocked wheel, motor wiring or encoder?\n",
                       stall_ms_l >= MOTION_STALL_MS ? "LEFT " : "", stall_ms_r >= MOTION_STALL_MS ? "RIGHT " : "",
                       (double)w.speed_l, (double)w.speed_r);
            }
        }
        if (!st.active) {
            stall_ms_l = stall_ms_r = 0;
        }
        if (!st.active) {
            st.v = st.w = st.wheel_l = st.wheel_r = 0.0f;
        }
        st.remaining_ms = st.active ? (uint32_t)(absolute_time_diff_us(get_absolute_time(), deadline) / 1000) : 0u;

        uint32_t iter = wheel_loop_get_stats().iterations;
        if (iter != last_iter) {
            watchdog_update();
            last_iter = iter;
        }

        taskENTER_CRITICAL();
        s_status = st;
        taskEXIT_CRITICAL();
    }
}

void motion_start(UBaseType_t priority)
{
    s_cmd_mailbox = xQueueCreate(1, sizeof(motion_cmd_t));
    hard_assert(s_cmd_mailbox != NULL);
    BaseType_t ok = xTaskCreate(motion_task, "motion", 512, NULL, priority, NULL);
    hard_assert(ok == pdPASS);
}

void motion_command(float v, float w, uint32_t ttl_ms)
{
    motion_cmd_t c = {false, v, w, ttl_ms};
    xQueueOverwrite(s_cmd_mailbox, &c);
}

void motion_stop(void)
{
    motion_cmd_t c = {true, 0.0f, 0.0f, 0u};
    xQueueOverwrite(s_cmd_mailbox, &c);
}

motion_status_t motion_get_status(void)
{
    motion_status_t snap;
    taskENTER_CRITICAL();
    snap = s_status;
    taskEXIT_CRITICAL();
    return snap;
}

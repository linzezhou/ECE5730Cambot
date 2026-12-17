/*
 * CamBot — FreeRTOS single-core bring-up (SMP later).
 *
 * Tasks (all on core 0 for now, separated by priority):
 *   - wheel (highest app prio): 500 Hz, hardware-timer triggered, marker GP9
 *     (see tasks/wheel_loop.c; build with -DCAMBOT_WHEEL_TICK_TRIGGER=ON for
 *     the tick-driven variant to compare jitter)
 *   - motion (mid prio): 50 Hz; turns (v, w) commands into wheel speeds, stops
 *     the robot when a command expires, feeds the hardware watchdog
 *   - slow (low prio): 100 Hz, marker GP26 (IMU-task placeholder); prints a
 *     heartbeat with wheel-loop counters and encoder state once a second
 *   - console (lowest app prio, normal builds): text commands on UART0
 *   - motortest (CAMBOT_MOTOR_TEST builds only): step sequence on both wheels
 *       CAMBOT_MOTOR_TEST=1  open-loop duty steps: motor direction / encoder
 *                            sign check, open-loop step response
 *       CAMBOT_MOTOR_TEST=2  speed setpoint steps: closed-loop step response
 */
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/watchdog.h"

#include "FreeRTOS.h"
#include "task.h"

#include "board.h"
#include "drivers/motor.h"
#include "tasks/console.h"
#include "tasks/motion.h"
#include "tasks/wheel_loop.h"
#include "comm_safety.h"     /* [merge] Kefeng: comm + safety module (core 1) */
#include "gimbal.h"          /* [gimbal] pitch + roll gimbal, lib/foc_control (core 0) */

#define SLOW_PERIOD_MS  10  /* 100 Hz */

#define PRIO_WHEEL      (configMAX_PRIORITIES - 2)  /* timer service task sits at MAX-1 */
#define PRIO_MOTION     (tskIDLE_PRIORITY + 3)
#define PRIO_SLOW       (tskIDLE_PRIORITY + 2)
#define PRIO_TEST       (tskIDLE_PRIORITY + 1)
#define PRIO_CONSOLE    (tskIDLE_PRIORITY + 1)

#ifdef CAMBOT_MOTOR_TEST
/*
 * Bench test, wheels off the ground: 0 -> +step -> 0 -> -step, 2 s each, both
 * wheels together. With correct polarity (robot.h) both wheels roll forward on
 * +step and both counts in the heartbeat increase.
 *
 * Every step is logged at the loop rate (LOG_PRE samples before it, LOG_LEN in
 * all) and printed as "log,..." lines once the hold is over, which stretches
 * that phase by the print time (~1.5 s). tools/step_plot.py reads them.
 */
#define LOG_PRE 10      /* 20 ms baseline before the step */
#define LOG_LEN 300     /* 0.6 s at 500 Hz */
#if CAMBOT_MOTOR_TEST == 2
#define MOTOR_TEST_STEP 8.0f    /* rad/s at the wheel (~0.28 m/s); max ~15 */
#define MOTOR_TEST_APPLY wheel_loop_set_speed
#define MOTOR_TEST_UNIT "rad/s"
#else
#define MOTOR_TEST_STEP 0.30f   /* duty */
#define MOTOR_TEST_APPLY wheel_loop_set_duty
#define MOTOR_TEST_UNIT "duty"
#endif

static void motortest_task(void *arg)
{
    (void)arg;
    static const float steps[] = {0.0f, MOTOR_TEST_STEP, 0.0f, -MOTOR_TEST_STEP};
    static wheel_sample_t samples[LOG_LEN];
    float prev = 0.0f;

    vTaskDelay(pdMS_TO_TICKS(3000));  /* time to lift the robot / start a capture */
    motor_enable(true);
    for (unsigned i = 0;; i = (i + 1) % 4) {
        bool logged = steps[i] != prev;
        if (logged) {
            wheel_loop_log_start(samples, LOG_LEN);
            vTaskDelay(pdMS_TO_TICKS(LOG_PRE * WHEEL_PERIOD_US / 1000u));
        }
        printf("motortest: %s %+.2f\n", MOTOR_TEST_UNIT, (double)steps[i]);
        MOTOR_TEST_APPLY(steps[i], steps[i]);
        vTaskDelay(pdMS_TO_TICKS(2000));

        if (logged && wheel_loop_log_done()) {
            printf("log,begin,%s,%+.3f,%+.3f,%u\n", MOTOR_TEST_UNIT, (double)prev,
                   (double)steps[i], WHEEL_PERIOD_US);
            for (unsigned k = 0; k < LOG_LEN; k++) {
                const wheel_sample_t *p = &samples[k];
                printf("log,%u,%+.3f,%ld,%ld,%+.3f,%+.3f,%+.4f,%+.4f\n", k, (double)p->target,
                       (long)p->count_l, (long)p->count_r, (double)p->speed_l, (double)p->speed_r,
                       (double)p->duty_l, (double)p->duty_r);
            }
            printf("log,end\n");
        }
        prev = steps[i];
    }
}
#endif /* CAMBOT_MOTOR_TEST */

static void slow_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t n = 0;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SLOW_PERIOD_MS));
#ifdef PIN_MARK_IMU     /* [gimbal] marker builds only: GP26 is gimbal roll V otherwise */
        gpio_put(PIN_MARK_IMU, 1);
#endif
        if (++n % 100 == 0) {
            wheel_loop_stats_t w = wheel_loop_get_stats();
            wheel_state_t s = wheel_loop_get_state();
            printf("t=%lus wheel: iter=%lu missed_wakeups=%lu missed_alarms=%lu\n",
                   (unsigned long)(n / 100),
                   (unsigned long)w.iterations,
                   (unsigned long)w.missed_wakeups,
                   (unsigned long)w.missed_alarms);
            printf("  %s enc L=%ld R=%ld  speed L=%+.2f R=%+.2f (target %+.2f %+.2f) rad/s"
                   "  duty L=%+.3f R=%+.3f\n",
                   s.mode == WHEEL_MODE_SPEED ? "SPEED" : "DUTY ",
                   (long)s.count_l, (long)s.count_r,
                   (double)s.speed_l, (double)s.speed_r,
                   (double)s.target_l, (double)s.target_r,
                   (double)s.duty_l, (double)s.duty_r);
        }
#ifdef PIN_MARK_IMU
        gpio_put(PIN_MARK_IMU, 0);
#endif
    }
}

#ifdef PIN_MARK_IMU
static void marker_init(uint pin)
{
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}
#endif

int main(void)
{
    stdio_init_all();
#ifdef PIN_MARK_IMU
    marker_init(PIN_MARK_IMU);
#endif
#ifdef CAMBOT_WHEEL_TICK_TRIGGER
    printf("CamBot bring-up: wheel loop on RTOS tick\n");
#else
    printf("CamBot bring-up: wheel loop on hardware timer\n");
#endif

    if (watchdog_enable_caused_reboot()) {
        printf("*** previous run ended in a WATCHDOG RESET ***\n");
    }

    wheel_loop_start(PRIO_WHEEL);
    motion_start(PRIO_MOTION);
    xTaskCreate(slow_task, "slow", 1024, NULL, PRIO_SLOW, NULL);
#ifdef CAMBOT_MOTOR_TEST
    printf("MOTOR TEST BUILD: wheels will spin 3 s after boot\n");
    xTaskCreate(motortest_task, "motortest", 1024, NULL, PRIO_TEST, NULL);
#else
#ifndef CAMBOT_WHEEL_MARKER
    /* [gimbal] Neutral PWM on its six pins and the shared I2C1 (IMUs + VL6180s) now; IMU init and the boot
     * calibration of both axes run in its own task (keep the base still ~3 s after power-on).
     * Afterwards both axes hold the camera level (mode 6, target 0). */
    gimbal_start();
#else
    printf("MARKER BUILD: timing markers on GP9/GP26/GP27, gimbal not started\n");
#endif
    console_start(PRIO_CONSOLE);
#endif

#if (configNUMBER_OF_CORES > 1)
    /* [merge] Dual core: chassis tasks on core 0, comm + safety on core 1 (pinned inside
     * comm_safety_start). The wheel loop claims its timer IRQ from inside its task, so
     * pinning the task also keeps that IRQ on core 0. */
    /* [gimbal] gim_init / gim_log exist now; gim_imu / gim_drive are created later by gim_init
     * and pinned in gimbal.c (GIMBAL_CORE_MASK). */
    static const char *const core0_tasks[] = {"wheel", "motion", "slow", "console", "motortest",
                                              "gim_init", "gim_log"};
    for (unsigned i = 0; i < sizeof core0_tasks / sizeof core0_tasks[0]; i++) {
        TaskHandle_t h = xTaskGetHandle(core0_tasks[i]);
        if (h) vTaskCoreAffinitySet(h, 1u << 0);
    }
#endif

    comm_safety_start();   /* [merge] after motion_start(): chassis_set_velocity() uses it */

    vTaskStartScheduler();
    panic("scheduler returned");
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    panic("stack overflow: %s", name);
}

void vApplicationMallocFailedHook(void)
{
    panic("malloc failed");
}

/* configASSERT handler (FreeRTOSConfig.h). Halts at a breakpoint with file:line on UART. */
void vAssertCalled(const char *file, int line)
{
    taskDISABLE_INTERRUPTS();   /* freeze the scheduler and ISRs: keep the faulting state */
    panic("configASSERT failed: %s:%d", file, line);
}

/* [merge] Bridge from the comm/safety module (comm/chassis_if.h) to the motion supervisor.
 * Replaces the weak printing stub in comm_safety.c. Called every 20 ms by the safety task;
 * a 100 ms TTL lets motion stop the car by itself if the safety task ever stops calling. */
void chassis_set_velocity(float v_mps, float w_radps)
{
    motion_command(v_mps, w_radps, 100);
}

/* [fix] Hard stop for a latched STOP from the web / UDP / BLE: duty 0, TB6612 in standby
 * (motion's stop_now). Replaces the weak fallback in comm_safety.c. */
void chassis_stop(void)
{
    motion_stop();
}

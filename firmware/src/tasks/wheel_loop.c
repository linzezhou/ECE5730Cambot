#include "tasks/wheel_loop.h"

#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/timer.h"

#include "queue.h"
#include "task.h"

#include "board.h"
#include "control/pi.h"
#include "drivers/encoder.h"
#include "drivers/motor.h"
#include "robot.h"
#include "tuning.h"

/*
 * Speed from count differences is coarse at 500 Hz: one count per 2 ms is
 * ~2.2 rad/s. A first-order low-pass (tau = 10 ms, ~16 Hz) smooths that; the
 * lag it adds must be included when the PI gains are designed.
 */
#ifndef WHEEL_SPEED_TAU_S
#define WHEEL_SPEED_TAU_S 0.010f
#endif

#define WHEEL_DT_S          (WHEEL_PERIOD_US * 1e-6f)
#define WHEEL_SPEED_ALPHA   (WHEEL_DT_S / (WHEEL_SPEED_TAU_S + WHEEL_DT_S))
#define RAD_PER_COUNT       (6.2831853f / ENC_COUNTS_PER_REV)

typedef struct {
    wheel_mode_t mode;
    float l, r;     /* duty (-1..1) or speed (rad/s), per mode */
} wheel_cmd_t;

/*
 * Timer IRQ priority. On the M33 port, FreeRTOS API calls from an ISR are only
 * legal when the priority value is numerically >= configMAX_SYSCALL_INTERRUPT_PRIORITY.
 * 0x40 still preempts the SDK default (0x80) peripherals, e.g. the UART.
 */
#define WHEEL_TIMER_IRQ_PRIORITY 0x40

static TaskHandle_t s_task;
static QueueHandle_t s_cmd_mailbox;     /* length 1, written with xQueueOverwrite */
static volatile wheel_loop_stats_t s_stats;
static volatile wheel_state_t s_state;  /* written only by wheel_task */

#ifdef CAMBOT_MOTOR_TEST
static wheel_sample_t *volatile s_log_buf;
static volatile uint32_t s_log_len, s_log_n;
#endif

#ifndef CAMBOT_WHEEL_TICK_TRIGGER

static int s_alarm = -1;
static absolute_time_t s_next_target;

/* Runs in IRQ context: re-arm on an absolute schedule (no drift), then wake the task. */
static void wheel_alarm_isr(uint alarm_num)
{
    s_next_target = delayed_by_us(s_next_target, WHEEL_PERIOD_US);
    while (hardware_alarm_set_target(alarm_num, s_next_target)) {
        /* Target already passed: skip the missed period(s) rather than burst-fire. */
        s_stats.missed_alarms++;
        s_next_target = delayed_by_us(s_next_target, WHEEL_PERIOD_US);
    }

    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void trigger_init(void)
{
    _Static_assert(WHEEL_TIMER_IRQ_PRIORITY >= configMAX_SYSCALL_INTERRUPT_PRIORITY,
                  "wheel timer IRQ would be above the FreeRTOS syscall mask");

    s_alarm = hardware_alarm_claim_unused(true);
    irq_set_priority(hardware_alarm_get_irq_num((uint)s_alarm), WHEEL_TIMER_IRQ_PRIORITY);
    hardware_alarm_set_callback((uint)s_alarm, wheel_alarm_isr);

    s_next_target = make_timeout_time_us(WHEEL_PERIOD_US);
    hardware_alarm_set_target((uint)s_alarm, s_next_target);
}

static void trigger_wait(void)
{
    /* Count > 1 means the alarm fired again before the previous iteration finished. */
    uint32_t pending = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (pending > 1) {
        s_stats.missed_wakeups += pending - 1;
    }
}

#else /* CAMBOT_WHEEL_TICK_TRIGGER */

static TickType_t s_last_wake;

static void trigger_init(void)
{
    _Static_assert(WHEEL_PERIOD_US % (1000000u / configTICK_RATE_HZ) == 0,
                  "wheel period must be a whole number of ticks");
    s_last_wake = xTaskGetTickCount();
}

static void trigger_wait(void)
{
    if (xTaskDelayUntil(&s_last_wake, pdMS_TO_TICKS(WHEEL_PERIOD_US / 1000u)) == pdFALSE) {
        s_stats.missed_wakeups++;
    }
}

#endif /* CAMBOT_WHEEL_TICK_TRIGGER */

static void wheel_task(void *arg)
{
    (void)arg;

    wheel_cmd_t cmd = {WHEEL_MODE_DUTY, 0.0f, 0.0f};
    int32_t prev_l, prev_r;

    float lim = motor_get_duty_limit();
    pi_ctrl_t pi_l, pi_r;
    pi_init(&pi_l, WHEEL_L_KP, WHEEL_L_KI, WHEEL_L_KFF, -lim, lim);
    pi_init(&pi_r, WHEEL_R_KP, WHEEL_R_KI, WHEEL_R_KFF, -lim, lim);
    float speed_l = 0.0f, speed_r = 0.0f;
    encoder_read(&prev_l, &prev_r);

    /* Armed from inside the task so the ISR never notifies before the scheduler runs. */
    trigger_init();

    for (;;) {
        trigger_wait();
#ifdef PIN_MARK_WHEEL   /* [gimbal] marker builds only: GP9 is gimbal pitch W otherwise */
        gpio_put(PIN_MARK_WHEEL, 1);
#endif

        int32_t cnt_l, cnt_r;
        encoder_read(&cnt_l, &cnt_r);
        int32_t d_l = (int32_t)((uint32_t)cnt_l - (uint32_t)prev_l);
        int32_t d_r = (int32_t)((uint32_t)cnt_r - (uint32_t)prev_r);
        prev_l = cnt_l;
        prev_r = cnt_r;

        float raw_l = (float)d_l * (RAD_PER_COUNT / WHEEL_DT_S);
        float raw_r = (float)d_r * (RAD_PER_COUNT / WHEEL_DT_S);
        speed_l += WHEEL_SPEED_ALPHA * (raw_l - speed_l);
        speed_r += WHEEL_SPEED_ALPHA * (raw_r - speed_r);

        /* Keep the last command until a newer one arrives. */
        wheel_cmd_t next;
        if (xQueueReceive(s_cmd_mailbox, &next, 0) == pdPASS) {
            if (next.mode != cmd.mode) {
                pi_reset(&pi_l);
                pi_reset(&pi_r);
            }
            cmd = next;
        }

        /* The PI must saturate at the same limit the driver clamps to, or anti-windup breaks. */
        float now_lim = motor_get_duty_limit();
        if (now_lim != lim) {
            lim = now_lim;
            pi_set_limits(&pi_l, -lim, lim);
            pi_set_limits(&pi_r, -lim, lim);
        }

        float duty_l, duty_r;
        if (cmd.mode == WHEEL_MODE_SPEED) {
            duty_l = pi_update(&pi_l, cmd.l, speed_l, WHEEL_DT_S);
            duty_r = pi_update(&pi_r, cmd.r, speed_r, WHEEL_DT_S);
        } else {
            duty_l = cmd.l;
            duty_r = cmd.r;
        }
        motor_set(duty_l, duty_r);

        taskENTER_CRITICAL();
        s_state.mode = cmd.mode;
        s_state.count_l = cnt_l;
        s_state.count_r = cnt_r;
        s_state.speed_l = speed_l;
        s_state.speed_r = speed_r;
        s_state.target_l = cmd.mode == WHEEL_MODE_SPEED ? cmd.l : 0.0f;
        s_state.target_r = cmd.mode == WHEEL_MODE_SPEED ? cmd.r : 0.0f;
        s_state.duty_l = duty_l;
        s_state.duty_r = duty_r;
        s_stats.iterations++;
        taskEXIT_CRITICAL();

#ifdef CAMBOT_MOTOR_TEST
        if (s_log_n < s_log_len) {
            s_log_buf[s_log_n] = (wheel_sample_t){
                .target = cmd.l, .count_l = cnt_l, .count_r = cnt_r,
                .speed_l = speed_l, .speed_r = speed_r, .duty_l = duty_l, .duty_r = duty_r,
            };
            s_log_n++;
        }
#endif

#ifdef PIN_MARK_WHEEL
        gpio_put(PIN_MARK_WHEEL, 0);
#endif
    }
}

void wheel_loop_start(UBaseType_t priority)
{
#ifdef PIN_MARK_WHEEL
    gpio_init(PIN_MARK_WHEEL);
    gpio_set_dir(PIN_MARK_WHEEL, GPIO_OUT);
    gpio_put(PIN_MARK_WHEEL, 0);
#endif

    motor_init();   /* standby, duty 0 */
    encoder_init();

    /* hard_assert (SDK, always on, also in NDEBUG builds) for init-time failures. */
    s_cmd_mailbox = xQueueCreate(1, sizeof(wheel_cmd_t));
    hard_assert(s_cmd_mailbox != NULL);

    BaseType_t ok = xTaskCreate(wheel_task, "wheel", 512, NULL, priority, &s_task);
    hard_assert(ok == pdPASS);
}

void wheel_loop_set_duty(float left, float right)
{
    wheel_cmd_t cmd = {WHEEL_MODE_DUTY, left, right};
    xQueueOverwrite(s_cmd_mailbox, &cmd);
}

void wheel_loop_set_speed(float left, float right)
{
    wheel_cmd_t cmd = {WHEEL_MODE_SPEED, left, right};
    xQueueOverwrite(s_cmd_mailbox, &cmd);
}

wheel_state_t wheel_loop_get_state(void)
{
    wheel_state_t snap;
    taskENTER_CRITICAL();
    snap = s_state;
    taskEXIT_CRITICAL();
    return snap;
}

#ifdef CAMBOT_MOTOR_TEST
void wheel_loop_log_start(wheel_sample_t *buf, uint32_t n)
{
    s_log_len = 0;      /* stop first, so the wheel task never sees a half-set log */
    s_log_buf = buf;
    s_log_n = 0;
    s_log_len = n;
}

bool wheel_loop_log_done(void)
{
    return s_log_n >= s_log_len;
}
#endif

wheel_loop_stats_t wheel_loop_get_stats(void)
{
    wheel_loop_stats_t snap;
    taskENTER_CRITICAL();
    snap = s_stats;
    taskEXIT_CRITICAL();
    return snap;
}

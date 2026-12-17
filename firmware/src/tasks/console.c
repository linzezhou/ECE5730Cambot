#include "tasks/console.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "task.h"

#include "gimbal.h"
#include "tasks/motion.h"
#include "tasks/wheel_loop.h"

#define POLL_MS         10
#define DEFAULT_S       2.0f
#define MAX_S           30.0f
#define MAX_V           1.0f    /* m/s; sanity bound, the wheel-speed cap acts first */
#define MAX_W           10.0f   /* rad/s */

static void print_help(void)
{
    printf("commands:\n"
           "  go <v m/s> <w rad/s> [s]  drive (w + = left turn), default %.0f s, max %.0f s\n"
           "  spin <w rad/s> [s]        turn on the spot\n"
           "  stop | x | <Enter>        stop now\n"
           "  s                         status\n"
           "  g | g status              gimbal status (camera and base IMUs)\n"
           "  g <command>               gimbal: f/F deg, d/D kp ki kd, b/B kff, h/H V,\n"
           "                            v/V rad/s, p/P u v w, l 0..3, s (release axes)\n"
           "  hang                      fault injection: watchdog reset\n"
           "  h                         this help\n",
           (double)DEFAULT_S, (double)MAX_S);
}

static void print_status(void)
{
    motion_status_t m = motion_get_status();
    wheel_state_t s = wheel_loop_get_state();
    printf("motion %s v=%+.2f w=%+.2f -> wheel set L=%+.2f R=%+.2f rad/s, %lu ms left, timeouts=%lu stalls=%lu\n",
           m.active ? "ON " : "off", (double)m.v, (double)m.w, (double)m.wheel_l, (double)m.wheel_r,
           (unsigned long)m.remaining_ms, (unsigned long)m.timeouts, (unsigned long)m.stalls);
    printf("wheels speed L=%+.2f R=%+.2f rad/s  duty L=%+.3f R=%+.3f\n",
           (double)s.speed_l, (double)s.speed_r, (double)s.duty_l, (double)s.duty_r);
}

static void drive(float v, float w, float secs)
{
    if (!isfinite(v) || !isfinite(w) || fabsf(v) > MAX_V || fabsf(w) > MAX_W) {
        printf("? need |v| <= %.1f m/s, |w| <= %.0f rad/s\n", (double)MAX_V, (double)MAX_W);
        return;
    }
    if (!(secs > 0.0f && secs <= MAX_S)) {
        printf("? seconds must be in (0, %.0f]\n", (double)MAX_S);
        return;
    }
    motion_command(v, w, (uint32_t)(secs * 1000.0f));
    printf("ok go v=%+.2f w=%+.2f for %.1f s\n", (double)v, (double)w, (double)secs);
}

static void handle_line(const char *line)
{
    char cmd[8] = "";
    float a = 0.0f, b = 0.0f, c = DEFAULT_S;
    int after_cmd = 0;
    int n = sscanf(line, "%7s%n %f %f %f", cmd, &after_cmd, &a, &b, &c);

    if (n <= 0 || !strcmp(cmd, "stop") || !strcmp(cmd, "x")) {
        motion_stop();
        printf("ok stop\n");
    } else if (!strcmp(cmd, "go")) {
        if (n < 3) {
            printf("? usage: go <v m/s> <w rad/s> [s]\n");
            return;
        }
        drive(a, b, n >= 4 ? c : DEFAULT_S);
    } else if (!strcmp(cmd, "spin")) {
        if (n < 2) {
            printf("? usage: spin <w rad/s> [s]\n");
            return;
        }
        drive(0.0f, a, n >= 3 ? b : DEFAULT_S);
    } else if (!strcmp(cmd, "s")) {
        print_status();
    } else if (!strcmp(cmd, "g")) {
#ifdef CAMBOT_WHEEL_MARKER
        (void)after_cmd;    /* [gimbal] marker builds do not start the gimbal (GP9/26/27) */
        printf("? gimbal not started in a CAMBOT_WHEEL_MARKER build\n");
#else
        const char *args = line + after_cmd;
        args += strspn(args, " \t");
        size_t word_len = strcspn(args, " \t");
        if (!word_len || (word_len == 6 && !strncmp(args, "status", 6))) {
            gimbal_print_status();
        } else if (word_len != 1 || !gimbal_command(args)) {
            printf("? invalid gimbal command, axis not ready or queue full\n");
        }
#endif
    } else if (!strcmp(cmd, "hang")) {
        printf("hang: spinning at top priority, expect a watchdog reset in %d ms\n", MOTION_WATCHDOG_MS);
        vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);
        for (;;) {
        }
    } else if (!strcmp(cmd, "h") || !strcmp(cmd, "?")) {
        print_help();
    } else {
        printf("? unknown '%s', h for help\n", cmd);
    }
}

static void console_task(void *arg)
{
    (void)arg;
    char line[64];
    unsigned len = 0;
    bool last_cr = false;

    print_help();
    for (;;) {
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\n' && last_cr) {    /* second half of CR LF */
                last_cr = false;
                continue;
            }
            last_cr = ch == '\r';
            if (ch == '\r' || ch == '\n') {
                line[len] = '\0';
                len = 0;
                handle_line(line);
            } else if (len < sizeof line - 1) {
                line[len++] = (char)ch;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

void console_start(UBaseType_t priority)
{
    BaseType_t ok = xTaskCreate(console_task, "console", 1024, NULL, priority, NULL);
    hard_assert(ok == pdPASS);
}

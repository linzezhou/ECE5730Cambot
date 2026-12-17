/**
 * Gimbal tasks, commands and status, see gimbal.h. Control law in foc.c, IMU drivers in imu.c / base_imu.c.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "gimbal.h"
#include "foc.h"
#include "imu.h"
#include "base_imu.h"
#include "i2c_bus.h"

#define IMU_PERIOD_MS   10              // IMU read period (100 Hz)
#define CMD_Q_N         8
#define LOG_Q_N         512             // data stream rows waiting to be printed

typedef struct {                        // one IMU sample, gim_imu -> gim_drive (mailbox, newest only)
    float cam_p, cam_r, base_p, base_r; // deg, gimbal frame
    bool  cam_ok, base_ok;
} imu_sample_t;

typedef struct {                        // one command, gimbal_command -> gim_drive
    char  c;
    float v[3];
} cmd_t;

typedef struct {                        // one data stream row, gim_drive -> gim_log
    char     axis;
    uint8_t  mode;
    uint32_t t_ms;
    float    v[8];
} log_row_t;

static QueueHandle_t imu_box, cmd_q, log_q;
static TaskHandle_t  h_drive, h_imu, h_log;
static gimbal_status_t snap;            // copied under taskENTER_CRITICAL
static bool cam_ok_init, base_ok_init;
static volatile int  log_axes;
static volatile uint32_t log_drop, imu_count;

// ==================================================================
// IMU filter output -> gimbal frame (deg): camera (foc.h), base (swap, DIR, SCALE, OFFSET, base_imu.h)
// ==================================================================
static float cam_pitch_of (const imu_angles_t *a) { return IMU_PITCH_SCALE * (a->pitch - IMU_PITCH_OFFSET_DEG); }
static float cam_roll_of (const imu_angles_t *a)  { return IMU_ROLL_SCALE  * (a->roll  - IMU_ROLL_OFFSET_DEG); }
static void base_map (const imu_angles_t *b, float *roll, float *pitch) {
    float br = BASE_IMU_SWAP_AXES ? b->pitch : b->roll;
    float bp = BASE_IMU_SWAP_AXES ? b->roll  : b->pitch;
    *roll  = BASE_IMU_ROLL_DIR  * BASE_IMU_ROLL_SCALE  * (br - BASE_IMU_ROLL_OFFSET_DEG);
    *pitch = BASE_IMU_PITCH_DIR * BASE_IMU_PITCH_SCALE * (bp - BASE_IMU_PITCH_OFFSET_DEG);
}

// ==================================================================
// Boot calibration of one axis (gim_init, before gim_imu runs, so it reads the IMUs itself)
//   1. ramp the field up at electrical 0: the rotor jumps to the nearest pole (up to +-25.7 deg)
//   2. motor angle m0 = cam - base (absolute IMU angles, any pose)
//   3. test step +30 deg electrical (-30 if the arm rests on a stop): the way the camera moves -> dir
//   4. e0 so that electrical 0 <-> m0, then turn the camera to the target (level) at FIELD_RATE_DPS
//      (pitch first: with the camera hanging near pitch 90 the roll angle is not defined)
// The IMUs are read every 10 ms the whole time, so their filters follow the jump.
// false = the rotor did not follow the field (motor power / phase wires?), the axis stays released.
// ==================================================================
// read both IMUs n times, 10 ms apart; average angle of this axis (camera, base), as differences
// from the first sample so angles near +-180 don't average to 0
static void imu_average (const axis_t *a, int n, float *cam, float *base) {
    imu_angles_t ia, ib;
    float c0 = 0, b0 = 0, sc = 0, sb = 0, br, bp;
    int nc = 0, nb = 0;
    for (int i = 0; i < n; i++) {
        if (imu_read(&ia)) {
            float v = (a == &axis_pitch) ? cam_pitch_of(&ia) : cam_roll_of(&ia);
            if (nc == 0) c0 = v;
            sc += Wrap_180(v - c0);
            nc++;
        }
        if (base_ok_init && base_imu_read(&ib)) {
            base_map(&ib, &br, &bp);
            float v = (a == &axis_pitch) ? bp : br;
            if (nb == 0) b0 = v;
            sb += Wrap_180(v - b0);
            nb++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    *cam  = nc ? Wrap_180(c0 + sc / nc) : 0.0f;
    *base = nb ? Wrap_180(b0 + sb / nb) : 0.0f;
}

static bool field_boot (axis_t *a, const char *name) {
    float cam, base, cam1, base1, c, b;
    printf("[%s field] calibrating (any pose, no need to hold)\r\n", name);
    for (int i = 1; i <= 50; i++) {                             // lock: ramp up at electrical 0 (0.5 s)
        a->phase(a->uhold * i / 50, 0, 0);
        imu_average(a, 1, &c, &b);
    }
    imu_average(a, 30, &c, &b);                                 // settle
    imu_average(a, 20, &cam, &base);
    float dm = 0, ratio = 0;
    for (int sgn = 1; sgn >= -1 && ratio < 0.3f; sgn -= 2) {    // test step, other side if blocked
        for (int i = 1; i <= 10; i++) {
            a->phase(a->uhold, 0, sgn * FIELD_TEST_E * i / 10);
            imu_average(a, 1, &c, &b);
        }
        imu_average(a, 20, &c, &b);
        imu_average(a, 20, &cam1, &base1);
        for (int i = 9; i >= 0; i--) {                          // back to electrical 0
            a->phase(a->uhold, 0, sgn * FIELD_TEST_E * i / 10);
            imu_average(a, 1, &c, &b);
        }
        imu_average(a, 20, &c, &b);
        dm = sgn * (Wrap_180(cam1 - cam) - Wrap_180(base1 - base));    // motor angle change for +30 electrical
        ratio = fabsf(dm) / (FIELD_TEST_E * RAD2DEG / POLE_PAIRS);      // ~1 if the rotor followed
    }
    float m0 = Wrap_180(cam - base);                            // motor angle at electrical 0
    a->dir = (dm >= 0) ? 1.0f : -1.0f;
    a->e0  = -a->dir * Mech2ElecAngle(m0 * DEG2RAD);
    printf("[%s field] cam %.2f base %.2f deg | lock m0 %.2f deg | test step %.2f deg (ratio %.2f) dir %+.0f | e0 %.3f rad\r\n",
           name, cam, base, m0, dm, ratio, a->dir, a->e0);
    if (ratio < 0.3f) {
        a->phase(0, 0, 0);                                      // released
        printf("[%s field] rotor did not follow the field: released (check motor power / phase wires)\r\n", name);
        return false;
    }
    float m1 = constrain(a->target - b, a->min_deg, a->max_deg);
    int steps = (int)(fabsf(Wrap_180(m1 - m0)) / FIELD_RATE_DPS * 100.0f) + 20;    // 10 ms per step
    for (int i = 1; i <= steps; i++) {
        float m = m0 + Wrap_180(m1 - m0) * i / steps;
        a->phase(a->uhold, 0, a->dir * Mech2ElecAngle(m * DEG2RAD) + a->e0);
        imu_average(a, 1, &c, &b);
    }
    imu_average(a, 20, &c, &b);
    a->now = a->cmd = m1;
    *a->imu  = c;                                               // gim_drive starts mode 6 from these
    *a->base = b;
    printf("[%s field] turned to %.2f deg: camera %.2f deg\r\n", name, m1, c);
    return true;
}

// ==================================================================
// Tasks
// ==================================================================
static void imu_task (void *arg) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        imu_angles_t ia, ib;
        imu_sample_t s = {0};
        s.cam_ok = imu_read(&ia);               // on a failed read: the last good attitude
        s.cam_p = cam_pitch_of(&ia);
        s.cam_r = cam_roll_of(&ia);
        if (base_ok_init) {
            s.base_ok = base_imu_read(&ib);
            base_map(&ib, &s.base_r, &s.base_p);
        }
        xQueueOverwrite(imu_box, &s);
        imu_count++;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

// commands run here, between two control steps, so they never race the control law
static void apply_cmd (const cmd_t *c) {
    bool roll = (c->c >= 'A' && c->c <= 'Z');
    axis_t *a = roll ? &axis_roll : &axis_pitch;
    switch (roll ? c->c - 'A' + 'a' : c->c) {
    case 'f': a->target = constrain(c->v[0], a->min_deg, a->max_deg); a->mode = 6; break;
    case 'd': a->kp = c->v[0]; a->ki = c->v[1]; a->kd = c->v[2]; break;
    case 'b': a->kff = c->v[0]; break;
    case 'h': a->uhold = constrain(c->v[0], 0.0f, UQ_LIMIT); break;
    case 'v': a->ol_speed = c->v[0]; a->mode = 1; break;
    case 'p': a->mode = a->last_mode = 2; a->pwm(c->v[0], c->v[1], c->v[2]); break;
    case 's': axis_pitch.mode = 0; axis_roll.mode = 0; break;
    case 'l': log_axes = (int)c->v[0] & 3; break;
    }
}

static void axis_status (const axis_t *a, gimbal_axis_status_t *s) {
    s->mode = a->mode;  s->ready = a->ready;
    s->cam = Axis_Cam(a);  s->base = Axis_Base(a);
    s->cmd = a->cmd;  s->held = a->now;  s->target = a->target;
    s->kp = a->kp;  s->ki = a->ki;  s->kd = a->kd;  s->kff = a->kff;  s->uhold = a->uhold;
    s->slips = a->slips;
}

static float norm3 (const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// data stream row of one axis: target_vel = motor cmd, speed = motor angle from the IMUs (cam - base),
// uq = hold voltage, angle = field held, pos_target = target, imu / base = camera / base, base_other
static void log_axis (char name, const axis_t *a, uint32_t t_ms, float base_other) {
    log_row_t r = { name, (uint8_t)a->mode, t_ms,
                    { a->cmd, Axis_Cam(a) - Axis_Base(a), a->uhold, a->now, a->target, Axis_Cam(a), Axis_Base(a), base_other } };
    if (xQueueSend(log_q, &r, 0) != pdTRUE) log_drop++;
}

static void drive_task (void *arg) {
    TickType_t wake = xTaskGetTickCount();
    uint32_t ticks = 0, drive_n = 0, imu_n0 = imu_count, sec_us = time_us_32();
    gimbal_status_t s = snap;
    s.cam_imu_ok = cam_ok_init;
    s.base_imu_ok = base_ok_init;
    for (;;) {
        cmd_t c;
        while (xQueueReceive(cmd_q, &c, 0) == pdTRUE) apply_cmd(&c);
        imu_sample_t m;
        bool imu_new = false;
        if (xQueueReceive(imu_box, &m, 0) == pdTRUE) {
            imu_pitch = m.cam_p;  imu_roll = m.cam_r;
            base_pitch = m.base_p;  base_roll = m.base_r;
            s.cam_imu_ok = m.cam_ok;
            s.base_imu_ok = m.base_ok;
            imu_new = m.cam_ok;
        }
        Axis_Run(&axis_pitch, imu_new);
        Axis_Run(&axis_roll, imu_new);
        drive_n++;

        if (log_axes) {
            uint32_t t_ms = (uint32_t)(time_us_64() / 1000u);
            if (log_axes & 1) log_axis('p', &axis_pitch, t_ms, base_roll);
            if (log_axes & 2) log_axis('r', &axis_roll, t_ms, base_pitch);
        }
        if (++ticks % 10 == 0) {                // status snapshot, 100 Hz
            uint32_t now = time_us_32();
            if (now - sec_us >= 1000000u) {     // loop rates / stacks once a second
                s.drive_hz = drive_n;  s.imu_hz = imu_count - imu_n0;
                drive_n = 0;  imu_n0 = imu_count;  sec_us = now;
                s.stack_free[0] = uxTaskGetStackHighWaterMark(h_drive);
                s.stack_free[1] = uxTaskGetStackHighWaterMark(h_imu);
                s.stack_free[2] = uxTaskGetStackHighWaterMark(h_log);
            }
            s.running = true;
            axis_status(&axis_pitch, &s.pitch);
            axis_status(&axis_roll, &s.roll);
            s.cam_errors = imu_status()->i2c_errors;  s.base_errors = base_imu_status()->i2c_errors;
            s.cam_accel_g = norm3(imu_status()->accel_g);  s.base_accel_g = norm3(base_imu_status()->accel_g);
            s.log_axes = log_axes;  s.log_drop = log_drop;
            taskENTER_CRITICAL();
            snap = s;
            taskEXIT_CRITICAL();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}

static void log_task (void *arg) {
    log_row_t r;
    for (;;) {
        xQueueReceive(log_q, &r, portMAX_DELAY);
        printf("D,%c,%lu,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n", r.axis, (unsigned long)r.t_ms, r.mode,
               r.v[0], r.v[1], r.v[2], r.v[3], r.v[4], r.v[5], r.v[6], r.v[7]);
    }
}

static void init_task (void *arg) {
    printf("[imu] I2C%u SDA=GP%u SCL=GP%u; keep still for gyro calibration\r\n",
           i2c_get_index(IMU_I2C), IMU_SDA_PIN, IMU_SCL_PIN);
    cam_ok_init = imu_init();
    printf("[imu] init %s\r\n", cam_ok_init ? "ok" : "failed (no stepping without the camera IMU)");
    printf("[base imu] I2C%u SDA=GP%u SCL=GP%u; keep the base still\r\n",
           i2c_get_index(BASE_IMU_I2C), BASE_IMU_SDA_PIN, BASE_IMU_SCL_PIN);
    base_ok_init = base_imu_init();
    printf("[base imu] init %s\r\n", base_ok_init ? "ok" : "failed (base = 0: no feedforward, no slip check)");
    if (cam_ok_init) {
        axis_pitch.ready = field_boot(&axis_pitch, "pitch");
        axis_roll.ready  = field_boot(&axis_roll, "roll");
    }
    axis_pitch.slip_check = axis_roll.slip_check = base_ok_init;
    if (axis_pitch.ready) axis_pitch.mode = 6;
    if (axis_roll.ready)  axis_roll.mode = 6;
#if (configNUMBER_OF_CORES > 1) && (configUSE_CORE_AFFINITY == 1)
    // [gimbal] SMP: created already pinned (GIMBAL_CORE_MASK), so they never start on the other core
    hard_assert(xTaskCreateAffinitySet(imu_task, "gim_imu", 1024, NULL, GIMBAL_PRIO_IMU,
                                       GIMBAL_CORE_MASK, &h_imu) == pdPASS);
    hard_assert(xTaskCreateAffinitySet(drive_task, "gim_drive", 1024, NULL, GIMBAL_PRIO_DRIVE,
                                       GIMBAL_CORE_MASK, &h_drive) == pdPASS);
#else
    hard_assert(xTaskCreate(imu_task, "gim_imu", 1024, NULL, GIMBAL_PRIO_IMU, &h_imu) == pdPASS);
    hard_assert(xTaskCreate(drive_task, "gim_drive", 1024, NULL, GIMBAL_PRIO_DRIVE, &h_drive) == pdPASS);
#endif
    vTaskDelete(NULL);
}

// ==================================================================
// Public
// ==================================================================
void gimbal_start (void) {
    // Set equal phase voltages before enabling just the gimbal slices.
    pwm_reset_all();
    setPwm(HALF_V, HALF_V, HALF_V);
    setPwm_roll(HALF_V, HALF_V, HALF_V);
    hw_set_bits(&pwm_hw->en, (1u << slice_pitch_u_num) | (1u << slice_pitch_v_num) | (1u << slice_pitch_w_num) |
                             (1u << slice_roll_u_num)  | (1u << slice_roll_v_num)  | (1u << slice_roll_w_num));
    i2c_bus_init();
    imu_box = xQueueCreate(1, sizeof(imu_sample_t));
    cmd_q   = xQueueCreate(CMD_Q_N, sizeof(cmd_t));
    log_q   = xQueueCreate(LOG_Q_N, sizeof(log_row_t));
    hard_assert(imu_box && cmd_q && log_q);
    hard_assert(xTaskCreate(log_task, "gim_log", 1024, NULL, GIMBAL_PRIO_LOG, &h_log) == pdPASS);
    hard_assert(xTaskCreate(init_task, "gim_init", 2048, NULL, GIMBAL_PRIO_INIT, NULL) == pdPASS);
}

bool gimbal_command (const char *line) {
    cmd_t c = {0};
    int n = sscanf(line, " %c %f %f %f", &c.c, &c.v[0], &c.v[1], &c.v[2]) - 1;    // number of values
    if (n < 0) return false;
    bool roll = (c.c >= 'A' && c.c <= 'Z');
    switch (roll ? c.c - 'A' + 'a' : c.c) {
    case 'f': if (n < 1 || !(roll ? axis_roll.ready : axis_pitch.ready)) return false; break;
    case 'b': case 'h': case 'v': case 'l': if (n < 1) return false; break;
    case 'd': case 'p': if (n < 3) return false; break;
    case 's': break;
    default:  return false;
    }
    return xQueueSend(cmd_q, &c, 0) == pdTRUE;
}

void gimbal_get_status (gimbal_status_t *s) {
    taskENTER_CRITICAL();
    *s = snap;
    taskEXIT_CRITICAL();
}

static void print_axis (const char *name, const gimbal_axis_status_t *a) {
    printf("%-6s| mode %d %s | cam %.2f base %.2f motor %.2f deg | cmd %.2f held %.2f deg | slip %lu | "
           "target %.1f | d %.2f %.2f %.3f | b %.2f | h %.2f V\r\n",
           name, a->mode, a->ready ? "cal ok" : "no cal", a->cam, a->base, a->cam - a->base, a->cmd, a->held,
           (unsigned long)a->slips, a->target, a->kp, a->ki, a->kd, a->kff, a->uhold);
}

void gimbal_print_status (void) {
    gimbal_status_t s;
    gimbal_get_status(&s);
    if (!s.running) { printf("gimbal | starting (IMU init / boot calibration)\r\n"); return; }
    printf("gimbal| drive %lu Hz imu %lu Hz | log %d drop %lu | stack free drive %lu imu %lu log %lu words\r\n",
           (unsigned long)s.drive_hz, (unsigned long)s.imu_hz, s.log_axes, (unsigned long)s.log_drop,
           (unsigned long)s.stack_free[0], (unsigned long)s.stack_free[1], (unsigned long)s.stack_free[2]);
    print_axis("pitch", &s.pitch);
    print_axis("roll", &s.roll);
    printf("imu   | camera 0x%02X %s err %lu |a| %.3f g | base 0x%02X %s err %lu |a| %.3f g\r\n",
           IMU_I2C_ADDR, s.cam_imu_ok ? "ok" : "FAILED", (unsigned long)s.cam_errors, s.cam_accel_g,
           BASE_IMU_I2C_ADDR, s.base_imu_ok ? "ok" : "offline", (unsigned long)s.base_errors, s.base_accel_g);
}

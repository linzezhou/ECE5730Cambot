// sensors.c - ultrasonic and VL6180 drivers (see sensors.h)
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"   // [fix] save_and_disable_interrupts
#include "hardware/i2c.h"
#include "sensors.h"
#if GIMBAL_ROBOT_PINS
// [gimbal] I2C1 GP14/15 is shared with the gimbal's two MPU6050s (0x68 / 0x69), which run on
// the other core: every VL6180 transaction takes the bus mutex of lib/foc_control/i2c_bus.c.
#include "i2c_bus.h"
#define VL_LOCK()   i2c_bus_lock(VL_LOCK_MS)
#define VL_UNLOCK() i2c_bus_unlock()
#else
#define VL_LOCK()   true
#define VL_UNLOCK() ((void)0)
#endif

// =====================================================================================
// Ultrasonic
// =====================================================================================

// Echo width -> distance: speed of sound 343 m/s = 0.343 mm/us, halved for the round trip
#define US_MM_PER_US      0.1715f
#define US_MAX_ECHO_US    25000u   // > ~4.3 m is treated as "no echo"
#define US_STALE_US       250000u  // each sensor fires every 120 ms; older than 250 ms = stale

typedef struct {
    uint     trig, echo;
    volatile uint32_t rise_us, width_us, done_at_us;
    volatile bool     have, waiting_for_fall;
} us_t;

static us_t us[US_COUNT] = {
    [US_FRONT] = { .trig = US_FRONT_TRIG, .echo = US_FRONT_ECHO },
    [US_RIGHT] = { .trig = US_RIGHT_TRIG, .echo = US_RIGHT_ECHO },
};

// The CYW43 Wi-Fi chip also uses the GPIO interrupt, so each Echo pin gets its own
// "raw" handler, which can coexist with it. A handler only looks at its own pin.
static void echo_edge(us_t *u) {
    uint32_t ev = gpio_get_irq_event_mask(u->echo);
    uint32_t now = time_us_32();
    // Both edges pending: their timing/order is unavailable, so discard this pulse.
    if ((ev & (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL)) ==
        (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL)) {
        gpio_acknowledge_irq(u->echo, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
        u->waiting_for_fall = false;
        return;
    }
    if (ev & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(u->echo, GPIO_IRQ_EDGE_RISE);
        u->rise_us = now;
        u->waiting_for_fall = true;
    }
    if (ev & GPIO_IRQ_EDGE_FALL) {
        gpio_acknowledge_irq(u->echo, GPIO_IRQ_EDGE_FALL);
        if (!u->waiting_for_fall) return;
        u->waiting_for_fall = false;
        uint32_t width_us = now - u->rise_us;
        if (width_us == 0 || width_us > US_MAX_ECHO_US) return;
        u->width_us = width_us;
        u->done_at_us = now;
        u->have = true;
    }
}
static void echo_irq_front(void) { echo_edge(&us[US_FRONT]); }
static void echo_irq_right(void) { echo_edge(&us[US_RIGHT]); }

void ultrasonic_init(void) {
    static void (*const handlers[US_COUNT])(void) = { echo_irq_front, echo_irq_right };
    for (int i = 0; i < US_COUNT; i++) {
        gpio_init(us[i].trig);
        gpio_set_dir(us[i].trig, GPIO_OUT);
        gpio_put(us[i].trig, 0);

        gpio_init(us[i].echo);
        gpio_set_dir(us[i].echo, GPIO_IN);
        gpio_pull_down(us[i].echo);
        us[i].waiting_for_fall = false;
        gpio_add_raw_irq_handler(us[i].echo, handlers[i]);
        gpio_set_irq_enabled(us[i].echo, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    }
    irq_set_enabled(IO_IRQ_BANK0, true);   // enabled on the calling core (core 1)
}

void ultrasonic_trigger(int idx) {
    if (idx < 0 || idx >= US_COUNT) return;
    // A new trigger must not complete an unfinished pulse from the previous cycle.
    // [fix] Both steps with interrupts off: an echo edge in between could set
    // waiting_for_fall again and leave the reset half done.
    uint32_t irq_state = save_and_disable_interrupts();
    us[idx].waiting_for_fall = false;
    gpio_acknowledge_irq(us[idx].echo, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    restore_interrupts(irq_state);
    gpio_put(us[idx].trig, 1);
    busy_wait_us_32(10);
    gpio_put(us[idx].trig, 0);
}

// [fix] Width, time and "have" are written by the echo interrupt: copy all three with
// interrupts off, so the distance and its stamp always belong to the same echo.
bool ultrasonic_get_sample(int idx, uint16_t *mm, uint32_t *stamp) {
    if (idx < 0 || idx >= US_COUNT) return false;
    us_t *u = &us[idx];
    uint32_t irq_state = save_and_disable_interrupts();
    bool have = u->have;
    uint32_t w = u->width_us, done = u->done_at_us;
    restore_interrupts(irq_state);
    if (stamp) *stamp = done;
    if (!have) return false;
    if ((time_us_32() - done) > US_STALE_US) return false;
    if (w == 0 || w > US_MAX_ECHO_US) return false;
    *mm = (uint16_t)(w * US_MM_PER_US);
    return true;
}

bool ultrasonic_get_mm(int idx, uint16_t *mm) {
    return ultrasonic_get_sample(idx, mm, NULL);
}

uint32_t ultrasonic_stamp(int idx) {            // [fix] time of the last completed echo
    return (idx >= 0 && idx < US_COUNT) ? us[idx].done_at_us : 0;
}

// =====================================================================================
// VL6180 time-of-flight

#define VL_I2C             i2c1
#define VL_I2C_HZ          400000
#define VL_DEFAULT_ADDR    0x29
#define VL_I2C_TIMEOUT_US  2000   // each I2C transfer gives up after 2 ms: a dead sensor cannot hang us
#define VL_STALE_MS        200    // result older than this is invalid
#define VL_MEAS_TIMEOUT_MS 60     // a measurement not done after 60 ms is abandoned
#define VL_LOCK_MS         20     // [gimbal] wait for the shared bus, then count an I2C error
// [recover] A ToF that lost power (motor current spike) comes back at 0x29 without its settings,
// so the rear one clashes with the front one. Restart both (XSHUT sequence) when one fails this
// many polls in a row, or retry a missing one; at most once per VL_RESTART_GAP_MS.
#define VL_RESTART_AFTER   25
#define VL_RESTART_GAP_MS  1000

// Registers (16-bit addresses)
#define REG_MODEL_ID            0x000   // reads 0xB4
#define REG_FRESH_OUT_OF_RESET  0x016
#define REG_SYSRANGE_START      0x018
#define REG_INTERRUPT_CLEAR     0x015
#define REG_RESULT_RANGE_STATUS 0x04D
#define REG_RESULT_INT_STATUS   0x04F
#define REG_RESULT_RANGE_VAL    0x062
#define REG_I2C_SLAVE_ADDR      0x212   // new 7-bit I2C address

typedef struct {
    const char *name;
    uint        ce;             // XSHUT pin
    uint8_t     addr;           // address used after bring-up
    bool        present, measuring, have;
    uint32_t    meas_start_ms, last_ms;
    uint16_t    last_mm;
    uint32_t    n_meas, n_valid, n_timeout, n_i2c_err;
    uint8_t     last_err, last_raw;
    uint32_t    err_run;        // [recover] failed I2C transfers in a row while polling
} vl_t;

static uint32_t vl_restarts, vl_last_restart_ms;   // [recover]

static vl_t vl[VL_COUNT] = {
    [VL_FRONT] = { .name = "front", .ce = VL_FRONT_CE, .addr = 0x29 },
    [VL_REAR]  = { .name = "rear",  .ce = VL_REAR_CE,  .addr = 0x30 },
};

static bool wr8(uint8_t addr, uint16_t reg, uint8_t val) {
    uint8_t b[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, val };
    if (!VL_LOCK()) return false;              // [gimbal] shared bus
    bool ok = i2c_write_timeout_us(VL_I2C, addr, b, 3, false, VL_I2C_TIMEOUT_US) == 3;
    i2c_bus_report(ok);                        // [recover] shared bus: recover after a run of failures
    VL_UNLOCK();
    return ok;
}

static bool rd8(uint8_t addr, uint16_t reg, uint8_t *val) {
    uint8_t a[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    if (!VL_LOCK()) return false;              // [gimbal] one lock for write + repeated START + read
    bool ok = i2c_write_timeout_us(VL_I2C, addr, a, 2, true, VL_I2C_TIMEOUT_US) == 2 &&
              i2c_read_timeout_us(VL_I2C, addr, val, 1, false, VL_I2C_TIMEOUT_US) == 1;
    i2c_bus_report(ok);                        // [recover]
    VL_UNLOCK();
    return ok;
}

// Mandatory private settings from ST application note AN4545, then recommended public ones.
static bool load_settings(uint8_t addr) {
    static const uint16_t regs[][2] = {
        {0x0207, 0x01}, {0x0208, 0x01}, {0x0096, 0x00}, {0x0097, 0xfd},
        {0x00e3, 0x00}, {0x00e4, 0x04}, {0x00e5, 0x02}, {0x00e6, 0x01},
        {0x00e7, 0x03}, {0x00f5, 0x02}, {0x00d9, 0x05}, {0x00db, 0xce},
        {0x00dc, 0x03}, {0x00dd, 0xf8}, {0x009f, 0x00}, {0x00a3, 0x3c},
        {0x00b7, 0x00}, {0x00bb, 0x3c}, {0x00b2, 0x09}, {0x00ca, 0x09},
        {0x0198, 0x01}, {0x01b0, 0x17}, {0x01ad, 0x00}, {0x00ff, 0x05},
        {0x0100, 0x05}, {0x0199, 0x05}, {0x01a6, 0x1b}, {0x01ac, 0x3e},
        {0x01a7, 0x1f}, {0x0030, 0x00},
        {0x0011, 0x10},   // GPIO1 as interrupt output (unused, but recommended)
        {0x010a, 0x30},   // averaging sample period
        {0x003f, 0x46},   // ambient light analog gain
        {0x0031, 0xFF},   // auto-calibration period
        {0x0040, 0x63},   // ambient light integration time 100 ms
        {0x002e, 0x01},   // run a temperature calibration once
        {0x001b, 0x09},   // continuous ranging period (unused in single-shot mode)
        {0x003e, 0x31},
        {0x0014, 0x24},   // raise the interrupt status when a range completes
    };
    for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++)
        if (!wr8(addr, regs[i][0], (uint8_t)regs[i][1])) return false;
    return true;
}

// Release sensor idx from reset, find it at 0x29, move it to its own address if needed,
// and load the settings on first power-up.
static void bring_up(int idx, bool verbose) {
    vl_t *v = &vl[idx];
    v->measuring = v->have = false;            // [recover] also used for a run-time restart
    v->err_run = 0;
    gpio_put(v->ce, 1);
    sleep_ms(2);                               // needs >= 1 ms to leave standby

    uint8_t id = 0;
    uint8_t at = VL_DEFAULT_ADDR;
    if (!rd8(at, REG_MODEL_ID, &id) || id != 0xB4) {
        at = v->addr;                          // maybe already moved and never powered off
        if (!rd8(at, REG_MODEL_ID, &id) || id != 0xB4) {
            if (verbose) printf("[tof] %s VL6180 not found (XSHUT=GP%u). Check wiring.\n", v->name, v->ce);
            v->present = false;
            return;
        }
    }
    if (at != v->addr) {
        if (!wr8(at, REG_I2C_SLAVE_ADDR, v->addr)) { v->present = false; return; }
        sleep_ms(1);
    }
    uint8_t fresh = 1;
    rd8(v->addr, REG_FRESH_OUT_OF_RESET, &fresh);
    if (fresh == 1) {
        if (!load_settings(v->addr)) { v->present = false; return; }
        wr8(v->addr, REG_FRESH_OUT_OF_RESET, 0x00);
    }
    v->present = true;
    if (verbose) printf("[tof] %s VL6180 ready at 0x%02x\n", v->name, v->addr);
}

static void vl_start(bool verbose);

void vl6180_init(void) {
#if GIMBAL_ROBOT_PINS
    // [gimbal] The bus belongs to i2c_bus.c (same I2C1, GP14/15, 400 kHz), normally set up by
    // gimbal_start() before the scheduler. Re-running i2c_init() here would reset the block in
    // the middle of an IMU transfer, so only set it up if nobody did (marker builds).
    i2c_bus_init();
#else
    i2c_init(VL_I2C, VL_I2C_HZ);
    gpio_set_function(VL6180_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(VL6180_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(VL6180_SDA_PIN);
    gpio_pull_up(VL6180_SCL_PIN);
#endif

    for (int i = 0; i < VL_COUNT; i++) {
        gpio_init(vl[i].ce);
        gpio_set_dir(vl[i].ce, GPIO_OUT);
    }
    vl_start(true);
}

// [recover] XSHUT sequence: both in reset, then rear (moved to 0x30), then front (0x29).
static void vl_start(bool verbose) {
    // Hold both in reset
    for (int i = 0; i < VL_COUNT; i++) gpio_put(vl[i].ce, 0);
    sleep_ms(5);

    // With both XSHUT low nothing should answer at 0x29. If something does, an XSHUT wire
    // is loose (the module's pull-up keeps it on) and the two will fight over one address.
    uint8_t id;
    if (verbose && rd8(VL_DEFAULT_ADDR, REG_MODEL_ID, &id))
        printf("[tof] WARNING: a VL6180 answers at 0x29 while both XSHUT are low -> check GP%u, GP%u\n",
               VL_FRONT_CE, VL_REAR_CE);

    // Rear first (moved to 0x30), then front (stays at 0x29)
    bring_up(VL_REAR, verbose);
    bring_up(VL_FRONT, verbose);
}

static void poll_one(vl_t *v, uint32_t now) {
    if (!v->present) return;

    if (!v->measuring) {                                       // start a single-shot range
        if (wr8(v->addr, REG_SYSRANGE_START, 0x01)) {
            v->measuring = true;
            v->meas_start_ms = now;
            v->err_run = 0;
        } else {
            v->n_i2c_err++;
            v->err_run++;
        }
        return;
    }

    uint8_t st = 0;
    if (!rd8(v->addr, REG_RESULT_INT_STATUS, &st)) {
        v->n_i2c_err++;
        v->err_run++;
        v->measuring = false;
        return;
    }
    v->err_run = 0;
    if ((st & 0x07) != 0x04) {                                 // not finished yet
        if (now - v->meas_start_ms > VL_MEAS_TIMEOUT_MS) {
            v->measuring = false;
            v->n_timeout++;
            if (!wr8(v->addr, REG_INTERRUPT_CLEAR, 0x07)) v->n_i2c_err++;
        }
        return;
    }

    uint8_t err = 0, mm = 0;
    bool status_ok = rd8(v->addr, REG_RESULT_RANGE_STATUS, &err);
    bool range_ok = rd8(v->addr, REG_RESULT_RANGE_VAL, &mm);
    bool clear_ok = wr8(v->addr, REG_INTERRUPT_CLEAR, 0x07);
    if (!status_ok) v->n_i2c_err++;
    if (!range_ok) v->n_i2c_err++;
    if (!clear_ok) v->n_i2c_err++;
    v->measuring = false;
    if (!status_ok || !range_ok || !clear_ok) {
        v->have = false;
        return;
    }
    v->n_meas++;
    v->last_err = err >> 4;
    v->last_raw = mm;

    if ((err >> 4) == 0) {
        v->last_mm = mm;
        v->last_ms = now;
        v->have = true;
        v->n_valid++;
    } else {
        v->have = false;
    }
}

void vl6180_poll(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    for (int i = 0; i < VL_COUNT; i++) poll_one(&vl[i], now);

    // [recover] Restart both if one keeps failing (at most once a second) or is missing (every
    // 5 s, so a sensor that is really unplugged does not keep resetting the other). Blocks ~15 ms.
    uint32_t gap = 0;
    for (int i = 0; i < VL_COUNT; i++) {
        if (vl[i].present && vl[i].err_run >= VL_RESTART_AFTER) gap = VL_RESTART_GAP_MS;
        else if (!vl[i].present && !gap) gap = 5 * VL_RESTART_GAP_MS;
    }
    if (gap && now - vl_last_restart_ms >= gap) {
        vl_last_restart_ms = now;
        vl_restarts++;
        vl_start(false);
        printf("[tof] restart #%lu: front %s, rear %s\n", (unsigned long)vl_restarts,
               vl[VL_FRONT].present ? "ok" : "missing", vl[VL_REAR].present ? "ok" : "missing");
    }
}

uint32_t vl6180_restarts(void) {                // [recover]
    return vl_restarts;
}

bool vl6180_get_mm(int idx, uint16_t *mm) {
    if (idx < 0 || idx >= VL_COUNT) return false;
    vl_t *v = &vl[idx];
    if (!v->present || !v->have) return false;
    if (to_ms_since_boot(get_absolute_time()) - v->last_ms > VL_STALE_MS) return false;
    *mm = v->last_mm;
    return true;
}

uint32_t vl6180_stamp(int idx) {                // [fix] number of valid results so far
    return (idx >= 0 && idx < VL_COUNT) ? vl[idx].n_valid : 0;
}

bool vl6180_present(int idx) {
    return idx >= 0 && idx < VL_COUNT && vl[idx].present;
}

void vl6180_debug(int idx, uint32_t *meas, uint32_t *valid, uint32_t *timeouts, uint8_t *err, uint8_t *raw, uint32_t *i2c_err) {
    vl_t *v = &vl[idx];
    *meas = v->n_meas; *valid = v->n_valid; *timeouts = v->n_timeout; *err = v->last_err; *raw = v->last_raw;
    *i2c_err = v->n_i2c_err;
}

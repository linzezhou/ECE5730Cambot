/**
 * Camera IMU: all state in static variables of this file, the application uses imu.h only.
 */
#include "imu.h"
#include "imu_cal.h"

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "mpu6050.h"
#include "imu_filter.h"   // internal, the application does not need it

#define GYRO_CAL_SAMPLES    300     // boot gyro calibration: 300 x 5 ms = 1.5 s
#define GYRO_STILL_STD_DPS  0.5f    // gyro std below this = still
#define RECOVER_AFTER       20      // automatic recovery after this many failed reads in a row
#define MAX_DT              0.1f    // dt limit for the first sample after a recovery (s)

#if IMU_VERBOSE
#define LOG(...) printf(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#endif

static imu_cal_t    cal;                 // flash parameters (accelerometer calibration + saved gyro bias)
static float        gyro_bias[3];        // gyro bias in use (normally measured at boot)
static imu_status_t status;
static int          consec_errors;
static imu_filter_t filter;
static bool         filter_ready;
static uint64_t     last_us;             // time of the last valid sample, for dt

static void sync_driver_status(void) {
    const mpu6050_diag_t *diag = mpu6050_diagnostics();
    status.sensor_ok = diag->who_am_i == 0x68;
    status.configured = diag->configured;
    status.i2c_addr = diag->address;
    status.who_am_i = diag->who_am_i;
    status.last_i2c_register = diag->last_register;
    status.last_i2c_error = diag->last_error;
    status.bus_hz = diag->bus_hz;
}

// (Re)start the filter from one valid reading: all estimates start from the current real attitude
static bool filter_start(void) {
    float a[3], g[3];
    for (int i = 0; i < 50; i++) {
        if (imu_read_cal(a, g)) {
            imu_filter_init(&filter, IMU_FILTER_TAU, a);
            filter_ready = true;
            last_us = time_us_64();
            return true;
        }
        sleep_ms(5);
    }
    return false;
}

// ============================================================
//  Public interface (imu.h)
// ============================================================

bool imu_init(void) {
    status = (imu_status_t){0};
    consec_errors = 0;
    filter = (imu_filter_t){0};
    filter_ready = false;
    // ---- sensor ----
    mpu6050_bus_init();
    bool configured = mpu6050_reset();
    sync_driver_status();
    LOG("[imu] I2C%u SDA=GP%u SCL=GP%u baud=%lu Hz | addr=0x%02X WHO_AM_I=0x%02X config=%s\n",
        i2c_get_index(IMU_I2C), IMU_SDA_PIN, IMU_SCL_PIN, (unsigned long)status.bus_hz,
        status.i2c_addr, status.who_am_i, configured ? "ok" : "failed");

    // ---- flash calibration ----
    imu_cal_load_t lr = imu_cal_load(&cal);
    status.accel_cal = (cal.flags & IMU_CAL_HAS_ACCEL) != 0;
    LOG("[imu] calibration in flash: %s\n", imu_cal_load_str(lr));
    if (!status.accel_cal)
        LOG("[imu] WARNING: accel not calibrated, flash MPU6050_CAL and run 6-position calibration\n");
    LOG("[imu] accel bias=(%+.4f, %+.4f, %+.4f) g  scale=(%.4f, %.4f, %.4f)\n",
        cal.accel_bias[0], cal.accel_bias[1], cal.accel_bias[2],
        cal.accel_scale[0], cal.accel_scale[1], cal.accel_scale[2]);

    // If startup fails, runtime recovery still uses a saved bias when available.
    for (int k = 0; k < 3; k++)
        gyro_bias[k] = (cal.flags & IMU_CAL_HAS_GYRO) ? cal.gyro_bias[k] : 0.0f;

    // Always load calibration first: runtime recovery also needs valid scales.
    if (!configured) {
        LOG("[imu] init failed: reg=0x%02X error=%d; check GP%u/GP%u and camera AD0 low (0x%02X)\n",
            status.last_i2c_register, status.last_i2c_error, IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_ADDR);
        return false;
    }

    // ---- boot gyro bias (temperature drift differs at every boot, so measure every time) ----
    float a_avg[3], g_avg[3], g_std[3];
    int n = imu_average_raw(GYRO_CAL_SAMPLES, 5, a_avg, g_avg, NULL, g_std);
    float std_max = fmaxf(g_std[0], fmaxf(g_std[1], g_std[2]));
    bool still = (n >= GYRO_CAL_SAMPLES / 2) && (std_max < GYRO_STILL_STD_DPS);

    if (still) {
        imu_set_gyro_bias(g_avg);
        LOG("[imu] gyro bias (measured) = (%+.3f, %+.3f, %+.3f) dps\n", g_avg[0], g_avg[1], g_avg[2]);
    } else if (cal.flags & IMU_CAL_HAS_GYRO) {
        imu_set_gyro_bias(cal.gyro_bias);
        LOG("[imu] board moving (std %.2f dps) -> gyro bias from flash (%+.3f, %+.3f, %+.3f) dps\n",
            std_max, cal.gyro_bias[0], cal.gyro_bias[1], cal.gyro_bias[2]);
    } else {
        imu_set_gyro_bias(g_avg);
        LOG("[imu] WARNING: board moving and no gyro bias in flash, using noisy estimate\n");
    }

    bool filter_ok = filter_start();
    sync_driver_status();
    return status.sensor_ok && status.configured && filter_ok;
}

bool imu_read(imu_angles_t *out) {
    float a[3], g[3];
    bool ok = imu_read_cal(a, g);
    if (ok) {
        // dt = real time between two valid samples, limited for the first sample after a recovery
        uint64_t now_us = time_us_64();
        if (!filter_ready) {
            imu_filter_init(&filter, IMU_FILTER_TAU, a);
            filter_ready = true;
        } else {
            float dt = fminf((now_us - last_us) * 1e-6f, MAX_DT);
            imu_filter_update(&filter, a, g, dt);
        }
        last_us = now_us;

        for (int k = 0; k < 3; k++) { status.accel_g[k] = a[k]; status.gyro_dps[k] = g[k]; }
        status.roll_acc   = filter.roll_acc;
        status.pitch_acc  = filter.pitch_acc;
        status.roll_gyro  = filter.roll_gyro;
        status.pitch_gyro = filter.pitch_gyro;
        status.yaw_gyro   = filter.yaw_gyro;
    }
    if (out) {
        out->roll  = filter.roll;
        out->pitch = filter.pitch;
        out->yaw   = filter.yaw;
    }
    return ok;
}

void imu_reset(void) {
    mpu6050_bus_init();
    mpu6050_reset();
    sync_driver_status();
}

const imu_status_t *imu_status(void) {
    return &status;
}

// ============================================================
//  Calibration interface (imu_cal.h)
// ============================================================

bool imu_read_cal(float a[3], float g[3]) {
    bool ok = imu_read_raw(a, g);
    if (ok) {
        imu_apply(a, g);
        consec_errors = 0;
        return true;
    }
    status.i2c_errors++;
    // an MPU6050 that lost power wakes up asleep: it must be woken up again to output data
    if (++consec_errors >= RECOVER_AFTER) {
        consec_errors = 0;
        status.recoveries++;
        imu_reset();
    }
    return false;
}

imu_cal_t *imu_cal_current(void) {
    return &cal;
}

const float *imu_gyro_bias(void) {
    return gyro_bias;
}

void imu_set_gyro_bias(const float b[3]) {
    for (int k = 0; k < 3; k++) gyro_bias[k] = b[k];
}

bool imu_read_raw(float a[3], float g[3]) {
    fix15 acc[3] = {0}, gyr[3] = {0};
    bool ok = mpu6050_read_raw(acc, gyr);
    sync_driver_status();
    for (int i = 0; i < 3; i++) {
        a[i] = fix2float15(acc[i]);
        g[i] = fix2float15(gyr[i]);
    }
    return ok;
}

void imu_apply(float a[3], float g[3]) {
    for (int i = 0; i < 3; i++) {
        a[i] = (a[i] - cal.accel_bias[i]) / cal.accel_scale[i];
        g[i] -= gyro_bias[i];
    }
}

int imu_average_raw(int n, int period_ms,
                    float a_avg[3], float g_avg[3],
                    float a_std[3], float g_std[3]) {
    // sums of squares in double: no precision loss over long averages
    double as[3] = {0}, gs[3] = {0}, as2[3] = {0}, gs2[3] = {0};
    float a[3], g[3];
    int ok = 0;
    for (int i = 0; i < n; i++) {
        if (imu_read_raw(a, g)) {          // only successful reads count
            for (int k = 0; k < 3; k++) {
                as[k] += a[k];  as2[k] += (double)a[k] * a[k];
                gs[k] += g[k];  gs2[k] += (double)g[k] * g[k];
            }
            ok++;
        }
        sleep_ms(period_ms);
    }
    for (int k = 0; k < 3; k++) {
        double am = ok ? as[k] / ok : 0.0, gm = ok ? gs[k] / ok : 0.0;
        a_avg[k] = (float)am;
        g_avg[k] = (float)gm;
        if (a_std) a_std[k] = ok > 1 ? (float)sqrt(fmax(as2[k] / ok - am * am, 0.0)) : 0.0f;
        if (g_std) g_std[k] = ok > 1 ? (float)sqrt(fmax(gs2[k] / ok - gm * gm, 0.0)) : 0.0f;
    }
    return ok;
}

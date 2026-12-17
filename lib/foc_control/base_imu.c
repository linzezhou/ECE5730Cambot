/**
 * Base IMU: second MPU6050 on I2C0, all state in static variables of this file.
 * I2C goes through the shared bus lock (i2c_bus.c), any task may call it.
 */
#include "base_imu.h"

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "mpu6050.h"
#include "imu_filter.h"

_Static_assert(BASE_IMU_I2C_BAUD <= 400000u, "MPU6050 supports at most 400 kHz I2C");

#define GYRO_CAL_SAMPLES    300     // boot gyro calibration: 300 x 5 ms = 1.5 s
#define GYRO_STILL_STD_DPS  0.5f    // gyro std below this = still
#define RECOVER_AFTER       20      // automatic recovery after this many failed reads in a row
#define MAX_DT              0.1f    // dt limit for the first sample after a recovery (s)

#if IMU_VERBOSE
#define LOG(...) printf(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#endif

static mpu6050_t dev = MPU6050_DEVICE(BASE_IMU_I2C, BASE_IMU_SDA_PIN, BASE_IMU_SCL_PIN,
                                      BASE_IMU_I2C_BAUD, BASE_IMU_I2C_ADDR);
static base_imu_status_t status;
static imu_filter_t filter;
static bool         filter_ready;
static uint64_t     last_us;
static int          consec_errors;

static void sync_driver_status(void) {
    status.sensor_ok = dev.diag.who_am_i == 0x68;
    status.configured = dev.diag.configured;
    status.i2c_addr = dev.diag.address;
    status.who_am_i = dev.diag.who_am_i;
    status.last_i2c_register = dev.diag.last_register;
    status.last_i2c_error = dev.diag.last_error;
    status.bus_hz = dev.diag.bus_hz;
}

static bool read_raw(float a[3], float g[3]) {
    fix15 acc[3] = {0}, gyr[3] = {0};
    bool ok = mpu6050_dev_read_raw(&dev, acc, gyr);
    sync_driver_status();
    for (int i = 0; i < 3; i++) {
        a[i] = fix2float15(acc[i]);
        g[i] = fix2float15(gyr[i]);
    }
    return ok;
}

// One read minus the gyro bias; recovers after repeated failures (an MPU6050 that lost power wakes up asleep)
static bool read_cal(float a[3], float g[3]) {
    if (read_raw(a, g)) {
        for (int k = 0; k < 3; k++) g[k] -= status.gyro_bias[k];
        consec_errors = 0;
        return true;
    }
    status.i2c_errors++;
    if (++consec_errors >= RECOVER_AFTER) {
        consec_errors = 0;
        status.recoveries++;
        base_imu_reset();
    }
    return false;
}

bool base_imu_init(void) {
    status = (base_imu_status_t){0};
    filter = (imu_filter_t){0};
    filter_ready = false;
    consec_errors = 0;
#if !BASE_IMU_ENABLE
    LOG("[base imu] disabled (BASE_IMU_ENABLE 0)\n");
    return false;
#endif

    mpu6050_dev_bus_init(&dev);
    bool configured = mpu6050_dev_reset(&dev);
    sync_driver_status();
    LOG("[base imu] I2C%u SDA=GP%u SCL=GP%u baud=%lu Hz | addr=0x%02X WHO_AM_I=0x%02X config=%s\n",
        i2c_get_index(BASE_IMU_I2C), BASE_IMU_SDA_PIN, BASE_IMU_SCL_PIN, (unsigned long)status.bus_hz,
        status.i2c_addr, status.who_am_i, configured ? "ok" : "failed");
    if (!configured) {
        LOG("[base imu] init failed: reg=0x%02X error=%d; check GP%u/GP%u and base AD0 high (0x%02X)\n",
            status.last_i2c_register, status.last_i2c_error, BASE_IMU_SDA_PIN, BASE_IMU_SCL_PIN, BASE_IMU_I2C_ADDR);
        return false;
    }

    // ---- boot gyro bias ----
    double gs[3] = {0}, gs2[3] = {0}, as[3] = {0};
    float a[3], g[3];
    int n = 0;
    for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
        if (read_raw(a, g)) {
            for (int k = 0; k < 3; k++) {
                gs[k] += g[k]; gs2[k] += (double)g[k] * g[k]; as[k] += a[k];
            }
            n++;
        }
        sleep_ms(5);
    }
    float std_max = 0.0f;
    for (int k = 0; k < 3; k++) {
        double m = n ? gs[k] / n : 0.0;
        status.gyro_bias[k] = (float)m;
        float sd = n > 1 ? (float)sqrt(fmax(gs2[k] / n - m * m, 0.0)) : 0.0f;
        std_max = fmaxf(std_max, sd);
    }
    if (n < GYRO_CAL_SAMPLES / 2)
        LOG("[base imu] WARNING: only %d/%d samples during gyro calibration\n", n, GYRO_CAL_SAMPLES);
    else if (std_max >= GYRO_STILL_STD_DPS)
        LOG("[base imu] WARNING: base moving (std %.2f dps), gyro bias is noisy\n", std_max);
    LOG("[base imu] gyro bias = (%+.3f, %+.3f, %+.3f) dps\n",
        status.gyro_bias[0], status.gyro_bias[1], status.gyro_bias[2]);

    // ---- filter starts from the current attitude ----
    if (n > 0) {
        for (int k = 0; k < 3; k++) a[k] = (float)(as[k] / n);
        imu_filter_init(&filter, IMU_FILTER_TAU, a);
        filter_ready = true;
        last_us = time_us_64();
    }
    return status.sensor_ok && status.configured && filter_ready;
}

bool base_imu_read(imu_angles_t *out) {
#if !BASE_IMU_ENABLE
    (void)out;
    return false;
#endif
    float a[3], g[3];
    bool ok = read_cal(a, g);
    if (ok) {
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
    }
    if (out) {
        out->roll  = filter.roll;
        out->pitch = filter.pitch;
        out->yaw   = filter.yaw;
    }
    return ok;
}

void base_imu_reset(void) {
    mpu6050_dev_bus_init(&dev);
    mpu6050_dev_reset(&dev);
    sync_driver_status();
}

const base_imu_status_t *base_imu_status(void) {
    return &status;
}

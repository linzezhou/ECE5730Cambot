/**
 * IMU 组件实现：状态全部保存在本文件的 static 变量中，主程序只通过 imu.h 访问。
 */
#include "imu.h"
#include "imu_cal.h"

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "mpu6050.h"
#include "imu_filter.h"   // 组件内部使用，主程序不需要

#define GYRO_CAL_SAMPLES    300     // 开机陀螺标定：300 次 × 5 ms ≈ 1.5 s
#define GYRO_STILL_STD_DPS  0.5f    // 陀螺标准差低于此值才认为静止
#define RECOVER_AFTER       20      // 连续读失败多少次后自动恢复
#define MAX_DT              0.1f    // 掉线恢复后的第一帧，dt 不超过此值 (s)

#if IMU_VERBOSE
#define LOG(...) printf(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#endif

static imu_cal_t    cal;                 // Flash 中的参数（加速度计标定 + 保存的陀螺零偏）
static float        gyro_bias[3];        // 当前生效的陀螺零偏（通常是开机实测值）
static imu_status_t status;
static int          consec_errors;
static imu_filter_t filter;
static bool         filter_ready;
static uint64_t     last_us;             // 上一个有效样本的时间，用于算 dt

// 用一组有效读数（重新）初始化滤波器：三组估计都从当前真实姿态开始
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
//  对外接口（imu.h）
// ============================================================

bool imu_init(void) {
    filter = (imu_filter_t){0};
    filter_ready = false;
    // ---- 传感器 ----
    mpu6050_bus_init();
    uint8_t id = 0;
    status.sensor_ok = mpu6050_who_am_i(&id) && id == 0x68;
    mpu6050_reset();
    if (!status.sensor_ok)
        LOG("[imu] WARNING: MPU6050 not responding (WHO_AM_I=0x%02X), check wiring/solder\n", id);

    // ---- Flash 标定参数 ----
    imu_cal_load_t lr = imu_cal_load(&cal);
    status.accel_cal = (cal.flags & IMU_CAL_HAS_ACCEL) != 0;
    LOG("[imu] calibration in flash: %s\n", imu_cal_load_str(lr));
    if (!status.accel_cal)
        LOG("[imu] WARNING: accel not calibrated, flash MPU6050_CAL and run 6-position calibration\n");
    LOG("[imu] accel bias=(%+.4f, %+.4f, %+.4f) g  scale=(%.4f, %.4f, %.4f)\n",
        cal.accel_bias[0], cal.accel_bias[1], cal.accel_bias[2],
        cal.accel_scale[0], cal.accel_scale[1], cal.accel_scale[2]);

    // ---- 开机陀螺零偏（温漂使每次开机都不同，所以每次都测）----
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
    status.i2c_errors = status.recoveries = 0;
    consec_errors = 0;
    return status.sensor_ok && filter_ok;
}

bool imu_read(imu_angles_t *out) {
    float a[3], g[3];
    bool ok = imu_read_cal(a, g);
    if (ok) {
        // dt 按两个有效样本之间的实际时间算；掉线恢复后的第一帧限幅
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
}

const imu_status_t *imu_status(void) {
    return &status;
}

// ============================================================
//  标定专用接口（imu_cal.h）
// ============================================================

bool imu_read_cal(float a[3], float g[3]) {
    bool ok = imu_read_raw(a, g);
    imu_apply(a, g);
    if (ok) {
        consec_errors = 0;
        return true;
    }
    status.i2c_errors++;
    // MPU6050 掉电复位后会回到睡眠模式，必须重新唤醒才会输出数据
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
    fix15 acc[3], gyr[3];
    bool ok = mpu6050_read_raw(acc, gyr);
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
    // 用 double 累加平方和，长时间平均也不丢精度
    double as[3] = {0}, gs[3] = {0}, as2[3] = {0}, gs2[3] = {0};
    float a[3], g[3];
    int ok = 0;
    for (int i = 0; i < n; i++) {
        if (imu_read_raw(a, g)) {          // 只统计成功读到的样本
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

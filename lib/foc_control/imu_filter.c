#include "imu_filter.h"
#include "imu.h"            // IMU_FILTER_MAHONY / IMU_MAHONY_* settings
#include <math.h>

static const float RAD2DEG = 180.0f / 3.14159265f;
static const float DEG2RAD = 3.14159265f / 180.0f;

// convert angle to [-180, 180]
float wrap180(float a) {
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void accel_angles(imu_filter_t *f, const float a[3]) {
    f->roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
    // single-axis pitch gimbal, ay ~= 0: atan2(ax, az) gives the full [-180, 180] (same as the old +-90 formula for az > 0)
    f->pitch_acc = atan2f(a[0], a[2]) * RAD2DEG;
}

#if IMU_FILTER_MAHONY
// ============================================================
//  Mahony: quaternion complementary filter
//  same sign convention as before: roll = atan2(ay, az), pitch = asin(ax) (= minus the standard pitch),
//  gyro g[] used as is (before: roll += gx, pitch -= gy, same convention)
// ============================================================

// Gravity direction in the body frame for the current attitude q (= what the accelerometer reads at rest, unit vector)
static void mahony_gravity(const imu_filter_t *f, float *vx, float *vy, float *vz) {
    *vx = 2.0f * (f->q1 * f->q3 - f->q0 * f->q2);
    *vy = 2.0f * (f->q0 * f->q1 + f->q2 * f->q3);
    *vz = f->q0 * f->q0 - f->q1 * f->q1 - f->q2 * f->q2 + f->q3 * f->q3;
}

// quaternion -> roll / pitch (deg), pitch range +-90
static void mahony_euler(imu_filter_t *f) {
    float vx, vy, vz;
    mahony_gravity(f, &vx, &vy, &vz);
    if (vx > 1.0f) vx = 1.0f;
    if (vx < -1.0f) vx = -1.0f;
    f->roll  = atan2f(vy, vz) * RAD2DEG;
    f->pitch = asinf(vx) * RAD2DEG;
}

// initial attitude from one acceleration reading (yaw = 0), bias estimate cleared
static void mahony_init(imu_filter_t *f, const float a[3]) {
    float roll  = atan2f(a[1], a[2]);
    float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));   // standard pitch
    float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
    float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
    f->q0 = cr * cp;
    f->q1 = sr * cp;
    f->q2 = cr * sp;
    f->q3 = -sr * sp;
    f->bx = f->by = f->bz = 0.0f;
    // |a| at rest is "1 g": with an inaccurate accelerometer scale / bias |a| may be 1.1 g or more,
    // a gate centered on 1.0 would then block the accelerometer correction and the attitude drifts on the gyro alone
    f->g_ref = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (f->g_ref < 0.5f) f->g_ref = 1.0f;
    mahony_euler(f);
}

static void mahony_update(imu_filter_t *f, const float a[3], const float g[3], float dt) {
    float gx = g[0] * DEG2RAD, gy = g[1] * DEG2RAD, gz = g[2] * DEG2RAD;
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

    // 1. accelerometer correction only when |a| ~= |a| at rest (acceleration, bumps: gyro only)
    if (fabsf(n - f->g_ref) < IMU_MAHONY_GATE * f->g_ref) {
        float ax = a[0] / n, ay = a[1] / n, az = a[2] / n;
        float vx, vy, vz;
        mahony_gravity(f, &vx, &vy, &vz);
        // error = measured x estimated gravity direction: direction = axis to turn about, size ~ sin(angle)
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        // I: a lasting error is the gyro bias
        f->bx += IMU_MAHONY_KI * ex * dt;
        f->by += IMU_MAHONY_KI * ey * dt;
        f->bz += IMU_MAHONY_KI * ez * dt;
        // P + I added to the gyro: turn a bit more, pulling the attitude toward the accelerometer
        gx += IMU_MAHONY_KP * ex + f->bx;
        gy += IMU_MAHONY_KP * ey + f->by;
        gz += IMU_MAHONY_KP * ez + f->bz;
    }
    else {
        // in hard motion: no integral update, but keep using the learned bias
        gx += f->bx;  gy += f->by;  gz += f->bz;
    }

    // 2. gyro integration: q_dot = 0.5 * q (x) (0, gx, gy, gz)
    float h = 0.5f * dt;
    float q0 = f->q0, q1 = f->q1, q2 = f->q2, q3 = f->q3;
    f->q0 += (-q1 * gx - q2 * gy - q3 * gz) * h;
    f->q1 += ( q0 * gx + q2 * gz - q3 * gy) * h;
    f->q2 += ( q0 * gy - q1 * gz + q3 * gx) * h;
    f->q3 += ( q0 * gz + q1 * gy - q2 * gx) * h;

    // 3. normalize (the quaternion must stay unit length)
    n = sqrtf(f->q0 * f->q0 + f->q1 * f->q1 + f->q2 * f->q2 + f->q3 * f->q3);
    f->q0 /= n;  f->q1 /= n;  f->q2 /= n;  f->q3 /= n;

    mahony_euler(f);
}
#endif

void imu_filter_init(imu_filter_t *f, float tau, const float a[3]) {
    f->tau = tau;
    accel_angles(f, a);
    f->roll  = f->roll_gyro  = f->roll_acc;
    f->pitch = f->pitch_gyro = f->pitch_acc;
    f->yaw   = f->yaw_gyro   = 0.0f;
#if IMU_FILTER_MAHONY
    mahony_init(f, a);
#endif
}

void imu_filter_update(imu_filter_t *f, const float a[3], const float g[3], float dt) {
    // Step 1: accelerometer angles (kept for both filters, for comparison)
    accel_angles(f, a);

    // Step 2a: gyro-only integral (separate, to watch the drift)
    f->roll_gyro  += g[0] * dt;
    f->pitch_gyro -= g[1] * dt;
    f->yaw_gyro   += g[2] * dt;

#if IMU_FILTER_MAHONY
    mahony_update(f, a, g, dt);
#else
    // Step 2b + 3: integrate the gyro from the last filtered value, then blend with the accelerometer
    // tau does not depend on the sample rate (tau 1.0 s ~ alpha 0.99 at 100 Hz)
    float alpha = f->tau / (f->tau + dt);
    float k = 1.0f - alpha;
    f->roll += g[0] * dt;
    f->roll += k * wrap180(f->roll_acc - f->roll);   // shortest angle difference, no jump across +-180
    f->roll  = wrap180(f->roll);
    f->pitch -= g[1] * dt;
    f->pitch += k * wrap180(f->pitch_acc - f->pitch);  // same as roll, no jump across +-180
    f->pitch  = wrap180(f->pitch);
#endif
    f->yaw  += g[2] * dt;  // no gravity reference, yaw is only integrated (both filters, 0 at boot, not wrapped)
}

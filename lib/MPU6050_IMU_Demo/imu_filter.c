#include "imu_filter.h"
#include <math.h>

static const float RAD2DEG = 180.0f / 3.14159265f;

// convert angle to [-180, 180]
float wrap180(float a) {
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void accel_angles(imu_filter_t *f, const float a[3]) {
    f->roll_acc  = atan2f(a[1], a[2]) * RAD2DEG;
    f->pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD2DEG;
}

void imu_filter_init(imu_filter_t *f, float tau, const float a[3]) {
    f->tau = tau;
    accel_angles(f, a);
    f->roll  = f->roll_gyro  = f->roll_acc;
    f->pitch = f->pitch_gyro = f->pitch_acc;
    f->yaw   = f->yaw_gyro   = 0.0f;
}

void imu_filter_update(imu_filter_t *f, const float a[3], const float g[3], float dt) {
    // Step 1: 加速度计角度
    accel_angles(f, a);

    // Step 2a: 纯陀螺积分（独立累积，用于观察漂移）
    f->roll_gyro  += g[0] * dt;
    f->pitch_gyro += g[1] * dt;
    f->yaw_gyro   += g[2] * dt;

    // Step 2b + 3: 以上一时刻滤波结果为基准积分陀螺，再与加速度计融合
    float alpha = f->tau / (f->tau + dt);
    float k = 1.0f - alpha;
    f->roll += g[0] * dt;
    f->roll += k * wrap180(f->roll_acc - f->roll);   // 走最短角度差，跨 ±180 不跳变
    f->roll  = wrap180(f->roll);
    f->pitch = alpha * (f->pitch + g[1] * dt) + k * f->pitch_acc;
    f->yaw  += g[2] * dt;  // 无重力参考，yaw 只能积分
}

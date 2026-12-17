/**
 * 互补滤波：roll / pitch 由陀螺积分 + 加速度计修正，yaw 只能陀螺积分。
 * 同时独立保留纯加速度计角度和纯陀螺积分角度，便于对比。
 */
#pragma once

typedef struct {
    float tau;                                  // 时间常数 (s)
    float roll_acc, pitch_acc;                  // 加速度计角度 (deg)
    float roll_gyro, pitch_gyro, yaw_gyro;      // 纯陀螺积分 (deg)
    float roll, pitch, yaw;                     // 互补滤波结果 (deg)
} imu_filter_t;

float wrap180(float a);

// 用一组（已校正的）加速度初始化：三组估计都从当前真实姿态开始
void imu_filter_init(imu_filter_t *f, float tau, const float a[3]);

// a: g，g: deg/s，dt: s
void imu_filter_update(imu_filter_t *f, const float a[3], const float g[3], float dt);

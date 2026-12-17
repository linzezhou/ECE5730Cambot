/**
 * Attitude filter: roll / pitch = gyro integral + accelerometer correction, yaw = gyro integral only.
 *   IMU_FILTER_MAHONY 1 : quaternion Mahony (3 axes integrated together, cross-product error PI correction, online gyro bias)
 *   IMU_FILTER_MAHONY 0 : the per-axis complementary filter
 * The accelerometer-only and gyro-only angles are kept separately for comparison.
 */
#pragma once

typedef struct {
    float tau;                                  // time constant (s)
    float roll_acc, pitch_acc;                  // accelerometer angles (deg)
    float roll_gyro, pitch_gyro, yaw_gyro;      // gyro-only integral (deg)
    float roll, pitch, yaw;                     // filtered (deg)
    float q0, q1, q2, q3;                       // Mahony: attitude quaternion
    float bx, by, bz;                           // Mahony: integral = gyro bias estimate (rad/s)
    float g_ref;                                // Mahony: |a| measured at rest at boot (g), the gate is centered on it
} imu_filter_t;

float wrap180(float a);

// init from one (calibrated) acceleration: all estimates start from the current real attitude
void imu_filter_init(imu_filter_t *f, float tau, const float a[3]);

// a: g, g: deg/s, dt: s
void imu_filter_update(imu_filter_t *f, const float a[3], const float g[3], float dt);

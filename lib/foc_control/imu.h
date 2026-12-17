/**
 * Camera IMU (MPU6050 + attitude filter): the only header the application needs
 *
 *   imu_init()  sensor reset + flash calibration + boot gyro bias calibration (the bus is set up by i2c_bus_init())
 *   imu_read()  one sensor read + filter update, outputs the attitude; call at a fixed rate (100 Hz)
 *   imu_reset() manual recovery + wake-up again (rarely needed, imu_read does it by itself)
 *
 * Accelerometer calibration is written to flash by the calibration firmware MPU6050_CAL (imu_cal_tool.c).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

// ---- pins and the 400 kHz bus of this project ----
#include "sensor_i2c.h"

// ---- filter settings ----
#define IMU_FILTER_TAU 1.0f     // complementary filter time constant (s): larger trusts the gyro more, smaller the accelerometer (1.0: no accel spikes in fast motion, ~alpha 0.99 at 100 Hz)
#define IMU_VERBOSE    1         // 1 = imu_init() prints a boot report

// Attitude filter (A/B): 1 = quaternion Mahony, 0 = the per-axis complementary filter
#define IMU_FILTER_MAHONY  0
#define IMU_MAHONY_KP      (1.0f / IMU_FILTER_TAU)   // accelerometer correction strength (1/s), ~1/tau
#define IMU_MAHONY_KI      0.02f     // speed of the online gyro bias estimate; too large = slow wobble, 0 = off
#define IMU_MAHONY_GATE    0.1f      // |a| further than this from 1 g (acceleration, bumps): gyro only (g)

// Attitude (deg). roll / pitch are gravity corrected, no drift; yaw is gyro only and drifts slowly
typedef struct {
    float roll;     // about X, [-180, 180]
    float pitch;    // about Y, [-180, 180]
    float yaw;      // about Z, 0 at boot, not wrapped
} imu_angles_t;

// Init, blocks ~1.5 s (keep still). True when the sensor answers and the filter got its first valid sample.
bool imu_init(void);

// Read the sensor + update the filter, outputs the latest attitude.
// False on a failed read, out keeps the last valid attitude (0 before the first sample).
// May be called after a failed init: the filter starts at the first good read. dt is timed inside.
bool imu_read(imu_angles_t *out);

// Manual recovery + wake-up again
void imu_reset(void);

// ---- optional: status and debug data (read only) ----
typedef struct {
    bool     sensor_ok;              // last WHO_AM_I was correct
    bool     configured;             // wake-up and config registers read back ok
    uint8_t  i2c_addr, who_am_i;      // address in use / WHO_AM_I
    uint8_t  last_i2c_register;       // register of the last failure
    int      last_i2c_error;          // 0 = ok; negative codes in mpu6050.h
    uint32_t bus_hz;                 // actual bus rate
    bool     accel_cal;              // accelerometer calibration found in flash
    uint32_t i2c_errors;             // failed reads (total)
    uint32_t recoveries;             // automatic recoveries (total)
    // last valid reading (calibrated) and the intermediate estimates, for comparison / debugging
    float    accel_g[3];             // g
    float    gyro_dps[3];            // deg/s
    float    roll_acc, pitch_acc;    // angles from the accelerometer only
    float    roll_gyro, pitch_gyro, yaw_gyro;   // angles from the gyro integral only
} imu_status_t;

const imu_status_t *imu_status(void);

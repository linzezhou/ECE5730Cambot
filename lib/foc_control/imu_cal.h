/**
 * Camera IMU calibration interface (for the calibration firmware imu_cal_tool.c only, not for the application)
 *
 * Correction model:
 *   a_cal = (a_raw - accel_bias) / accel_scale      (per axis, g)
 *   g_cal =  g_raw - gyro_bias (value in use)       (per axis, deg/s)
 *
 * Stored in the last 4 KB flash sector with magic / version / size / CRC32,
 * flashing another uf2 does not overwrite that sector.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "imu.h"

#define IMU_CAL_MAGIC    0x434D4955u   // "IUMC"
#define IMU_CAL_VERSION  1u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t size;              // sizeof(imu_cal_t), invalid when the struct changes
    uint32_t save_count;        // number of saves
    float    accel_bias[3];     // g
    float    accel_scale[3];    // no unit, ideal 1.0
    float    gyro_bias[3];      // deg/s, from the calibration tool; fallback when the board moves at boot
    float    temp_c;            // chip temperature when the gyro bias was saved (deg C)
    uint32_t flags;             // IMU_CAL_HAS_*
    uint32_t crc;               // CRC32 of all fields above, must stay last
} imu_cal_t;

#define IMU_CAL_HAS_ACCEL  (1u << 0)
#define IMU_CAL_HAS_GYRO   (1u << 1)

typedef enum {
    IMU_CAL_LOAD_OK = 0,
    IMU_CAL_LOAD_EMPTY,         // sector empty / wrong magic (never saved)
    IMU_CAL_LOAD_BAD_VERSION,   // version or size differs (struct changed in the firmware)
    IMU_CAL_LOAD_BAD_CRC,       // data corrupted
    IMU_CAL_LOAD_BAD_RANGE,     // CRC ok but values out of range
} imu_cal_load_t;

// ---- flash storage (imu_cal.c) ----
void           imu_cal_defaults(imu_cal_t *c);      // no correction
imu_cal_load_t imu_cal_load(imu_cal_t *c);          // on failure c gets the defaults
bool           imu_cal_save(imu_cal_t *c);          // write and verify by reading back
bool           imu_cal_erase(void);
const char    *imu_cal_load_str(imu_cal_load_t r);
void           imu_cal_print(const imu_cal_t *c);

// ---- internal state of the component (imu.c) ----
imu_cal_t   *imu_cal_current(void);                 // parameters in use (writable, effective at once)
const float *imu_gyro_bias(void);                   // gyro bias in use
void         imu_set_gyro_bias(const float b[3]);

// ---- raw / calibrated data (imu.c) ----
bool imu_read_raw(float a[3], float g[3]);          // not calibrated
bool imu_read_cal(float a[3], float g[3]);          // calibrated (not filtered), with automatic recovery and error count
void imu_apply(float a[3], float g[3]);             // calibrate in place with the current parameters

// Average n raw readings while still (period_ms apart), optional per-axis std. Returns the number of good samples
int  imu_average_raw(int n, int period_ms,
                     float a_avg[3], float g_avg[3],
                     float a_std[3], float g_std[3]);

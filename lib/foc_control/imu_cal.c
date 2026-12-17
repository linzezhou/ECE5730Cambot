/**
 * Camera IMU calibration parameters in flash (format, checksum, read / write)
 */
#include "imu_cal.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

// ============================================================
//  Flash storage
// ============================================================

// last flash sector (4 KB)
#define CAL_FLASH_OFFSET  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define CAL_FLASH_PTR     ((const imu_cal_t *)(XIP_BASE + CAL_FLASH_OFFSET))

_Static_assert(sizeof(imu_cal_t) <= FLASH_PAGE_SIZE, "imu_cal_t must fit in one flash page");

static uint32_t crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

static uint32_t cal_crc(const imu_cal_t *c) {
    return crc32(c, offsetof(imu_cal_t, crc));
}

void imu_cal_defaults(imu_cal_t *c) {
    memset(c, 0, sizeof(*c));
    c->magic   = IMU_CAL_MAGIC;
    c->version = IMU_CAL_VERSION;
    c->size    = sizeof(imu_cal_t);
    for (int k = 0; k < 3; k++) c->accel_scale[k] = 1.0f;
}

static bool cal_in_range(const imu_cal_t *c) {
    for (int k = 0; k < 3; k++) {
        if (!isfinite(c->accel_bias[k]) || fabsf(c->accel_bias[k]) > 0.5f) return false;
        if (!isfinite(c->accel_scale[k]) || c->accel_scale[k] < 0.8f || c->accel_scale[k] > 1.2f) return false;
        if (!isfinite(c->gyro_bias[k]) || fabsf(c->gyro_bias[k]) > 30.0f) return false;
    }
    return true;
}

imu_cal_load_t imu_cal_load(imu_cal_t *c) {
    imu_cal_t tmp;
    memcpy(&tmp, CAL_FLASH_PTR, sizeof(tmp));   // read the flash directly through XIP

    imu_cal_load_t r;
    if (tmp.magic != IMU_CAL_MAGIC)                                   r = IMU_CAL_LOAD_EMPTY;
    else if (tmp.version != IMU_CAL_VERSION || tmp.size != sizeof(tmp)) r = IMU_CAL_LOAD_BAD_VERSION;
    else if (tmp.crc != cal_crc(&tmp))                                r = IMU_CAL_LOAD_BAD_CRC;
    else if (!cal_in_range(&tmp))                                     r = IMU_CAL_LOAD_BAD_RANGE;
    else                                                              r = IMU_CAL_LOAD_OK;

    if (r == IMU_CAL_LOAD_OK) *c = tmp;
    else {
        // no valid data in this Pico's flash (e.g. a replacement board): use the camera IMU calibration
        // that was stored on the first board (printed at its boot, 2026-12)
        const float ab[3] = {0.0647f, 0.0041f, -0.2251f};
        const float as[3] = {0.9989f, 1.0020f, 1.0195f};
        const float gb[3] = {-3.236f, -1.102f, -4.658f};
        imu_cal_defaults(c);
        for (int k = 0; k < 3; k++) {
            c->accel_bias[k] = ab[k];
            c->accel_scale[k] = as[k];
            c->gyro_bias[k] = gb[k];
        }
        c->flags = IMU_CAL_HAS_ACCEL | IMU_CAL_HAS_GYRO;
    }
    return r;
}

const char *imu_cal_load_str(imu_cal_load_t r) {
    switch (r) {
        case IMU_CAL_LOAD_OK:          return "OK";
        case IMU_CAL_LOAD_EMPTY:       return "empty (never saved)";
        case IMU_CAL_LOAD_BAD_VERSION: return "version/size mismatch (firmware changed)";
        case IMU_CAL_LOAD_BAD_CRC:     return "CRC error (data corrupted)";
        case IMU_CAL_LOAD_BAD_RANGE:   return "values out of range";
    }
    return "?";
}

// flash_safe_execute callback: no code may run from flash while erasing / writing, the SDK pauses interrupts / the other core
typedef struct { const uint8_t *page; bool erase_only; } flash_job_t;

static void flash_job(void *param) {
    const flash_job_t *job = (const flash_job_t *)param;
    flash_range_erase(CAL_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    if (!job->erase_only)
        flash_range_program(CAL_FLASH_OFFSET, job->page, FLASH_PAGE_SIZE);
}

bool imu_cal_save(imu_cal_t *c) {
    c->magic   = IMU_CAL_MAGIC;
    c->version = IMU_CAL_VERSION;
    c->size    = sizeof(imu_cal_t);
    c->save_count++;
    c->crc     = cal_crc(c);

    static uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));
    memcpy(page, c, sizeof(*c));

    flash_job_t job = { .page = page, .erase_only = false };
    if (flash_safe_execute(flash_job, &job, 1000) != PICO_OK) return false;

    // verify by reading back
    return memcmp(CAL_FLASH_PTR, c, sizeof(*c)) == 0;
}

bool imu_cal_erase(void) {
    flash_job_t job = { .page = NULL, .erase_only = true };
    return flash_safe_execute(flash_job, &job, 1000) == PICO_OK;
}

void imu_cal_print(const imu_cal_t *c) {
    printf("  accel bias  = (%+.5f, %+.5f, %+.5f) g\n",
           c->accel_bias[0], c->accel_bias[1], c->accel_bias[2]);
    printf("  accel scale = ( %.5f,  %.5f,  %.5f)\n",
           c->accel_scale[0], c->accel_scale[1], c->accel_scale[2]);
    printf("  gyro bias   = (%+.3f, %+.3f, %+.3f) dps  @ %.1f C\n",
           c->gyro_bias[0], c->gyro_bias[1], c->gyro_bias[2], c->temp_c);
    printf("  flags: accel=%s gyro=%s  save_count=%lu\n",
           (c->flags & IMU_CAL_HAS_ACCEL) ? "yes" : "no",
           (c->flags & IMU_CAL_HAS_GYRO)  ? "yes" : "no",
           (unsigned long)c->save_count);
}

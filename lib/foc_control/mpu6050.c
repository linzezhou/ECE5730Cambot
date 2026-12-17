/**
 * MPU6050 I2C driver, one mpu6050_t per chip (main gimbal IMU + base IMU).
 * All transfers go through the shared bus mutex (i2c_bus.c), so it is safe from any task.
 */
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "mpu6050.h"
#include "i2c_bus.h"

#define MPU6050_WHO_AM_I 0x75
#define MPU6050_DATA     0x3B

// Main (gimbal) IMU used by the legacy single-device API below.
static mpu6050_t main_dev = MPU6050_DEVICE(IMU_I2C, IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_BAUD, IMU_I2C_ADDR);

static bool transfer_ok(mpu6050_t *d, int result, int expected, uint8_t reg) {
    if (result == expected) return true;
    d->diag.last_error = result < 0 ? result : MPU6050_ERROR_SHORT_TRANSFER;
    d->diag.last_register = reg;
    return false;
}

static bool read_regs_at(mpu6050_t *d, uint8_t address, uint8_t reg, uint8_t *buf, size_t len) {
    return transfer_ok(d, i2c_bus_read(d->i2c, address, reg, buf, len), (int)len, reg);
}

static bool write_verify(mpu6050_t *d, uint8_t reg, uint8_t value, uint8_t mask) {
    uint8_t tx[] = {reg, value};
    if (!transfer_ok(d, i2c_bus_write(d->i2c, d->diag.address, tx, sizeof(tx)), sizeof(tx), reg))
        return false;
    uint8_t actual;
    if (!read_regs_at(d, d->diag.address, reg, &actual, 1)) return false;
    if ((actual & mask) != (value & mask)) {
        d->diag.last_error = MPU6050_ERROR_VERIFY;
        d->diag.last_register = reg;
        return false;
    }
    return true;
}

bool mpu6050_dev_who_am_i(mpu6050_t *d, uint8_t *id) {
    // AD0 changes the bus address, but the WHO_AM_I register remains 0x68.
    *id = 0;
    bool read_ok = read_regs_at(d, d->diag.address, MPU6050_WHO_AM_I, id, 1);
    d->diag.who_am_i = *id;
    if (read_ok && *id == 0x68) return true;
    if (read_ok) {
        d->diag.last_error = MPU6050_ERROR_ID;
        d->diag.last_register = MPU6050_WHO_AM_I;
    }
    d->diag.configured = false;
    return false;
}

bool mpu6050_dev_reset(mpu6050_t *d) {
    uint8_t id;
    d->diag.configured = false;
    if (!mpu6050_dev_who_am_i(d, &id)) return false;

    // Preserve the existing clock, sample divider, ranges, and interrupt setup.
    // Writing 0x00 clears SLEEP; bit7 DEVICE_RESET is deliberately not asserted.
    if (!write_verify(d, 0x6B, 0x00, 0x7F)) return false;
    sleep_ms(30);  // Allow gyro startup before collecting calibration samples.
    if (!write_verify(d, 0x6C, 0x00, 0x3F) ||  // Enable every accel/gyro axis.
        !write_verify(d, 0x19, 0x07, 0xFF) ||  // Keep the original sample divider.
        !write_verify(d, 0x1B, 0x00, 0xFF) ||  // Gyro +/-250 deg/s.
        !write_verify(d, 0x1C, 0x00, 0xFF) ||  // Accel +/-2g.
        !write_verify(d, 0x37, 0x10, 0xFF) ||
        !write_verify(d, 0x38, 0x01, 0xFF))
        return false;
    d->diag.configured = true;
    return true;
}

bool mpu6050_dev_read_raw(mpu6050_t *d, fix15 accel[3], fix15 gyro[3]) {
    for (int i = 0; i < 3; i++) accel[i] = gyro[i] = 0;
    if (!d->diag.configured) {
        // Preserve the original probe/configuration failure for diagnostics.
        if (d->diag.last_error == 0) {
            d->diag.last_error = MPU6050_ERROR_NOT_CONFIGURED;
            d->diag.last_register = 0x6B;
        }
        return false;
    }

    // A single burst includes accel XYZ, temperature, then gyro XYZ.
    uint8_t data[14];
    if (!read_regs_at(d, d->diag.address, MPU6050_DATA, data, sizeof(data))) return false;
    for (int i = 0; i < 3; i++) {
        int16_t a = (int16_t)((uint16_t)data[2*i] << 8 | data[2*i + 1]);
        int16_t g = (int16_t)((uint16_t)data[8 + 2*i] << 8 | data[9 + 2*i]);
        // Keep the original Q16 conversions (despite the legacy fix15 name).
        accel[i] = (fix15)a * 4;
        gyro[i] = (fix15)g * 500;
    }
    d->diag.last_error = 0;
    d->diag.last_register = 0;
    return true;
}

// The bus is shared and set up once by i2c_bus_init() (pins, recovery, rate): a device must not
// re-initialize it, so this only marks the chip as not configured (mpu6050_dev_reset() follows).
void mpu6050_dev_bus_init(mpu6050_t *d) {
    d->diag.configured = false;
    d->diag.bus_hz = i2c_bus_hz(d->i2c);
}

bool mpu6050_dev_read_temp(mpu6050_t *d, float *deg_c) {
    uint8_t data[2];
    if (!d->diag.configured || !read_regs_at(d, d->diag.address, 0x41, data, sizeof(data)))
        return false;
    int16_t raw = (int16_t)((uint16_t)data[0] << 8 | data[1]);
    *deg_c = raw / 340.0f + 36.53f;
    return true;
}

// ---- Legacy single-device API: the main IMU (imu.c, calibration tool) ----
void mpu6050_bus_init(void) { mpu6050_dev_bus_init(&main_dev); }
bool mpu6050_who_am_i(uint8_t *id) { return mpu6050_dev_who_am_i(&main_dev, id); }
bool mpu6050_reset(void) { return mpu6050_dev_reset(&main_dev); }
bool mpu6050_read_raw(fix15 accel[3], fix15 gyro[3]) { return mpu6050_dev_read_raw(&main_dev, accel, gyro); }
bool mpu6050_read_temp(float *deg_c) { return mpu6050_dev_read_temp(&main_dev, deg_c); }
const mpu6050_diag_t *mpu6050_diagnostics(void) { return &main_dev.diag; }

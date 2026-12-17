/**
 * Hunter Adams (vha3@cornell.edu)
 * 
 *
 */

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "mpu6050.h"

void mpu6050_reset() {
    // Two byte reset. First byte register, second byte data
    // There are a load more options to set up the device in
    // different ways that could be added here
    uint8_t buf[] = {0x6B, 0x00};
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, buf, 2, false, 5000);

    // Set gyro sample rate (set to 1KHz, same as accel)
    uint8_t gyro_rate[] = {0x19, 0b00000111} ;
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, gyro_rate, 2, false, 5000);

    // Configure the Gyro range (+/- 250 deg/s)
    uint8_t gyro_settings[] = {0x1b, 0b00000000} ;
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, gyro_settings, 2, false, 5000);

    // Configure the Accel range (+/- 2g's)
    uint8_t accel_settings[] = {0x1c, 0b00000000} ;
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, accel_settings, 2, false, 5000);

    // Configure interrupt pin
    uint8_t pin_settings[] = {0x37, 0b00010000} ;
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, pin_settings, 2, false, 5000);

    // Configure data ready interrupt
    uint8_t int_config[] = {0x38, 0x01} ;
    i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, int_config, 2, false, 5000);
}

bool mpu6050_read_raw(fix15 accel[3], fix15 gyro[3]) {
    // For this particular device, we send the device the register we want to read
    // first, then subsequently read from the device. The register is auto incrementing
    // so we don't need to keep sending the register we want, just the first.

    uint8_t buffer[6] = {0};
    bool ok = true;
    int16_t temp_accel, temp_gyro ;

    // Status value
    uint32_t success;

    // Start reading acceleration registers from register 0x3B for 6 bytes
    uint8_t val = 0x3B;
    ok &= i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, &val, 1, true, 2000) == 1; // true to keep master control of bus
    ok &= i2c_read_timeout_us(IMU_I2C, IMU_I2C_ADDR, buffer, 6, false, 2000) == 6;

    for (int i = 0; i < 3; i++) {
        temp_accel = (buffer[i<<1] << 8 | buffer[(i<<1) + 1]);
        accel[i] = temp_accel ;
        accel[i] <<= 2 ; // convert to g's (fixed point)
    }

    // Now gyro data from reg 0x43 for 6 bytes
    // The register is auto incrementing on each read
    val = 0x43;
    for (int i = 0; i < 6; i++) buffer[i] = 0;
    ok &= i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, &val, 1, true, 2000) == 1;
    ok &= i2c_read_timeout_us(IMU_I2C, IMU_I2C_ADDR, buffer, 6, false, 2000) == 6;  // False - finished with bus

    for (int i = 0; i < 3; i++) {
        temp_gyro = (buffer[i<<1] << 8 | buffer[(i<<1) + 1]);
        gyro[i] = temp_gyro ;
        gyro[i] = multfix15(gyro[i], 500<<16) ; // deg/sec
    }
    return ok;
}

// 初始化 / 恢复 I2C 总线。
// 若从机在传输中途被打断，可能一直把 SDA 拉低导致总线锁死；
// 先手动在 SCL 上打 9 个时钟让它释放 SDA，再重新初始化 I2C 控制器。
void mpu6050_bus_init(void) {
    i2c_deinit(IMU_I2C);
    gpio_init(IMU_SDA_PIN);  gpio_set_dir(IMU_SDA_PIN, GPIO_IN);  gpio_pull_up(IMU_SDA_PIN);
    gpio_init(IMU_SCL_PIN);  gpio_pull_up(IMU_SCL_PIN);
    gpio_set_dir(IMU_SCL_PIN, GPIO_OUT);
    for (int i = 0; i < 9 && !gpio_get(IMU_SDA_PIN); i++) {
        gpio_put(IMU_SCL_PIN, 0); sleep_us(5);
        gpio_put(IMU_SCL_PIN, 1); sleep_us(5);
    }
    gpio_set_dir(IMU_SCL_PIN, GPIO_IN);

    i2c_init(IMU_I2C, IMU_I2C_BAUD);
    gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_SDA_PIN);
    gpio_pull_up(IMU_SCL_PIN);
}

bool mpu6050_who_am_i(uint8_t *id) {
    uint8_t reg = 0x75;
    *id = 0;
    if (i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, &reg, 1, true, 10000) != 1) return false;
    return i2c_read_timeout_us(IMU_I2C, IMU_I2C_ADDR, id, 1, false, 10000) == 1;
}

// 温度寄存器 0x41/0x42，数据手册公式：T = raw / 340 + 36.53
bool mpu6050_read_temp(float *deg_c) {
    uint8_t reg = 0x41, buf[2] = {0};
    if (i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDR, &reg, 1, true, 2000) != 1) return false;
    if (i2c_read_timeout_us(IMU_I2C, IMU_I2C_ADDR, buf, 2, false, 2000) != 2) return false;
    int16_t raw = (int16_t)(buf[0] << 8 | buf[1]);
    *deg_c = raw / 340.0f + 36.53f;
    return true;
}

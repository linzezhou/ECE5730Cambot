/**
 * Shared I2C0 bus, see i2c_bus.h. Pins and rate from sensor_i2c.h.
 */
#include "i2c_bus.h"

#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "semphr.h"

#include "sensor_i2c.h"

static SemaphoreHandle_t bus_lock;
static uint32_t bus_hz;

// [recover] Run-time bus recovery. A motor current spike can leave a slave holding SDA low or
// the I2C block stuck: then every transfer to every device fails, IMUs and ToFs together, until
// a reset. When I2C_BUS_RECOVER_AFTER transfers in a row fail (any device), free the bus and
// re-initialize the block, at most once per I2C_BUS_RECOVER_GAP_MS.
#define I2C_BUS_RECOVER_AFTER   10u
#define I2C_BUS_RECOVER_GAP_MS  200u
static uint32_t fail_run, n_recover, last_recover_ms;

// Free a slave that holds SDA low (reset mid-transfer): clock SCL up to 9 times, then a STOP.
// Open drain: pins are only pulled low or released.
static void bus_recover (uint sda, uint scl) {
    gpio_init(sda);
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    gpio_set_dir(sda, GPIO_IN);
    gpio_set_dir(scl, GPIO_IN);
    gpio_put(scl, 0);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        gpio_set_dir(scl, GPIO_OUT);
        sleep_us(5);
        gpio_set_dir(scl, GPIO_IN);
        sleep_us(5);
    }
    gpio_set_dir(scl, GPIO_OUT);        // STOP: SDA rises while SCL is high
    gpio_put(sda, 0);
    gpio_set_dir(sda, GPIO_OUT);
    sleep_us(5);
    gpio_set_dir(scl, GPIO_IN);
    sleep_us(5);
    gpio_set_dir(sda, GPIO_IN);
    sleep_us(5);
}

static void bus_start (void) {
    bus_recover(IMU_SDA_PIN, IMU_SCL_PIN);
    bus_hz = i2c_init(IMU_I2C, IMU_I2C_BAUD);
    gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_SDA_PIN);
    gpio_pull_up(IMU_SCL_PIN);
}

void i2c_bus_init (void) {
    if (bus_lock) return;               // [gimbal] once: gimbal_start(), or the ToF driver in builds without it
    bus_start();
    bus_lock = xSemaphoreCreateMutex();
    hard_assert(bus_lock != NULL);
}

// [recover] Called with the lock held, after every transfer.
void i2c_bus_report (bool ok) {
    if (ok) { fail_run = 0; return; }
    if (++fail_run < I2C_BUS_RECOVER_AFTER) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (n_recover && now - last_recover_ms < I2C_BUS_RECOVER_GAP_MS) return;
    fail_run = 0;
    last_recover_ms = now;
    n_recover++;
    i2c_deinit(IMU_I2C);                // also resets a block stuck mid-transfer
    bus_start();                        // 9 SCL clocks + STOP, then the same set-up as at boot
}

uint32_t i2c_bus_recoveries (void) {
    return n_recover;
}

int i2c_bus_read (i2c_inst_t *bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    if (bus != IMU_I2C || !bus_lock) return PICO_ERROR_INVALID_ARG;
    if (!xSemaphoreTake(bus_lock, pdMS_TO_TICKS(I2C_BUS_LOCK_MS))) return PICO_ERROR_TIMEOUT;
    int r = i2c_write_timeout_us(bus, addr, &reg, 1, true, I2C_BUS_TIMEOUT_US);   // register, repeated start
    if (r == 1) r = i2c_read_timeout_us(bus, addr, buf, n, false, I2C_BUS_TIMEOUT_US);
    else if (r >= 0) r = PICO_ERROR_GENERIC;
    i2c_bus_report(r == (int)n);        // [recover]
    xSemaphoreGive(bus_lock);
    return r;
}

int i2c_bus_write (i2c_inst_t *bus, uint8_t addr, const uint8_t *buf, size_t n) {
    if (bus != IMU_I2C || !bus_lock) return PICO_ERROR_INVALID_ARG;
    if (!xSemaphoreTake(bus_lock, pdMS_TO_TICKS(I2C_BUS_LOCK_MS))) return PICO_ERROR_TIMEOUT;
    int r = i2c_write_timeout_us(bus, addr, buf, n, false, I2C_BUS_TIMEOUT_US);
    i2c_bus_report(r == (int)n);        // [recover]
    xSemaphoreGive(bus_lock);
    return r;
}

uint32_t i2c_bus_hz (i2c_inst_t *bus) {
    return bus == IMU_I2C ? bus_hz : 0;
}

bool i2c_bus_ready (void) {
    return bus_lock != NULL;
}

bool i2c_bus_lock (uint32_t wait_ms) {
    return bus_lock && xSemaphoreTake(bus_lock, pdMS_TO_TICKS(wait_ms));
}

void i2c_bus_unlock (void) {
    xSemaphoreGive(bus_lock);
}

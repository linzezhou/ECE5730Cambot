#pragma once
/**
 * Shared I2C0 (FreeRTOS): one mutex held for a whole transaction, including a repeated START.
 * Every device on I2C0 (gimbal IMUs, other sensors of the team) goes through these calls,
 * nobody calls the SDK i2c_* functions directly or re-initializes a bus.
 *   i2c_bus_init()  called once by gimbal_start(): pins, recovery, 400 kHz, mutex
 *   read / write    from tasks only (they take the mutex): blocking, I2C_BUS_TIMEOUT_US per transfer
 * Return: number of bytes on success, else < 0 (PICO_ERROR_TIMEOUT, PICO_ERROR_GENERIC = NACK).
 */
#include <stddef.h>
#include <stdint.h>
#include "hardware/i2c.h"

#define I2C_BUS_TIMEOUT_US  5000u   // per transfer (write or read)
#define I2C_BUS_LOCK_MS     20u     // wait for the bus mutex, then give up with PICO_ERROR_TIMEOUT

void     i2c_bus_init (void);
int      i2c_bus_read (i2c_inst_t *bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
int      i2c_bus_write (i2c_inst_t *bus, uint8_t addr, const uint8_t *buf, size_t n);
uint32_t i2c_bus_hz (i2c_inst_t *bus);      // actual clock from i2c_init

// [gimbal] For other drivers on the same bus whose transfers do not fit read / write above
// (VL6180: 16-bit register addresses). Hold the lock for one transaction only.
#include <stdbool.h>
bool     i2c_bus_ready (void);                  // i2c_bus_init() done
bool     i2c_bus_lock (uint32_t wait_ms);       // false = not initialized or timeout
void     i2c_bus_unlock (void);
// [recover] Drivers that lock the bus themselves report each transfer (lock held): after
// several failures in a row on any device the bus is freed and re-initialized at run time.
void     i2c_bus_report (bool ok);
uint32_t i2c_bus_recoveries (void);             // run-time recoveries since boot

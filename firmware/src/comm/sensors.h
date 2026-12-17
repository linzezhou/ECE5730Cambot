// sensors.h - range sensors: two ultrasonic (RCWL-1601) and two time-of-flight (VL6180)
//
//   Sensor              Where   Pins                         Range
//   RCWL-1601 ultrasonic front  Trig GP16, Echo GP17         2 cm .. 4 m
//   RCWL-1601 ultrasonic right  Trig GP18, Echo GP19         2 cm .. 4 m
//   VL6180 ToF          front   I2C1 SDA GP14 / SCL GP15,    0 .. ~200 mm
//                               XSHUT GP20, address 0x29
//   VL6180 ToF          rear    same I2C bus, XSHUT GP21,    0 .. ~200 mm
//                               address changed to 0x30
//
// The front of the car has both kinds: ultrasonic sees far but has a ~2 cm blind zone and
// misses angled or soft surfaces; the ToF is precise up close. The caller fuses them by
// taking the nearer valid reading.
//
// Ultrasonic: the RCWL-1601 is the 3.3 V variant, so Echo connects straight to a GPIO.
// The two would hear each other's echoes, so the caller fires them alternately (60 ms apart).
// Echo pulse width is timed with GPIO edge interrupts, never by busy-waiting.
//
// VL6180: both parts ship at I2C address 0x29. At boot both are held in reset with XSHUT
// low, the rear one is enabled and moved to 0x30, then the front one is enabled and stays
// at 0x29. The address is volatile, so this runs on every boot. Both XSHUT wires are required.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---------------- ultrasonic ----------------
enum { US_FRONT = 0, US_RIGHT = 1, US_COUNT = 2 };

#ifndef US_FRONT_TRIG
#define US_FRONT_TRIG 16
#endif
#ifndef US_FRONT_ECHO
#define US_FRONT_ECHO 17
#endif
#ifndef US_RIGHT_TRIG
#define US_RIGHT_TRIG 18
#endif
#ifndef US_RIGHT_ECHO
#define US_RIGHT_ECHO 19
#endif

void ultrasonic_init(void);

// Send a 10 us trigger pulse to sensor idx.
void ultrasonic_trigger(int idx);

// Latest distance of sensor idx in mm. False if no echo, out of range or stale.
bool ultrasonic_get_mm(int idx, uint16_t *mm);
// [fix] Changes with every new echo: tells a new measurement from the same one read again.
uint32_t ultrasonic_stamp(int idx);
// [fix] Distance and its stamp from the same echo (read together, interrupts off).
bool ultrasonic_get_sample(int idx, uint16_t *mm, uint32_t *stamp);

// ---------------- VL6180 time-of-flight ----------------
enum { VL_FRONT = 0, VL_REAR = 1, VL_COUNT = 2 };

#ifndef VL6180_SDA_PIN
#define VL6180_SDA_PIN 14
#endif
#ifndef VL6180_SCL_PIN
#define VL6180_SCL_PIN 15
#endif
#ifndef VL_FRONT_CE
#define VL_FRONT_CE 20
#endif
#ifndef VL_REAR_CE
#define VL_REAR_CE 21
#endif

// Bring up both sensors. A missing one is reported once on the console and then ignored.
void vl6180_init(void);

// Call once per control period. Each sensor runs a non-blocking state machine:
// start a single-shot measurement on one call, collect the result on a later one.
void vl6180_poll(void);

// Latest valid distance of sensor idx in mm. False if no target, out of range or absent.
bool vl6180_get_mm(int idx, uint16_t *mm);
// [fix] Changes with every new valid result (same purpose as ultrasonic_stamp).
uint32_t vl6180_stamp(int idx);

bool vl6180_present(int idx);
// [recover] Run-time restarts of the two ToFs (XSHUT sequence) since boot.
uint32_t vl6180_restarts(void);

// Diagnostics: measurements, valid ones, timeouts, last error code and last raw value.
// i2c_err counts failed register reads/writes during polling, excluding startup probes/settings.
// Error codes: 0 valid; 6 weak signal; 7 no convergence (nothing in range); 11 convergence
// timeout; 12 too close; 13 too far.
void vl6180_debug(int idx, uint32_t *meas, uint32_t *valid, uint32_t *timeouts, uint8_t *err, uint8_t *raw, uint32_t *i2c_err);

/**
 * Three-phase PWM (U/V/W) for the pitch and roll motor drivers.
 * Pins follow GIMBAL_ROBOT_PINS in CMakeLists.txt (I2C pins: sensor_i2c.h), the board follows PICO_BOARD.
 *
 * GIMBAL_ROBOT_PINS 0: old wiring of the gimbal's own Pico 2
 *   GP20 / GP21 / GP22   pitch U / V / W (slice 2A / 2B / 3A)
 *   GP10 / GP11 / GP12   roll  U / V / W (slice 5A / 5B / 6A)
 *   GP16 / GP17          shared I2C0 SDA / SCL: camera 0x68, base 0x69
 *
 * GIMBAL_ROBOT_PINS 1: pin map shared with the robot (robot pins from its firmware/src/board.h).
 * "Plan A": the robot keeps all of its wiring (four direction pins, no LS00, sensors where
 * they are); the gimbal takes the pins the robot does not use.
 *   GP0  / GP1      gimbal pitch U / V (slice 0A / 0B)   was: UART0, console is on USB CDC
 *   GP2 / GP3       robot  TB6612 PWMA / PWMB (slice 1)
 *   GP4 / GP5       robot  TB6612 AIN1 / AIN2
 *   GP6 / GP7       robot  TB6612 BIN1 / BIN2
 *   GP8             robot  STBY
 *   GP9             gimbal pitch W (slice 4B)            was: wheel timing marker
 *   GP10 .. GP13    robot  quadrature encoders L A/B, R A/B (PIO)
 *   GP14 / GP15     robot  VL6180X I2C1 SDA / SCL, shared: camera MPU6050 0x68 (AD0 low), base MPU6050 0x69 (AD0 high)
 *   GP16 / GP17     robot  front ultrasonic Trig / Echo
 *   GP18 / GP19     robot  right ultrasonic Trig / Echo
 *   GP20 / GP21     robot  VL6180X XSHUT front / rear (the IMUs moved to I2C1 GP14/15)
 *   GP22            robot  buzzer
 *   GP26            gimbal roll  V (slice 5A)            was: timing marker (IMU)
 *   GP27            gimbal roll  W (slice 5B)            was: timing marker (heading)
 *   GP28            gimbal roll  U (slice 6A)            was: battery divider reserve (not wired)
 *   GP23 GP24 GP25 GP29   Pico 2 W wireless chip (CYW43), not usable
 * Gimbal PWM uses slices 0, 4 (B only), 5, 6 (A only); slice 1 belongs to the robot's wheels.
 * GP8 (4A) and GP12/13 (6A/6B) stay GPIO / PIO: the pin function is set per pin.
 */
#ifndef FOC_PWM_H
#define FOC_PWM_H

#include "pico/stdlib.h"

// PWM wrap value and clock divide value
// For a CPU rate of 150 MHz, this gives
// a PWM frequency of 20 kHz.
#define WRAPVAL 7499
#define CLKDIV 1.0f

// GPIO we're using for PWM (table on top)
#if GIMBAL_ROBOT_PINS
#define PWM_PITCH_U 0   //0A
#define PWM_PITCH_V 1   //0B
#define PWM_PITCH_W 9   //4B
#define PWM_ROLL_U  28  //6A
#define PWM_ROLL_V  26  //5A
#define PWM_ROLL_W  27  //5B
#else
#define PWM_PITCH_U 20  //2A
#define PWM_PITCH_V 21  //2B
#define PWM_PITCH_W 22  //3A
#define PWM_ROLL_U  10  //5A
#define PWM_ROLL_V  11  //5B
#define PWM_ROLL_W  12  //6A
#endif

// FIT1034 Parameters
#define VOLTAGE_POWER_SUPPLY 12.0f    // [gimbal] 12 V gimbal supply (was 9 V). MUST equal the real supply (duty = U / supply), else every voltage scales by
                                      // real / set: 12 V firmware on a 6 V supply = half the hold voltage.
                                      // 2026-12-06: the motor drivers do nothing at 6 V (open loop and boot test step
                                      // both 0 deg, firmware set to 6): below their minimum supply. 9 V worked before.
#define VOLTAGE_LIMIT 12.0f           // [gimbal] = supply (was 6): max phase voltage, phases swing around VOLTAGE_LIMIT/2,
                                      // so UQ_LIMIT (max hold voltage) is 6 V. Hold voltages are absolute in foc.c.

// Variables to hold PWM slice / channel numbers
extern uint slice_pitch_u_num, slice_pitch_v_num, slice_pitch_w_num ;
extern uint chan_pitch_u, chan_pitch_v, chan_pitch_w ;
extern uint slice_roll_u_num, slice_roll_v_num, slice_roll_w_num ;
extern uint chan_roll_u, chan_roll_v, chan_roll_w ;

float constrain(float val, float min, float max) ;
void pwm_reset_all () ;
void setPwm(float Uu, float Uv, float Uw) ;
void setPwm_roll(float Uu, float Uv, float Uw) ;

#endif

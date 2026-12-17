/*
 * CamBot pin map (Pico 2 W). Single source of truth for GPIO numbers.
 * GP23, GP24, GP25, GP29 are used by the CYW43 wireless chip — do not use.
 */
#ifndef CAMBOT_BOARD_H
#define CAMBOT_BOARD_H

/* UART0 <-> Debug Probe. [gimbal] Not wired: stdio is USB CDC, and plan A gives GP0/GP1
 * to the gimbal (pitch U / V, see lib/foc_control/foc_pwm.h). Do not enable stdio_uart. */
#define PIN_UART0_TX        0
#define PIN_UART0_RX        1

/* TB6612FNG motor driver (PWM slice 1: A = left, B = right) */
#define PIN_PWMA            2
#define PIN_PWMB            3
#define PIN_AIN1            4
#define PIN_AIN2            5
#define PIN_BIN1            6
#define PIN_BIN2            7
#define PIN_STBY            8   /* 10k pull-down; low = motors off */

/* Quadrature encoders (PIO; A/B must be adjacent) */
#define PIN_ENC_L_A         10  /* B = 11 */
#define PIN_ENC_R_A         12  /* B = 13 */

/* Reserved: SPI0 slave for the Raspberry Pi link (winter break), GP16–GP19 */

/* I2C0: not used. [gimbal] Both MPU6050s (camera 0x68, base 0x69) are on I2C1 GP14/GP15
 * together with the VL6180s (comm/sensors.h; 0x29 / 0x30); lib/foc_control/i2c_bus.c owns that
 * bus and its mutex. GP20/GP21 are the VL6180 XSHUT lines (VL_FRONT_CE / VL_REAR_CE). */
#define PIN_I2C0_SDA        20
#define PIN_I2C0_SCL        21
#define PIN_IMU_INT         22  /* not used: GP22 is the buzzer (comm/buzzer.h) */

/* Battery divider midpoint (20k/10k -> reading x3). [gimbal] Not wired; plan A uses GP28
 * as gimbal roll U. Do not connect a divider here while the gimbal is in the build. */
#define PIN_VBAT_ADC        28  /* ADC2 */

/* Timing markers for the logic analyser: high on loop entry, low on exit.
 * [gimbal] GP9 / GP26 / GP27 are gimbal pitch W / roll V / roll W in plan A, so the markers
 * exist only in a CAMBOT_WHEEL_MARKER build (cmake -DCAMBOT_WHEEL_MARKER=ON), which does not
 * start the gimbal. Code that uses a marker checks #ifdef PIN_MARK_xxx. */
#ifdef CAMBOT_WHEEL_MARKER
#define PIN_MARK_WHEEL      9
#define PIN_MARK_IMU        26
#define PIN_MARK_HEADING    27
#endif

#endif /* CAMBOT_BOARD_H */

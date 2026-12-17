// chassis_if.h - the only interface between this module and the chassis controller
//
// The safety task calls chassis_set_velocity() every 20 ms with the final speed, after the
// link timeout, collision avoidance and recall have been applied.
//   v: linear speed in m/s (forward positive)
//   w: angular speed in rad/s (counter-clockwise / left turn positive)
// The chassis code converts (v, w) into left/right wheel targets for its wheel-speed loop.
//
// comm_safety.c provides a weak default that only prints. A real implementation with the
// same name, anywhere in the build, replaces it without touching this module.
#pragma once

void chassis_set_velocity(float v_mps, float w_radps);

// [fix] Hard stop: PWM 0 and the driver in standby (power cut), not a zero-speed setpoint.
// The safety task calls it every 20 ms instead of chassis_set_velocity() while a STOP is
// latched, so stopping never depends on the wheel-speed loop or the encoders.
void chassis_stop(void);

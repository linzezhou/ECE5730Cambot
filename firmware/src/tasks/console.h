/*
 * Text command console on USB CDC (normal builds). One command per line:
 *
 *   go <v> <w> [s]     drive: v m/s forward, w rad/s yaw (+ = left / CCW), for s seconds
 *   spin <w> [s]       turn on the spot, same as: go 0 <w> [s]
 *   stop, x, <Enter>   stop now
 *   s                  status
 *   g | g status       gimbal status
 *   g <command>        send one command to the gimbal (gimbal.h)
 *   hang               fault injection: spin at top priority until the watchdog resets
 *   h                  help
 *
 * s defaults to 2 and is capped at 30: every motion ends on its own (tasks/motion.h).
 * A new go / spin replaces the running one, so speed can be changed on the fly.
 */
#ifndef CAMBOT_CONSOLE_H
#define CAMBOT_CONSOLE_H

#include "FreeRTOS.h"

void console_start(UBaseType_t priority);

#endif /* CAMBOT_CONSOLE_H */

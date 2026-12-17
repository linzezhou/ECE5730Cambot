#pragma once   // [odom] avoid double include
#include <stdint.h>
#include "robot.h"

#define PI 3.14159265f   // [odom] upper case, matches M_PER_COUNT

#define M_PER_COUNT (2.0f * PI * WHEEL_RADIUS_M / ENC_COUNTS_PER_REV)
typedef struct {
    float x, y;     // m
    float th;       // rad, [-pi, pi]
} odom_pose_t;

// Start a new origin at the current encoder counts: x = y = th = 0.
void odom_init(int32_t count_l, int32_t count_r);

// Feed the latest absolute counts (forward positive, as wheel_loop_get_state() gives them).
void odom_update(int32_t count_l, int32_t count_r);

// Snapshot of the current pose (safe to call from any task).
odom_pose_t odom_get_pose(void);

// Current heading only, for closed-loop turns.
float odom_heading(void);

// Smallest signed difference a - b, wrapped to [-pi, pi].
// Turned angle since a turn started: odom_angle_diff(odom_heading(), start_heading).
float odom_angle_diff(float a, float b);

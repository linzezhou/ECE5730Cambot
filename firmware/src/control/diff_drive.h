/*
 * Differential-drive kinematics: body velocity -> wheel speeds. Pure math, host-tested.
 *
 * v: forward speed, m/s.  w: yaw rate, rad/s, positive = counter-clockwise seen
 * from above (left turn).  Wheel speeds in rad/s, forward positive.
 * If either wheel would exceed max_wheel, both are scaled by the same factor:
 * the path curvature is kept, only the pace drops.
 */
#ifndef CAMBOT_DIFF_DRIVE_H
#define CAMBOT_DIFF_DRIVE_H

void diff_drive_wheel_speeds(float v, float w, float track_m, float radius_m, float max_wheel,
                             float *left, float *right);

#endif /* CAMBOT_DIFF_DRIVE_H */

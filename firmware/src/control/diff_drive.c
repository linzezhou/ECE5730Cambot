#include "control/diff_drive.h"

#include <math.h>

void diff_drive_wheel_speeds(float v, float w, float track_m, float radius_m, float max_wheel,
                             float *left, float *right)
{
    float l = (v - 0.5f * w * track_m) / radius_m;
    float r = (v + 0.5f * w * track_m) / radius_m;

    float peak = fmaxf(fabsf(l), fabsf(r));
    if (peak > max_wheel) {
        float k = max_wheel / peak;
        l *= k;
        r *= k;
    }
    *left = l;
    *right = r;
}

#include "odometry.h"
#include <math.h>
#include "FreeRTOS.h"
#include "task.h"

static odom_pose_t pose;      
static int32_t last_l, last_r; 

void odom_init(int32_t count_l, int32_t count_r){
    taskENTER_CRITICAL();
    last_l = count_l;
    last_r = count_r;
    pose.x  = 0.0f;
    pose.y  = 0.0f;
    pose.th = 0.0f;
    taskEXIT_CRITICAL();
}

void odom_update(int32_t count_l, int32_t count_r){
    int32_t d_l = count_l - last_l;
    int32_t d_r = count_r - last_r;
    last_l = count_l;
    last_r = count_r;
    
    float dl = (float)d_l * M_PER_COUNT;
    float dr = (float)d_r * M_PER_COUNT;

    float ds  = (dl + dr) * 0.5f;
    float dth = (dr - dl) / WHEEL_TRACK_M;

    float mid = pose.th + dth * 0.5f;
    float nx  = pose.x + ds * cosf(mid);
    float ny  = pose.y + ds * sinf(mid);
    float nth = odom_angle_diff(pose.th + dth, 0.0f);

    taskENTER_CRITICAL();
    pose.x = nx;
    pose.y = ny;
    pose.th = nth;
    taskEXIT_CRITICAL();
}

odom_pose_t odom_get_pose(void)
{
    odom_pose_t p;
    taskENTER_CRITICAL();
    p = pose;
    taskEXIT_CRITICAL();
    return p;
}

float odom_heading(void)
{
    return odom_get_pose().th;
}

float odom_angle_diff(float a, float b){
    float diff = a - b;
    while ( -PI > diff || diff > PI){   // [odom] pi -> PI
        diff = diff - (diff/fabsf(diff)) * 2 * PI;
    }
    return diff;
}
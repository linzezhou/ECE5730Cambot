#include "safety_logic.h"
#include <string.h>

void safety_init(safety_t *s){
    memset(s, 0, sizeof *s);
    s -> state = SAFE_TIMEOUT;
    s -> sample_new = true;     // [fix] callers that never set it count every call, as before
}

void safety_on_cmd(safety_t *s, float v, float w, uint32_t now_ms){
    s -> cmd_v = v;
    s -> cmd_w = w;
    s -> last_cmd_ms = now_ms;
    s -> ever_got_cmd = true;
}

// [fix] An explicit STOP from the user cancels the automatic reverse at once
// (otherwise BACKING keeps reversing for the rest of SAFE_BACK_MS). HOLD then
// outputs the zero command; it goes back to NORMAL once the path is clear.
void safety_stop(safety_t *s) {
    if (s->state == SAFE_BACKING) s->state = SAFE_HOLD;
}

static void update_obstacle (safety_t *s, bool sensor_ok, uint16_t dist_mm){
    s -> sensor_ok = sensor_ok;
    s -> dist_mm = sensor_ok ? dist_mm : 0xFFFF;
    if(!sensor_ok){
        if(s -> miss_count > SAFE_MISS_COUNT){
            s -> near_count = 0;
            s -> obstacle = false;
        }
        if (s -> miss_count<255) s -> miss_count ++;
        return;
    }
    s -> miss_count = 0;
    if(dist_mm < SAFE_OBST_MM) {
        // [fix] count measurements, not calls: the ultrasonic repeats one result for ~6 calls
        if (s -> sample_new && s -> near_count <255) s -> near_count ++;
        if (s -> near_count >= SAFE_CONFIRM_N) s -> obstacle = true;
    } else{
        s -> near_count = 0;
        if (dist_mm > SAFE_CLEAR_MM) s -> obstacle = false;
    }
}

void safety_step(safety_t *s, uint32_t now_ms, bool sensor_ok, uint16_t dist_mm, float *out_v, float *out_w){
    update_obstacle(s, sensor_ok, dist_mm);
    bool link_ok = s -> ever_got_cmd && (now_ms - s -> last_cmd_ms ) < SAFE_CMD_TIMEOUT_MS;

    if(!link_ok){
        s -> state = SAFE_TIMEOUT;
        *out_v = 0;
        *out_w = 0;
        return;
    }
    if(s -> state == SAFE_TIMEOUT) s -> state = SAFE_NORMAL;
    switch(s -> state){
        case SAFE_NORMAL:
            if(s -> obstacle && s -> cmd_v > 0.0f) {
                s -> state = SAFE_BACKING;
                s -> back_start_ms = now_ms;
                *out_v = -SAFE_BACK_SPEED_MPS;
                *out_w = 0;
                return;
            }
            if(s -> sensor_ok && s ->cmd_v >0.0f && s->dist_mm < SAFE_SLOW_START_MM){
                float k = ((float) dist_mm - SAFE_SLOW_STOP_MM) / (float) (SAFE_SLOW_START_MM - SAFE_SLOW_STOP_MM);
                if (k < 0.0f) k = 0.0f;
                *out_v = s -> cmd_v * k;
                *out_w = s-> cmd_w;
                return;
            }
            *out_v = s -> cmd_v;
            *out_w = s -> cmd_w;
            return;
        case SAFE_BACKING:
            if (now_ms - s -> back_start_ms < SAFE_BACK_MS){
                *out_v = -SAFE_BACK_SPEED_MPS;
                *out_w = 0;
                return;
            }
            s -> state = SAFE_HOLD;
            /* fall through */
        case SAFE_HOLD:
            if(!s -> obstacle){
                s -> state = SAFE_NORMAL;
                *out_v = s -> cmd_v;
                *out_w = s -> cmd_w;
                return;
            }
            *out_v = (s -> cmd_v > 0.0f )? 0.0f : s -> cmd_v;
            *out_w = s -> cmd_w;
            return;
        default:
            *out_v = 0;
            *out_w = 0;
            return;
    }
}
// ekf.c - phone position from RSSI, see ekf.h for the model
#include "ekf.h"
#include <string.h>
#include <math.h>

#define LN10 2.30258509f

void ekf_init(ekf_t *e, float A, float n, float R){
    memset(e, 0, sizeof(*e));
    e->A = A;
    e->n = n;
    e->R = R;
}

void ekf_reset(ekf_t *e){
    ekf_init(e, e->A, e->n, e->R);  
}

float ekf_rssi_to_m(const ekf_t *e, float rssi){
    return powf(10.0f, (e->A - rssi) / (10.0f * e->n));
}


static void first_fix(ekf_t *e, float z, float rx, float ry, float rth){
    float d0 = ekf_rssi_to_m(e, z);
    e->px = rx + d0 * cosf(rth);
    e->py = ry + d0 * sinf(rth);
    float var = d0 * d0 + 1.0f;
    e->P[0][0] = var; e->P[0][1] = 0.0f;
    e->P[1][0] = 0.0f; e->P[1][1] = var;
    e->init = true;
    e->reject_run = 0;
    e->updates++;
}

bool ekf_update(ekf_t *e, float z, float rx, float ry, float rth, float driven_m){
    if (!e->init) { first_fix(e, z, rx, ry, rth); return true; }

    // predict: the phone may drift a little
    e->P[0][0] += EKF_Q;
    e->P[1][1] += EKF_Q;

    // expected measurement at the current estimate
    float dx = e->px - rx, dy = e->py - ry;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < EKF_MIN_D) d = EKF_MIN_D;
    float h = e->A - 10.0f * e->n * log10f(d);

    // Jacobian H = dh/dp = k * (dx, dy) / d^2, with k = -10 n / ln 10
    float k  = -10.0f * e->n / LN10;
    float H0 = k * dx / (d * d);
    float H1 = k * dy / (d * d);

    // measurement noise + robot pose uncertainty mapped into dB (dh/dd = k / d)
    float sp = EKF_POSE_SIGMA_K * driven_m;
    float Reff = e->R + (k / d) * (k / d) * sp * sp;

    // innovation and its variance S = H P H^T + R
    float PH0 = e->P[0][0] * H0 + e->P[0][1] * H1;
    float PH1 = e->P[1][0] * H0 + e->P[1][1] * H1;
    float S = H0 * PH0 + H1 * PH1 + Reff;
    float y = z - h;
    e->last_innov = y;

    // gate: reject readings that disagree by more than EKF_GATE sigma
    if (y * y > EKF_GATE * EKF_GATE * S) {
        e->rejected++;
        if (++e->reject_run >= EKF_RESET_N) {        
            e->init = false;
            first_fix(e, z, rx, ry, rth);
        }
        return false;
    }
    e->reject_run = 0;

    // gain K = P H^T / S, update state and covariance P = (I - K H) P
    float K0 = PH0 / S, K1 = PH1 / S;
    e->px += K0 * y;
    e->py += K1 * y;
    float p00 = e->P[0][0] - K0 * PH0;
    float p01 = e->P[0][1] - K0 * PH1;
    float p11 = e->P[1][1] - K1 * PH1;
    e->P[0][0] = p00;
    e->P[0][1] = e->P[1][0] = p01;           
    e->P[1][1] = p11;
    e->updates++;
    return true;
}

float ekf_range(const ekf_t *e, float rx, float ry){
    return hypotf(e->px - rx, e->py - ry);
}

float ekf_bearing(const ekf_t *e, float rx, float ry){
    return atan2f(e->py - ry, e->px - rx);
}

float ekf_sigma(const ekf_t *e){
    if (!e->init) return 1e6f;
    float a = e->P[0][0], b = e->P[0][1], c = e->P[1][1];
    float m = 0.5f * (a + c);
    float r = sqrtf(0.25f * (a - c) * (a - c) + b * b);
    return sqrtf(m + r);                    
}

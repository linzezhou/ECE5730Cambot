// rssi_filter.c - see rssi_filter.h for the model; tests in tests/test_rssi_filter.c
#include <math.h>
#include <string.h>
#include "rssi_filter.h"

void rssi_kf_init(rssi_kf_t *kf, float Q, float R) {
    memset(kf, 0, sizeof(*kf));
    kf->Q = Q;
    kf->R = R;
}

float rssi_kf_update(rssi_kf_t *kf, float z) {
    if (!kf->init) {
        kf->x = z;
        kf->P = kf->R;
        kf->init = true;
        return kf->x;
    }
    kf->P += kf->Q;
    float innov = z - kf->x;
    if (fabsf(innov) > RSSI_GATE_SIGMA * sqrtf(kf->P + kf->R)) {
        kf->rejected++;
        // One outlier is noise. Several in a row mean the true value moved (the phone was
        // carried closer, say): restart from the new reading instead of waiting for P to grow.
        if (++kf->consec >= RSSI_RESET_AFTER) {
            kf->x = z;
            kf->P = kf->R;
            kf->consec = 0;
        }
        return kf->x;
    }
    kf->consec = 0;

    float K = kf->P / (kf->P + kf->R);

    kf->x += K * innov;
    kf->P *= (1.0f - K);
    return kf->x;
}

float rssi_to_distance(float rssi, float A, float n) {
    return powf(10.0f, (A - rssi) / (10.0f * n));
}

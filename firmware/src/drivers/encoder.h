/*
 * Two quadrature encoders decoded by PIO (zero CPU cost while counting).
 * Uses pio0 SM0 (left) and SM1 (right); the PIO program must sit at offset 0.
 */
#ifndef CAMBOT_ENCODER_H
#define CAMBOT_ENCODER_H

#include <stdint.h>

void encoder_init(void);

/*
 * Current absolute counts, sign-corrected so forward is positive (robot.h).
 * Counts wrap at 32 bits; take differences as
 * (int32_t)((uint32_t)now - (uint32_t)before) and wraparound is harmless.
 */
void encoder_read(int32_t *left, int32_t *right);

#endif /* CAMBOT_ENCODER_H */

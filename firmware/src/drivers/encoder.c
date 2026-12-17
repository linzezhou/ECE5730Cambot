#include "drivers/encoder.h"

#include "pico/stdlib.h"
#include "hardware/pio.h"

/* Generated from quadrature_encoder.pio (copied from pico-examples, BSD-3-Clause). */
#include "quadrature_encoder.pio.h"

#include "board.h"
#include "robot.h"

#define ENC_PIO     pio0
#define ENC_SM_L    0u
#define ENC_SM_R    1u

void encoder_init(void)
{
    /* The program uses computed jumps, so it only works when loaded at offset 0. */
    hard_assert(pio_can_add_program_at_offset(ENC_PIO, &quadrature_encoder_program, 0));
    pio_add_program_at_offset(ENC_PIO, &quadrature_encoder_program, 0);

    pio_sm_claim(ENC_PIO, ENC_SM_L);
    pio_sm_claim(ENC_PIO, ENC_SM_R);

    /* max_step_rate 0 = run the SM at full sysclk (> 10 Msteps/s, far above need). */
    quadrature_encoder_program_init(ENC_PIO, ENC_SM_L, PIN_ENC_L_A, 0);
    quadrature_encoder_program_init(ENC_PIO, ENC_SM_R, PIN_ENC_R_A, 0);
}

static inline int32_t apply_sign(int32_t raw, bool invert)
{
    /* Negate in unsigned arithmetic so INT32_MIN cannot overflow. */
    return invert ? (int32_t)(0u - (uint32_t)raw) : raw;
}

void encoder_read(int32_t *left, int32_t *right)
{
    /* Each call drains the RX FIFO and waits for one fresh sample (a few SM cycles). */
    *left = apply_sign(quadrature_encoder_get_count(ENC_PIO, ENC_SM_L), ENC_L_INVERT);
    *right = apply_sign(quadrature_encoder_get_count(ENC_PIO, ENC_SM_R), ENC_R_INVERT);
}

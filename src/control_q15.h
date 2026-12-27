#ifndef CONTROL_Q15_H
#define CONTROL_Q15_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Fixed-point version of control.c with the same gains.
 * 1 LSB is 1/32768 of full scale: 0.0035 deg and 0.49 mV.
 */
#define Q15_ANGLE_FULL_SCALE 2.0F  /* rad */
#define Q15_VOLT_FULL_SCALE  16.0F /* V */

/* All zero is the reset state. */
typedef struct {
    int32_t integral; /* voltage LSB / 2^15 */
    int32_t filtered; /* low-pass filtered angle, angle LSB / 2^8 */
    bool started;
} control_q15_t;

int16_t control_q15_step(control_q15_t *c, int16_t ref, int16_t measured);

/* Rounds and saturates; the input must not be NaN. */
int16_t q15_from_angle(float rad);
float q15_to_volts(int16_t v);

#endif

#include "control_q15.h"

#include "control.h"

/*
 * Every product and sum fits in 32 bits for any 16-bit input, so only the integral
 * and the output need limits. The voltage sum keeps 8 fraction bits and is rounded
 * once, at the end. Right shifts of negative values are arithmetic in GCC.
 */
#define ONE 32768.0F

/* Voltage LSB per angle LSB for a gain of 1 V/rad. */
#define UNIT_GAIN (Q15_ANGLE_FULL_SCALE / Q15_VOLT_FULL_SCALE)

#define KP_Q8   ((int32_t)((CONTROL_KP * UNIT_GAIN * 256.0F) + 0.5F))
#define KI_Q15  ((int32_t)((CONTROL_KI * CONTROL_TS * UNIT_GAIN * ONE) + 0.5F))
#define KD_INT  ((int32_t)((CONTROL_KD / (CONTROL_TF + CONTROL_TS) * UNIT_GAIN) + 0.5F))
#define TF_Q15  ((int32_t)((CONTROL_TS / (CONTROL_TF + CONTROL_TS) * ONE) + 0.5F))
#define VMAX_Q8 ((int32_t)(CONTROL_VMAX / Q15_VOLT_FULL_SCALE * ONE * 256.0F))

#define INTEGRAL_MAX (32767L * 32768L) /* full scale, 16 V */

/* Largest sum: error and angle change can each reach 65535 LSB. */
_Static_assert((65535LL * KP_Q8) + (65535LL * 256 * KD_INT) + (32768LL * 256) < INT32_MAX,
               "gains do not fit in 32 bits");

static int32_t clamp(int32_t x, int32_t limit)
{
    if (x > limit) {
        return limit;
    }
    return (x < -limit) ? -limit : x;
}

/* x * k / 2^15 without a 64-bit product, for |x| < 2^24. */
static int32_t mul_q15(int32_t x, int32_t k)
{
    return (((x >> 8) * k) + (((x & 0xFF) * k) >> 8) + 64) >> 7;
}

int16_t control_q15_step(control_q15_t *c, int16_t ref, int16_t measured)
{
    int32_t angle = (int32_t)measured * 256;

    if (!c->started) {
        c->filtered = angle; /* no derivative kick on the first sample */
        c->started = true;
    }

    /* Same filtered derivative as control.c, written as angle minus filtered angle:
     * this form cannot build up a large state. */
    int32_t change = angle - c->filtered;
    c->filtered += mul_q15(change, TF_Q15);

    int32_t error = (int32_t)ref - measured;
    int32_t pd = (error * KP_Q8) - (change * KD_INT);

    /* Anti-windup: do not integrate when that pushes further into the limit. */
    int32_t integral = clamp(c->integral + (error * KI_Q15), INTEGRAL_MAX);
    int32_t u = pd + (integral >> 7);
    if (((u > VMAX_Q8) && (error > 0)) || ((u < -VMAX_Q8) && (error < 0))) {
        u = pd + (c->integral >> 7);
    } else {
        c->integral = integral;
    }

    /* Limit first, then narrow to 16 bits: the other order would wrap around. */
    return (int16_t)((clamp(u, VMAX_Q8) + 128) >> 8);
}

int16_t q15_from_angle(float rad)
{
    float x = rad / Q15_ANGLE_FULL_SCALE * ONE;

    if (x >= 32767.0F) {
        return INT16_MAX;
    }
    if (x <= -32768.0F) {
        return INT16_MIN;
    }
    return (int16_t)((x >= 0.0F) ? (x + 0.5F) : (x - 0.5F));
}

float q15_to_volts(int16_t v)
{
    return (float)v * (Q15_VOLT_FULL_SCALE / ONE);
}

#include "control.h"

/* Same operations in the same order as matlab/controller_step.m. */
#define D_POLE (CONTROL_TF / (CONTROL_TF + CONTROL_TS))
#define D_GAIN ((1.0F - D_POLE) * CONTROL_KD / CONTROL_TS)

/* False for NaN too: every comparison with NaN is false. */
static bool angle_ok(float x)
{
    return (x >= -CONTROL_MAX_ANGLE) && (x <= CONTROL_MAX_ANGLE);
}

float control_step(control_t *c, float ref, float measured)
{
    if (!angle_ok(ref) || !angle_ok(measured)) {
        return 0.0F;
    }
    if (!c->started) {
        c->previous = measured; /* no derivative kick on the first sample */
        c->started = true;
    }

    /* Derivative of the angle, not of the error: no kick when ref steps. */
    c->derivative = (D_POLE * c->derivative) - (D_GAIN * (measured - c->previous));
    c->previous = measured;

    /* Anti-windup: do not integrate when that pushes further into the limit. */
    float error = ref - measured;
    float integral = c->integral + (CONTROL_KI * error * CONTROL_TS);
    float u = (CONTROL_KP * error) + integral + c->derivative;
    bool winding_up = ((u > CONTROL_VMAX) && (error > 0.0F)) ||
                      ((u < -CONTROL_VMAX) && (error < 0.0F));
    if (winding_up) {
        u = (CONTROL_KP * error) + c->integral + c->derivative;
    } else {
        c->integral = integral;
    }

    if (u > CONTROL_VMAX) {
        u = CONTROL_VMAX;
    } else if (u < -CONTROL_VMAX) {
        u = -CONTROL_VMAX;
    } else {
        /* within limits */
    }
    return u;
}

#include "control.h"

float control_step(float ref, float measured)
{
    float u = CONTROL_KP * (ref - measured);

    if (u > CONTROL_VMAX) {
        u = CONTROL_VMAX;
    } else if (u < -CONTROL_VMAX) {
        u = -CONTROL_VMAX;
    } else if (u != u) {
        u = 0.0F; /* NaN input: no drive */
    } else {
        /* within limits */
    }
    return u;
}

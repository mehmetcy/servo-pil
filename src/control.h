#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>

/* Must match matlab/servo_params.m; the PIL test detects a mismatch. */
#define CONTROL_TS   0.001F /* control period, s */
#define CONTROL_VMAX 12.0F  /* V */
#define CONTROL_KP   150.0F /* V/rad */
#define CONTROL_KI   300.0F /* V/(rad s) */
#define CONTROL_KD   1.2F   /* V s/rad */
#define CONTROL_TF   0.002F /* derivative filter time constant, s */

#define CONTROL_MAX_ANGLE 10.0F /* rad; larger inputs are treated as faulty */

/* All zero is the reset state. */
typedef struct {
    float integral;   /* V */
    float derivative; /* V */
    float previous;   /* last measured angle, rad */
    bool started;     /* previous is valid */
} control_t;

/* One control period: angles in rad, returns the motor voltage in V.
 * A faulty input (NaN or out of range) gives 0 V and leaves the state unchanged. */
float control_step(control_t *c, float ref, float measured);

#endif

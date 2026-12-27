#ifndef CONTROL_H
#define CONTROL_H

/* Must match matlab/servo_params.m; the PIL test detects a mismatch. */
#define CONTROL_VMAX 12.0F /* V */
#define CONTROL_KP   80.0F /* V/rad */

/* One control period: angles in rad, returns the motor voltage in V. */
float control_step(float ref, float measured);

#endif
